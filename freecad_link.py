"""Stream the simulation's body poses to FreeCAD so a normal run (main.py ... --tests / --view) is animated in the FreeCAD train.

  --freecad   on main.py: start FreeCAD with the train for this many chassis (train<N>.FCStd in the OneDrive mirror, built from
              the part files by Subdesigns/freecad_build_train.fcmacro) and stream poses to its receiver (Subdesigns/freecad_receive.fcmacro).

FreeCAD holds every part; the simulation only supplies the motion of its articulated bodies:
    sim trailer_<i>   ->  FreeCAD body c<i>          (the chassis SA4 and the motor mounts SA5 fixed to it)
    sim t<i>_l / _r   ->  FreeCAD body c<i>lw / c<i>rw   (the axle assemblies SA2)
The two models are the same machine but their geometry is not identical (the simulation has sliding drawbars and its own wheel offsets), so the FreeCAD train is
posed from the simulation's ROTATIONS, using FreeCAD's own geometry: the lead chassis moves with the simulation's displacement, every later chassis hangs on the
previous one's rear ball (SA1R / SA1F) with the simulation's rotation, and each wheel sits on its chassis at FreeCAD's offset and spins by the simulation's
rotation relative to its chassis. So the hitches and the axles always close, whatever the simulation's drawbar lengths and offsets. FreeCAD's frame is the
simulation's turned 180 degrees about Z (the FreeCAD train leads in -X, the simulation in +X; left is -Y there and +Y here).
A different number of chassis in the next test segment makes the receiver load the matching train (train<N>.FCStd), built on the fly.

Packet (UDP, JSON): {"v":1,"t":sim_time,"n":seq,"b":{"c1":[x,y,z,qw,qx,qy,qz],...}} in metres; {"train":N} to load a train; "STOP" to end.
"""
import atexit
import json
import os
import socket
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

from procs import end_process

HERE = Path(__file__).resolve().parent
SUB = HERE / "Subdesigns"
FREECAD_EXE = os.environ.get("AGV_FREECAD", r"C:\Program Files\FreeCAD 1.1\bin\freecad.exe")
RZ180 = np.diag([-1.0, -1.0, 1.0])


def body_map(n):
    """simulation body name -> FreeCAD body name, for n chassis."""
    m = {}
    for i in range(1, n + 1):
        m[f"trailer_{i}"] = f"c{i}"
        m[f"t{i}_l"] = f"c{i}lw"
        m[f"t{i}_r"] = f"c{i}rw"
    return m


def mat_to_quat(R):
    """Rotation matrix -> quaternion (w, x, y, z)."""
    t = np.trace(R)
    if t > 0:
        s = 2.0 * np.sqrt(t + 1.0)
        q = [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    else:
        i = int(np.argmax(np.diag(R)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2.0 * np.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k])
        q = [0.0] * 4
        q[0] = (R[k, j] - R[j, k]) / s
        q[1 + i] = 0.25 * s
        q[1 + j] = (R[j, i] + R[i, j]) / s
        q[1 + k] = (R[k, i] + R[i, k]) / s
    q = np.array(q)
    return q / np.linalg.norm(q)


def turn(Rd):
    """A rotation expressed in the simulation's frame -> in FreeCAD's frame (the two differ by 180 degrees about Z)."""
    return RZ180 @ Rd @ RZ180


def train_poses(bodies, rear_m, ball_m):
    """FreeCAD poses of every body, from the simulation's.
    bodies: {name: dict(pos0=FreeCAD build position m, R0, p0=simulation start rotation / position, R, p=now, parent=chassis name or None)}
    returns {name: (position m, quaternion w x y z)}."""
    chassis = sorted((n for n, b in bodies.items() if b["parent"] is None), key=lambda n: int(n[1:]))
    Rc = {n: turn(bodies[n]["R"] @ bodies[n]["R0"].T) for n in chassis}
    pos = {}
    if chassis:
        b = bodies[chassis[0]]
        pos[chassis[0]] = np.asarray(b["pos0"]) + RZ180 @ (b["p"] - b["p0"])       # the lead chassis: build pose plus the simulation's displacement
    for prev, n in zip(chassis, chassis[1:]):                                       # each next chassis hangs on the previous one's rear ball
        pos[n] = pos[prev] + Rc[prev] @ [rear_m, 0, 0] + Rc[n] @ [ball_m, 0, 0]
    out = {n: (pos[n], mat_to_quat(Rc[n])) for n in chassis}
    for n, b in bodies.items():
        if b["parent"] is None:
            continue
        c = bodies[b["parent"]]
        spin = (c["R"].T @ b["R"]) @ (c["R0"].T @ b["R0"]).T                       # wheel relative to its chassis, now against the start
        Rw = Rc[b["parent"]] @ turn(spin)
        wp = pos[b["parent"]] + Rc[b["parent"]] @ (np.asarray(b["pos0"]) - np.asarray(c["pos0"]))
        out[n] = (wp, mat_to_quat(Rw))
    return out


class FreeCadLink:
    def __init__(self, port=9871, host="127.0.0.1", rate_hz=30.0, launch=True):
        self.addr = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.period = 1.0 / rate_hz
        self.launch = launch
        self.proc = None
        self.n = None            # chassis count of the train FreeCAD has loaded
        self.start = {}          # FreeCAD body name -> (sim body id, build position m, R0, p0, parent)
        self.seq = 0
        self.t_next = 0.0
        sys.path.insert(0, str(SUB))
        import train_spec
        self.spec = train_spec
        self.closed = False
        atexit.register(self.close)          # also on Ctrl+C or an error: do not leave FreeCAD open

    def bind(self, model, data, n_trailers):
        """Call after the model is built and before stepping: records every body's start pose, and starts FreeCAD or asks it for the right train."""
        import mujoco
        mujoco.mj_forward(model, data)
        build = self.spec.build(n_trailers)["bodies"]
        self.start = {}
        for sim_name, fc_name in body_map(n_trailers).items():
            bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, sim_name)
            if bid < 0 or fc_name not in build:
                print(f"[FreeCAD] no body {sim_name} in the simulation for {fc_name}: not animated")
                continue
            parent = fc_name[:-2] if fc_name.endswith("w") else None          # c1lw sits on c1
            self.start[fc_name] = (bid, np.array(build[fc_name]["pos"]) * 1e-3, data.xmat[bid].reshape(3, 3).copy(), data.xpos[bid].copy(), parent)
        self.t_next = 0.0
        if self.n is None and self.launch:
            self._start(n_trailers)
        elif self.n != n_trailers:
            self.sock.sendto(json.dumps({"train": n_trailers}).encode(), self.addr)
        self.n = n_trailers
        print(f"[FreeCAD] animating {len(self.start)} bodies of a {n_trailers}-chassis train on UDP {self.addr[1]}")

    def _start(self, n):
        script = SUB / "animate.py"
        env = os.environ.copy()
        env["AGV_TRAIN_N"] = str(n)
        env["AGV_UDP_PORT"] = str(self.addr[1])
        try:
            self.proc = subprocess.Popen([FREECAD_EXE, str(script)], env=env)
            delay = float(os.environ.get("AGV_FC_DELAY", 5))        # let FreeCAD load the train and open its receiver before the run starts
            print(f"[FreeCAD] waiting {delay:g} s for FreeCAD to load (AGV_FC_DELAY to change)")
            time.sleep(delay)
        except OSError as exc:
            print(f"[FreeCAD] could not start {FREECAD_EXE}: {exc} (set AGV_FREECAD, or start FreeCAD yourself and run animate.py)")

    def send(self, data):
        """Call every simulation step; sends at most `rate_hz` packets per simulated second."""
        if data.time < self.t_next - 1.0:      # a new segment restarted the clock
            self.t_next = 0.0
        if data.time < self.t_next or not self.start:
            return
        self.t_next = data.time + self.period
        bodies = {n: dict(pos0=pos0, R0=R0, p0=p0, R=data.xmat[bid].reshape(3, 3), p=data.xpos[bid], parent=parent)
                  for n, (bid, pos0, R0, p0, parent) in self.start.items()}
        poses = train_poses(bodies, self.spec.REAR_OFF * 1e-3, self.spec.BALL_OFF * 1e-3)
        b = {n: [*map(float, pos), *map(float, q)] for n, (pos, q) in poses.items()}
        self.seq += 1
        self.sock.sendto(json.dumps({"v": 1, "t": float(data.time), "n": self.seq, "b": b}).encode(), self.addr)

    def close(self, wait_s: float = 10.0):
        """Ask FreeCAD to close; if this link started it and it is still there after `wait_s`, end it.
        STOP is repeated because it is UDP: while FreeCAD is busy drawing, its queue of poses fills and packets are dropped."""
        if self.closed:
            return
        self.closed = True
        atexit.unregister(self.close)
        try:
            for _ in range(5):
                self.sock.sendto(b"STOP", self.addr)
                if self.proc is None or self.proc.poll() is not None:
                    break
                time.sleep(0.4)
        finally:
            self.sock.close()
            if self.proc is not None:
                end_process(self.proc, "FreeCAD", wait_s)
