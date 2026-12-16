"""Stream the simulation's body poses to FreeCAD so a normal run (main.py ... --tests / --view) is animated in the FreeCAD train.

  --freecad   on main.py: start FreeCAD with the train for this many chassis (train<N>.FCStd in the OneDrive mirror, built from
              the part files by Subdesigns/freecad_build_train.fcmacro) and stream poses to its receiver (Subdesigns/freecad_receive.fcmacro).

FreeCAD holds every part; the simulation only supplies the motion of its articulated bodies:
    sim trailer_<i>   ->  FreeCAD body c<i>          (the chassis SA4 and the motor mounts SA5 fixed to it)
    sim t<i>_l / _r   ->  FreeCAD body c<i>lw / c<i>rw   (the axle assemblies SA2)
The two models are the same machine but their hitch geometry is not identical (the simulation has sliding drawbars), so only the MOTION of
each body is sent: its displacement since the run started, expressed in FreeCAD's frame, applied to that body's build pose. FreeCAD's frame is the
simulation's turned 180 degrees about Z (the FreeCAD train leads in -X, the simulation in +X; left is -Y there and +Y here).
A different number of chassis in the next test segment makes the receiver load the matching train (train<N>.FCStd), built on the fly.

Packet (UDP, JSON): {"v":1,"t":sim_time,"n":seq,"b":{"c1":[x,y,z,qw,qx,qy,qz],...}} in metres; {"train":N} to load a train; "STOP" to end.
"""
import json
import os
import socket
import subprocess
import sys
from pathlib import Path

import numpy as np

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


def freecad_pose(R0, p0, R, p, body_pos_m):
    """Pose of a FreeCAD body now, from the simulation body's start pose (R0, p0) and current pose (R, p), world frame, metres.
    displacement D = T * T0^-1, turned into FreeCAD's frame (conjugated by Rz180), applied to the body's build position."""
    Rd = R @ R0.T
    pd = p - Rd @ p0
    Rf = RZ180 @ Rd @ RZ180
    pf = RZ180 @ pd
    pos = Rf @ np.asarray(body_pos_m) + pf
    return pos, mat_to_quat(Rf)


class FreeCadLink:
    def __init__(self, port=9871, host="127.0.0.1", rate_hz=30.0, launch=True):
        self.addr = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.period = 1.0 / rate_hz
        self.launch = launch
        self.proc = None
        self.n = None            # chassis count of the train FreeCAD has loaded
        self.bodies = []         # (sim body id, FreeCAD name, build pos m, R0, p0)
        self.seq = 0
        self.t_next = 0.0
        sys.path.insert(0, str(SUB))
        import train_spec
        self.spec = train_spec

    def bind(self, model, data, n_trailers):
        """Call after the model is built and before stepping: records every body's start pose, and starts FreeCAD or asks it for the right train."""
        import mujoco
        mujoco.mj_forward(model, data)
        build = self.spec.build(n_trailers)["bodies"]
        self.bodies = []
        for sim_name, fc_name in body_map(n_trailers).items():
            bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, sim_name)
            if bid < 0 or fc_name not in build:
                print(f"[FreeCAD] no body {sim_name} in the simulation for {fc_name}: not animated")
                continue
            self.bodies.append((bid, fc_name, np.array(build[fc_name]["pos"]) * 1e-3,
                                data.xmat[bid].reshape(3, 3).copy(), data.xpos[bid].copy()))
        self.t_next = 0.0
        if self.n is None and self.launch:
            self._start(n_trailers)
        elif self.n != n_trailers:
            self.sock.sendto(json.dumps({"train": n_trailers}).encode(), self.addr)
        self.n = n_trailers
        print(f"[FreeCAD] animating {len(self.bodies)} bodies of a {n_trailers}-chassis train on UDP {self.addr[1]}")

    def _start(self, n):
        script = SUB / "animate.py"
        env = os.environ.copy()
        env["AGV_TRAIN_N"] = str(n)
        env["AGV_UDP_PORT"] = str(self.addr[1])
        try:
            self.proc = subprocess.Popen([FREECAD_EXE, str(script)], env=env)
        except OSError as exc:
            print(f"[FreeCAD] could not start {FREECAD_EXE}: {exc} (set AGV_FREECAD, or start FreeCAD yourself and run animate.py)")

    def send(self, data):
        """Call every simulation step; sends at most `rate_hz` packets per simulated second."""
        if data.time < self.t_next - 1.0:      # a new segment restarted the clock
            self.t_next = 0.0
        if data.time < self.t_next or not self.bodies:
            return
        self.t_next = data.time + self.period
        b = {}
        for bid, name, pos0, R0, p0 in self.bodies:
            pos, q = freecad_pose(R0, p0, data.xmat[bid].reshape(3, 3), data.xpos[bid], pos0)
            b[name] = [float(pos[0]), float(pos[1]), float(pos[2]), *map(float, q)]
        self.seq += 1
        self.sock.sendto(json.dumps({"v": 1, "t": float(data.time), "n": self.seq, "b": b}).encode(), self.addr)

    def close(self):
        try:
            self.sock.sendto(b"STOP", self.addr)
        finally:
            self.sock.close()
