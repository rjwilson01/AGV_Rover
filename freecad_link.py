"""Stream the simulation's body poses to FreeCAD so a normal run (main.py ... --tests / --view) is animated in the FreeCAD train.

  --freecad   on main.py: start FreeCAD with the train for this many chassis (train<N>.FCStd in the OneDrive mirror, built from
              the part files by Subdesigns/freecad_build_train.fcmacro) and stream poses to its receiver (Subdesigns/freecad_receive.fcmacro).

FreeCAD holds every part; the simulation only supplies the motion of its articulated bodies:
    sim trailer_<i>   ->  FreeCAD body c<i>          (the chassis SA4 and the motor mounts SA5 fixed to it)
    sim t<i>_l / _r   ->  FreeCAD body c<i>lw / c<i>rw   (the axle assemblies SA2)
The two models are the same machine but their geometry is not identical (sliding drawbars, different wheel offsets), so only the MOTION is sent: a
chassis turns about its own origin by the simulation's rotation and moves by its displacement, expressed in FreeCAD's frame; a wheel is attached to its chassis at
FreeCAD's own offset and takes the simulation's rotation (so it spins). FreeCAD's frame is the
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
    The body turns about ITS OWN origin by the simulation's rotation (turned into FreeCAD's frame, conjugated by Rz180) and its origin moves by
    the simulation's displacement (turned 180 degrees about Z); the two layouts need not coincide, so nothing is rotated about the world origin."""
    Rd = R @ R0.T
    Rf = RZ180 @ Rd @ RZ180
    pos = np.asarray(body_pos_m) + RZ180 @ (p - p0)
    return pos, mat_to_quat(Rf), Rf


def attach(parent_pos, parent_Rf, parent_build_m, child_build_m):
    """A body that is part of another (a wheel on its chassis): where it sits is the parent's pose applied to its offset in FreeCAD's own layout."""
    return parent_pos + parent_Rf @ (np.asarray(child_build_m) - np.asarray(parent_build_m))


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
            parent = fc_name[:-2] if fc_name.endswith("w") else None          # c1lw sits on c1
            self.bodies.append((bid, fc_name, np.array(build[fc_name]["pos"]) * 1e-3,
                                data.xmat[bid].reshape(3, 3).copy(), data.xpos[bid].copy(), parent))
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
        poses, b = {}, {}
        for bid, name, pos0, R0, p0, parent in self.bodies:          # chassis first (they come first in body_map), then the wheels on them
            pos, q, Rf = freecad_pose(R0, p0, data.xmat[bid].reshape(3, 3), data.xpos[bid], pos0)
            if parent in poses:
                ppos, pRf, ppos0 = poses[parent]
                pos = attach(ppos, pRf, ppos0, pos0)
            poses[name] = (pos, Rf, pos0)
            b[name] = [float(pos[0]), float(pos[1]), float(pos[2]), *map(float, q)]
        self.seq += 1
        self.sock.sendto(json.dumps({"v": 1, "t": float(data.time), "n": self.seq, "b": b}).encode(), self.addr)

    def close(self):
        try:
            self.sock.sendto(b"STOP", self.addr)
        finally:
            self.sock.close()
