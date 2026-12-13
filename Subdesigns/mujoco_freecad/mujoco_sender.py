"""Run the train model and stream body poses to FreeCAD over UDP (default port 9871;
telemetry to PlotJuggler stays on 9870).

packet (JSON, one datagram):  {"v":1, "t":sim_time_s, "n":seq, "b":{"c1":[x,y,z,qw,qx,qy,qz], ...}}
units: metres, MuJoCo quaternion order w,x,y,z, world frame = build frame of train_spec.py.

usage: python mujoco_sender.py [--port 9871] [--host 127.0.0.1] [--rate 30] [--v -0.3] [--yawrate 0.1] [--viewer]
c1 is driven kinematically (forward is -X); the rest follow through the ball joints, wheels spin to match.
"""
import argparse, json, socket, time
import mujoco
import numpy as np
import gen_mjcf
import train_spec as S


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=9871)
    ap.add_argument("--rate", type=float, default=30.0)
    ap.add_argument("--v", type=float, default=-0.3, help="c1 speed along x, m/s (negative = forward)")
    ap.add_argument("--yawrate", type=float, default=0.1, help="c1 yaw rate rad/s")
    ap.add_argument("--model", default=None, help="MJCF file (default: generated from train_spec.py)")
    ap.add_argument("--viewer", action="store_true")
    ap.add_argument("--passive", action="store_true",
                    help="no scripted motion; opens the viewer so you can drag bodies (double-click a body, Ctrl+right-drag to push, Ctrl+left-drag to rotate)")
    a = ap.parse_args()

    model = (mujoco.MjModel.from_xml_path(a.model) if a.model
             else mujoco.MjModel.from_xml_string(gen_mjcf.main()))
    data = mujoco.MjData(model)
    sp = S.build()
    names = [n for n in sp["order"]]
    ids = {n: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, n) for n in names}
    wheel_acts = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"{n}_drive")
                  for n in names if sp["bodies"][n]["joint"] == "wheel"]
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    addr = (a.host, a.port)
    free_dof = model.joint("c1_free").dofadr[0]
    v_body = np.array([a.v, 0, 0])
    wheel_rate = abs(a.v) / (S.WHEEL_R * 1e-3) * (1 if a.v < 0 else -1)
    if a.passive:   # wheels roll freely: switch the velocity servos off
        model.actuator_gainprm[:, 0] = 0
        model.actuator_biasprm[:, :3] = 0
    viewer = None
    if a.viewer or a.passive:
        from mujoco import viewer as mjviewer
        viewer = mjviewer.launch_passive(model, data)
    seq, t_next, wall0 = 0, 0.0, time.time()
    print(f"[sender] streaming {len(ids)} bodies to {addr}")
    try:
        while viewer is None or viewer.is_running():
            # kinematic drive of c1: body-frame velocity -> world
            if not a.passive:
              R = data.xmat[ids["c1"]].reshape(3, 3)
              data.qvel[free_dof:free_dof + 3] = R @ v_body
              data.qvel[free_dof + 3:free_dof + 6] = np.array([0, 0, a.yawrate])
              for i in wheel_acts:
                data.ctrl[i] = wheel_rate
            mujoco.mj_step(model, data)
            if data.time >= t_next:
                t_next += 1.0 / a.rate
                pkt = {"v": 1, "t": round(data.time, 4), "n": seq,
                       "b": {n: [round(float(x), 6) for x in (*data.xpos[ids[n]], *data.xquat[ids[n]])] for n in names}}
                sock.sendto(json.dumps(pkt).encode(), addr)
                seq += 1
                if viewer:
                    viewer.sync()
            # pace to wall clock
            lag = data.time - (time.time() - wall0)
            if lag > 0:
                time.sleep(lag)
    except KeyboardInterrupt:
        pass
    finally:   # tell the FreeCAD receiver to shut down (UDP can drop packets, so send a few)
        for _ in range(3):
            sock.sendto(b"STOP", addr)
            time.sleep(0.02)
        sock.close()
        print("[sender] stopped, STOP sent")


if __name__ == "__main__":
    main()
