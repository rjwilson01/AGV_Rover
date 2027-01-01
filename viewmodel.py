"""Manual model review: build the model from the preset (+ one set of test files) and drive every actuator by hand
(see manual.py). No controller, no CSV, no PlotJuggler, no files written unless --dump-xml is given."""
import math
import time
from pathlib import Path

import mujoco
import mujoco.viewer

from bar_geometry import bar_packaging_warnings, pivot_x_m
from config import cg_above_axle_m
from sandbox import Sandbox
from xml_builder import generate_mujoco_xml


BASE_MODES = ("free", "fixed", "planar")
BASE_NOTE = {"fixed": "welded to the world: the train cannot move, only chassis that are free to spin show wheel rotation",
             "planar": "slides in x and y but cannot turn: the train cannot steer"}


def apply_view_options(xml: str, base: str = "free", frictionless: bool = False) -> str:
    """Tweak the generated MJCF for hand testing (view mode only).

    base: 'free'   - the lead trailer is free (normal);
          'fixed'  - no root joint, so the lead is welded to the world and only the hitches/bars move;
          'planar' - two slide joints (x, y): the lead can translate over the ground but not rotate or lift.
    frictionless: floor friction 0 and condim=1 on every geom. (MuJoCo uses the larger friction of the two geoms in
          contact, so zeroing the floor alone is not enough: condim=1 removes all tangential contact force.)
    """
    if base not in BASE_MODES:
        raise ValueError(f"base must be one of {BASE_MODES}, got {base!r}")
    root = '<freejoint name="root_jnt"/>'
    if base != "free":
        if root not in xml:
            raise ValueError("no root freejoint found in the generated model")
        repl = "" if base == "fixed" else (
            '<joint name="root_x" type="slide" axis="1 0 0"/><joint name="root_y" type="slide" axis="0 1 0"/>')
        xml = xml.replace(root, repl, 1)
    if frictionless:
        import re
        xml = re.sub(r'(<geom name="ground"[^>]*?)friction="[^"]*"', r'\1friction="0 0 0"', xml)
        i = xml.index("<option ")
        j = xml.index("/>", i) + 2
        xml = xml[:j] + '\n\t<default><geom condim="1"/></default>' + xml[j:]
    return xml


def describe(cfg, model) -> list[str]:
    mass = [float(model.body(i).mass[0]) if hasattr(model.body(i).mass, "__len__") else float(model.body(i).mass)
            for i in range(model.nbody)]
    lines = [
        f"controller {cfg.controller_class} | chassis {cfg.chassis_type} | bar_yaw_control {cfg.bar_yaw_control} | trailers {cfg.num_trailers}",
        f"test files: {cfg.test_name or '(defaults)'}",
        f"model: {model.nbody} bodies, {model.njnt} joints, {model.ngeom} geoms, {model.ntendon} tendons, {model.nu} actuators, {model.nsensor} sensors",
        f"total mass {sum(mass):.1f} kg",
        f"wheel radius {cfg.wheel_radius_m:.3f} m | axle offset {cfg.wheel_z_offset_m:+.3f} m | track {cfg.track_width_m:.3f} m | "
        f"clearance {cfg.wheel_radius_m - cfg.wheel_z_offset_m - cfg.chassis_half_height_m:.3f} m",
        f"CG {cg_above_axle_m(cfg):+.3f} m above the axle (negative = pitch-stable)",
        f"chassis {2 * cfg.chassis_half_len_m:.2f} x {2 * cfg.chassis_half_width_m:.2f} m | bar pivot {pivot_x_m(cfg):.2f} m from the chassis centre",
        f"bars: rear {cfg.rear_bar_range_m} m, front {cfg.front_bar_range_m} m | joint yaw range {cfg.yaw_angle_range_deg} deg",
    ]
    lines += [f"WARNING: {w}" for w in bar_packaging_warnings(cfg)]
    return lines


# GLFW key codes the viewer passes to key_callback
SHOW_KEYS = {290: "main", 291: "forces", 292: "config", 293: "params", 294: "all", 295: "levels"}


def view_model(cfg, dump_xml: str | None = None, base: str = "fixed", frictionless: bool = False, session=None,
               plotjuggler: bool = False, fc=None) -> int:
    """Open the model with physics running, the REAL controller in the loop on manual inputs, and a pop-out Tk window
    with a switch per algorithm, the set-points, and live commanded-vs-measured values. Nothing is logged.

    With a ConfigSession the pop-out also offers a config-file list and a parameter list; live parameters are applied to the
    running controller, and parameters that change the XML are applied by 'Reload XML' (the model and viewer are rebuilt,
    the set-points and switches are kept)."""
    win = None
    prev_ctl = None
    first = True
    app = {"sb": None, "tm": None}

    def set_recording(on: bool) -> str:
        """Record telemetry: the same CSV + UDP stream (+ PlotJuggler) as a normal run, from the sandbox state."""
        if on and app["tm"] is None:
            from telemetry import TelemetryManager
            c = app["sb"].cfg
            meta = {"controller": c.controller_class, "view": "manual sandbox", "base": base,
                    "frictionless": frictionless, "files": ",".join(session.enabled) if session else "",
                    "manual_edits": session.command_line() if session else ""}
            app["tm"] = TelemetryManager(Path(__file__).resolve().parent, udp_host=c.udp_host, udp_port=c.udp_port, enable_csv=True,
                                         csv_name="sim_view_log.csv", launch_pj=bool(plotjuggler or c.launch_plotjuggler),
                                         bar_yaw=c.bar_yaw_control, meta=meta, keep_pj=c.plotjuggler_keep_open, num_joints=c.num_trailers - 1)
            return "recording to sim_view_log.csv (and UDP for PlotJuggler)"
        if not on and app["tm"] is not None:
            tm, app["tm"] = app["tm"], None
            n = len(tm.csv_rows)
            tm.close()
            return f"saved {n} rows to sim_view_log.csv"
        return ""

    def on_change():
        try:
            app["sb"].apply_cfg(session.live_cfg())
        except Exception as exc:                                    # e.g. a value the loader rejects: keep running
            print(f"[view] could not apply the change: {exc}")

    while True:
        if session is not None:
            cfg = session.cfg()
            session.mark_built()
        xml = apply_view_options(generate_mujoco_xml(cfg), base, frictionless)
        if dump_xml and first:
            Path(dump_xml).write_text(xml)
            print(f"[view] wrote {dump_xml}")
        model = mujoco.MjModel.from_xml_string(xml)
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        if fc is not None:
            fc.bind(model, data, cfg.num_trailers)
        sb = Sandbox(cfg, model, data)
        sb.base = base
        if prev_ctl is not None:
            sb.ctl.copy_state_from(prev_ctl)
        app["sb"] = sb
        ctl = sb.ctl
        print(("[view] MANUAL sandbox: physics runs with the real controller on your inputs; switch each algorithm on/off and "
               "set the inputs in the pop-out window (or with the keys). Nothing is logged or written.") if first else "[view] model reloaded")
        if base != "free":
            print(f"[view] NOTE: --base {base} holds trailer 1 ({BASE_NOTE[base]}). To drive the whole train or try the lead swap, use --base free.")
        print(f"[view] base={base} | floor {'FRICTIONLESS' if frictionless else 'normal friction'}")
        for line in describe(cfg, model):
            print("   " + line)

        if first:
            try:
                from tkpanel import ControlWindow
                win = ControlWindow(ctl, sandbox=sb, session=session, on_change=on_change, on_record=set_recording,
                                    show=(cfg.view_show_force_window, cfg.view_show_config_window, cfg.view_show_param_window))
                if plotjuggler or cfg.launch_plotjuggler:           # asked for: record from the start, which opens PlotJuggler
                    win.start_recording()
            except Exception as exc:                                # no Tk (or no display): use the viewer overlay instead
                print(f"[view] pop-out window unavailable ({exc}); using the on-screen panel in the viewer")
        elif win is not None:
            win.rebind(ctl, sb)
            win.update_reload_state()
        first = False

        def on_key(code, ctl=ctl):
            name = SHOW_KEYS.get(code)
            if name is not None:                                     # F1..F4 / F5 bring windows back (handled in the Tk thread)
                if win is not None:
                    win.request_show(name)
                return
            ctl.key(code)

        reload_requested = False
        with mujoco.viewer.launch_passive(model, data, key_callback=on_key) as viewer:
            # initial camera: far enough out for the whole train (and its plates), looking at its middle; [viewer] camera_distance_m is the minimum
            train_len = (cfg.num_trailers - 1) * (cfg.rear_bar_range_m[1] + cfg.front_bar_range_m[1]) + 2.0 * cfg.chassis_half_len_m
            viewer.cam.distance = max(float(cfg.camera_distance_m), 0.9 * train_len + 4.0)
            viewer.cam.lookat[:] = [-0.5 * (train_len - 2.0 * cfg.chassis_half_len_m), 0.0, 0.3]
            rtf_wall, rtf_sim = time.time(), float(data.time)
            dt_sim = float(model.opt.timestep)
            ovh, tstep = 0.0, dt_sim                                 # smoothed: wall time per frame outside the physics, wall time per mj_step
            last_ui = 0.0
            while viewer.is_running():
                t0 = time.time()
                if t0 - rtf_wall >= 1.0:                             # real-time factor, once a second
                    if float(data.time) >= rtf_sim:
                        ctl.rtf = (float(data.time) - rtf_sim) / (t0 - rtf_wall)
                    rtf_wall, rtf_sim = t0, float(data.time)
                sb.step()
                t_phys, n = 0.0, 1
                if ctl.paused:
                    mujoco.mj_forward(model, data)
                else:
                    if ctl.steps_per_frame > 0:
                        n = ctl.steps_per_frame
                    else:                                            # automatic: enough physics per frame to cover the frame's own overhead
                        n = int(min(max(math.ceil(ovh / max(dt_sim - tstep, 1e-4)), 1), ctl.max_steps_per_frame))
                    ctl.steps_now = n
                    tp = time.time()
                    for _ in range(n):
                        mujoco.mj_step(model, data)
                    t_phys = time.time() - tp
                    tstep = 0.9 * tstep + 0.1 * (t_phys / n)
                    if fc is not None:
                        fc.send(data)
                    if app["tm"] is not None:
                        sb.record_sample(app["tm"])
                ui_due = ctl.ui_hz <= 0.0 or (t0 - last_ui) >= 1.0 / ctl.ui_hz or ctl.paused
                if ui_due:
                    last_ui = t0
                    if win is not None:
                        if not win.update():
                            win = None                               # closed by the user: carry on with the viewer panel
                        elif win.take_reload():
                            reload_requested = True
                            break
                    try:
                        if win is None:
                            left, right = ctl.panel()
                            viewer.set_texts((mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_TOPLEFT, left, right))
                            viewer.set_texts((mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT, ctl.readout, ""))
                        else:
                            viewer.set_texts((mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                                              "F1 controls | F2 forces | F3 config files | F4 parameters | F5 all windows | F6 levels"
                                              + ("  [PHYSICS PAUSED]" if ctl.paused else ""), ""))
                    except Exception:
                        pass
                    viewer.sync()
                if t_phys > 0.0:
                    ovh = 0.9 * ovh + 0.1 * max((time.time() - t0) - t_phys, 0.0) if ovh > 0.0 else max((time.time() - t0) - t_phys, 0.0)
                time.sleep(max(0.0, n * dt_sim - (time.time() - t0)))
        if not reload_requested:
            set_recording(False)
            if fc is not None:
                fc.close()
            return 0
        prev_ctl = ctl
        print("[view] reloading the model with the current settings ...")
