"""Layered control (snake_levels.py + A2Controller control_levels):   python test_levels.py   (no MuJoCo)."""
from __future__ import annotations

import math
from dataclasses import replace

import numpy as np

import snake_levels as lv
from BaseSnakeController import create_controller
from config import load_config

P = 0.30
R_RANGE = F_RANGE = (1.0, 1.5)


def test_straight_gives_zero_yaw_and_axle_spacing():
    arcs = [0.0, 2.4, 4.8]
    poses = lv.level2_poses(lambda d: 0.0, arcs)
    assert np.allclose([p[0] for p in poses], [0.0, -2.4, -4.8]) and np.allclose([p[2] for p in poses], 0.0)
    for l_r, l_f, yr, yf, psi in lv.level4_bars(poses, P, R_RANGE, F_RANGE):
        assert abs(l_r + l_f - 2.4) < 1e-9 and abs(yr) < 1e-9 and abs(yf) < 1e-9 and abs(psi) < 1e-9


def _ball_points(poses, j, l_r, l_f, yr, yf):
    xa, ya, ta = poses[j]; xb, yb, tb = poses[j + 1]
    rp = np.array([xa - P * np.cos(ta), ya - P * np.sin(ta)])              # tube pivots, P behind / ahead of the axle
    fp = np.array([xb + P * np.cos(tb), yb + P * np.sin(tb)])
    a = rp + (l_r - P) * np.array([np.cos(ta + np.pi + yr), np.sin(ta + np.pi + yr)])
    b = fp + (l_f - P) * np.array([np.cos(tb + yf), np.sin(tb + yf)])
    return a, b


def test_steady_circle_poses_lie_on_the_circle_and_the_ball_is_consistent():
    k = 0.2                                                      # left turn, radius 5 m, centre (0, 5)
    arcs = [0.0, 2.4, 4.8]
    poses = lv.level2_poses(lambda d: k, arcs, du=0.01)
    for x, y, th in poses:
        assert abs(np.hypot(x, y - 1.0 / k) - 1.0 / k) < 2e-3
    bars = lv.level4_bars(poses, P, (0.5, 3.0), (0.5, 3.0))
    for j, (l_r, l_f, yr, yf, psi) in enumerate(bars):
        assert psi < 0 and yr < 0, "left turn: follower yaw and rear tube yaw are negative"
        ball_a, ball_b = _ball_points(poses, j, l_r, l_f, yr, yf)
        assert np.linalg.norm(ball_a - ball_b) < 1e-9, "the two bars meet at the ball"
        assert abs(psi - (-k * 2.4)) < 5e-3


def test_clipped_bars_still_meet_at_a_ball_when_they_can_reach():
    poses = lv.level2_poses(lambda d: 0.2, [0.0, 2.4], du=0.01)
    l_r, l_f, yr, yf, psi = lv.level4_bars(poses, P, (1.2, 1.2), (1.2, 1.2))[0]      # forced to 1.2 + 1.2
    ball_a, ball_b = _ball_points(poses, 0, l_r, l_f, yr, yf)
    assert np.linalg.norm(ball_a - ball_b) < 1e-6


def test_wheels_run_each_chassis_round_its_own_radius():
    wheels, states = lv.level3_wheels(1.0, [0.0, 0.2, -0.2], 0.18, 0.5)
    assert abs(wheels[0] - wheels[1]) < 1e-12
    assert wheels[3] > wheels[2] and wheels[5] < wheels[4]       # left turn: right wheel faster; right turn: left faster
    assert states[1] == (1.0, 0.2)


def _train(seconds=30.0, dt=0.005, v=0.8, amp=0.25, understeer=1.0, trail="measured"):
    cfg = replace(load_config("A2"), num_trailers=3, control_levels=True, planner_enabled=False, levels_trail=trail)
    n = cfg.num_trailers
    ctl = create_controller(cfg)
    ctl.drive = lambda t: (v, amp * np.sin(2 * np.pi * t / 10.0))
    gap0 = cfg.rear_bar_range_m[1] + cfg.front_bar_range_m[1]
    pos = np.array([[-i * gap0, 0.0] for i in range(n)]); th = np.zeros(n)
    trail = [pos[0].copy()]
    worst = np.zeros(n)
    for step in range(int(seconds / dt)):
        ir = [(float(np.arctan2(np.sin(th[h + 1] - th[h]), np.cos(th[h + 1] - th[h]))), 0.0, 0.0) for h in range(n - 1)]
        wheels, _, _ = ctl.step(pos[0], th[0], ir_readings=ir)
        ctl.sim_time = step * dt
        for i in range(n):
            vi = cfg.wheel_radius_m * (wheels[2 * i] + wheels[2 * i + 1]) / 2.0
            wi = cfg.wheel_radius_m * (wheels[2 * i + 1] - wheels[2 * i]) / cfg.track_width_m
            if i == 0:
                wi *= understeer                                  # a lead that turns less than it is told to (drag)
            mid = th[i] + 0.5 * wi * dt
            pos[i] += vi * dt * np.array([np.cos(mid), np.sin(mid)]); th[i] += wi * dt
        if step % 4 == 0:
            trail.append(pos[0].copy())
        if step * dt > (n - 1) * gap0 / v + 1.0:                # judge once the last follower has reached where the lead started
            tr = np.array(trail)
            for i in range(1, n):
                worst[i] = max(worst[i], float(np.min(np.linalg.norm(tr - pos[i], axis=1))))
    return worst, ctl


def test_followers_stay_on_the_leads_trail_with_wheels_alone():
    worst, ctl = _train()
    assert worst[1] < 0.25 and worst[2] < 0.35, f"followers left the trail by {worst[1:]} m"
    assert all(len(b) == 2 for b in ctl.last_bar_lengths)


def test_followers_stay_on_the_real_trail_of_a_lead_that_understeers():
    worst, _ = _train(understeer=0.4, trail="measured")
    assert worst[1] < 0.25 and worst[2] < 0.35, f"followers left the lead's real trail by {worst[1:]} m"
    worst_cmd, _ = _train(understeer=0.4, trail="commanded")
    assert worst_cmd[2] > 2.0 * worst[2], "the commanded-curvature trail should do clearly worse here (that is why the trail is measured)"


def test_pose_errors_are_in_the_chassis_frame_and_zero_for_the_lead():
    des = [(0.0, 0.0, 0.0), (-3.0, 0.5, 0.0)]
    meas = [(0.0, 0.0, 0.0), (-3.2, 0.0, np.pi / 2)]            # follower faces left: its own long axis is world +y
    e = lv.pose_errors(des, meas)
    assert e[0] == (0.0, 0.0, 0.0)
    assert abs(e[1][0] - 0.5) < 1e-9 and abs(e[1][1] + 0.2) < 1e-9 and abs(e[1][2] + np.pi / 2) < 1e-9


def test_pose_correction_does_nothing_at_zero_error_and_turns_toward_the_pose():
    poses = [(0.0, 0.0, 0.0), (-3.0, 0.0, 0.0)]
    w0, s0 = lv.level3_wheels(1.0, [0.0, 0.0], 0.18, 0.5)
    w1, s1, _ = lv.level3_pose_correction(1.0, [0.0, 0.0], poses, poses, 0.18, 0.5)
    assert np.allclose(w0, w1) and s0 == s1
    left = [(0.0, 0.0, 0.0), (-3.0, 0.3, 0.0)]                  # desired is to the follower's left: it must turn left (w > 0)
    _, s, _ = lv.level3_pose_correction(1.0, [0.0, 0.0], left, poses, 0.18, 0.5)
    assert s[1][1] > 0.0 and s[0] == (1.0, 0.0)
    behind = [(0.0, 0.0, 0.0), (-3.5, 0.0, 0.0)]                # desired is behind: it slows
    _, s, _ = lv.level3_pose_correction(1.0, [0.0, 0.0], behind, poses, 0.18, 0.5)
    assert s[1][0] < 1.0


def test_manual_poses_drive_the_bars_and_the_wheels_pull_the_chassis_there():
    cfg = replace(load_config("A2"), num_trailers=3, control_levels=True, planner_enabled=False)
    n, dt, v = cfg.num_trailers, 0.02, 0.8
    ctl = create_controller(cfg)
    ctl.drive = lambda t: (v, 0.0)
    gap0 = cfg.rear_bar_range_m[1] + cfg.front_bar_range_m[1]
    pos = np.array([[-i * gap0, 0.0] for i in range(n)]); th = np.zeros(n)
    want = [(0.0, 0.0, 0.0)] + [(-i * gap0, 0.0, 0.0) for i in range(1, n)]
    want[1] = (-gap0 + 0.15, 0.35, 0.0)                          # chassis 2: 0.35 m to the left and a bit closer, same heading (a moving train can only hold
    # headings that suit the path: a pose turned away from the lead's direction drifts off at v*sin(angle), so that is not a steady target)
    ctl.levels_manual_poses = want
    for step in range(int(40.0 / dt)):
        ctl.measured_world = [(float(pos[i][0]), float(pos[i][1]), float(th[i])) for i in range(n)]
        ctl.sim_time = step * dt
        wheels, yaws, bars = ctl.step(pos[0], th[0])
        for i in range(n):
            vi = cfg.wheel_radius_m * (wheels[2 * i] + wheels[2 * i + 1]) / 2.0
            wi = cfg.wheel_radius_m * (wheels[2 * i + 1] - wheels[2 * i]) / cfg.track_width_m
            mid = th[i] + 0.5 * wi * dt
            pos[i] += vi * dt * np.array([np.cos(mid), np.sin(mid)]); th[i] += wi * dt
    lev = ctl.last_levels
    assert lev["manual"] and lev["poses"][1] == want[1]
    ex, ey, eth = lev["errors"][1]
    assert abs(ex) < 0.05 and abs(ey) < 0.05 and abs(eth) < 0.05, (ex, ey, eth)
    assert abs(ctl.last_bar_yaws[0][0]) > 0.02 and abs(ctl.last_bar_yaws[0][1]) > 0.02, "the tubes yaw toward the dragged pose (L4)"


def test_auto_mode_recovers_from_a_displaced_follower_with_the_correction_on():
    cfg = replace(load_config("A2"), num_trailers=3, control_levels=True, planner_enabled=False, levels_pose_correction=True)
    n, dt, v = cfg.num_trailers, 0.02, 0.8
    ctl = create_controller(cfg)
    ctl.drive = lambda t: (v, 0.15)
    gap0 = cfg.rear_bar_range_m[1] + cfg.front_bar_range_m[1]
    pos = np.array([[-i * gap0, 0.0] for i in range(n)]); th = np.zeros(n)
    pos[1] += [0.2, 0.5]; th[1] = 0.3; pos[2] += [-0.3, -0.4]; th[2] = -0.25      # shoved off the trail
    errs = []
    for step in range(int(80.0 / dt)):
        ctl.measured_world = [(float(pos[i][0]), float(pos[i][1]), float(th[i])) for i in range(n)]
        ctl.sim_time = step * dt
        wheels, _, _ = ctl.step(pos[0], th[0])
        for i in range(n):
            vi = cfg.wheel_radius_m * (wheels[2 * i] + wheels[2 * i + 1]) / 2.0
            wi = cfg.wheel_radius_m * (wheels[2 * i + 1] - wheels[2 * i]) / cfg.track_width_m
            mid = th[i] + 0.5 * wi * dt
            pos[i] += vi * dt * np.array([np.cos(mid), np.sin(mid)]); th[i] += wi * dt
        e = ctl.last_levels["errors"]
        errs.append(max(abs(e[i][1]) for i in (1, 2)))
    assert errs[0] > 0.3 and max(errs[-500:]) < 0.12, (errs[0], max(errs[-500:]))


def test_a_creeping_jittering_lead_at_rest_does_not_shorten_the_followers_spacing():
    """Regression (log 13:50): at rest the lead crept backwards a few cm; the arc length grew by every |step|, the desired spacing
    shrank by twice the creep, the bars pulled the followers in and the lead was pushed back further."""
    cfg = replace(load_config("A2"), num_trailers=3, control_levels=True, planner_enabled=False)
    ctl = create_controller(cfg)
    ctl.drive = lambda t: (0.0, 0.0)
    rng = np.random.default_rng(3)
    gap = cfg.rear_bar_range_m[1] + cfg.front_bar_range_m[1]
    for k in range(4000):
        x = -0.00005 * k + rng.normal(0, 0.004)                      # creeps back 0.2 m, plus noise
        y = rng.normal(0, 0.004)
        ctl.sim_time = k * 0.01
        ctl.step(np.array([x, y]), rng.normal(0, 0.01))
    lev = ctl.last_levels
    x, _ = -0.00005 * 3999, 0.0
    # the chassis stay where they were: in the lead's frame they are the build spacing plus the creep, never closer than that
    assert abs(lev["poses"][1][0] - (-gap - x)) < 0.03, lev["poses"][1]
    assert abs(lev["poses"][2][0] - (-2 * gap - x)) < 0.03, lev["poses"][2]
    assert all(l_r > 1.37 and l_f > 1.37 for l_r, l_f, *_ in lev["bars"]), lev["bars"]      # shorter by the creep (0.2 m split over two bars), no more


def test_without_measured_poses_levels_run_as_before_and_report_no_errors():
    cfg = replace(load_config("A2"), num_trailers=3, control_levels=True, planner_enabled=False)
    ctl = create_controller(cfg)
    ctl.drive = lambda t: (0.8, 0.1)
    ctl.step(np.zeros(2), 0.0)
    lev = ctl.last_levels
    assert lev["measured"] is None and lev["errors"] is None and not lev["manual"] and len(lev["trail"]) > 4 and len(lev["bar_points"]) == cfg.num_trailers - 1


def test_quick_trail_gives_the_same_poses():
    kappa_at = lambda d: 0.25 if d < 2.0 else -0.1 if d < 5.0 else 0.0
    pose_at = lv.trail_from_curvature(kappa_at)
    for a in (3.21, 0.0, 0.05, 0.151, 7.7, 2.0, 0.049, 7.7):         # in any order, on and between the steps
        assert np.allclose(pose_at(a), lv.level2_poses(kappa_at, [a])[0], atol=1e-9), a
    S = np.linspace(0.0, 8.0, 41)
    X, Y = np.cos(S / 3.0), np.sin(S / 3.0)
    for x, y, _, _ in [lv.trail_world(S, X, Y, 8.0, [a])[0] for a in (0.0, 1.234, 4.0, 9.0)]:
        assert abs(math.hypot(x, y) - 1.0) < 0.02


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn(); print("PASS", name)
