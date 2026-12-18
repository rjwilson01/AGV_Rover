import numpy as np
from BaseSnakeController import BaseSnakeController, STRAIGHT_LINE_YAW_EPS


class A1Controller(BaseSnakeController):
    """Controller for fixed-length drawbars with symmetric or asymmetric yaw limits."""

    def step(self, pos_xy, lead_hdg_rad: float, v_center=None, lookahead_dist=None, ir_readings=None, imu_readings=None):
        self.last_imu = imu_readings
        self._store_ir(ir_readings)
        v_cmd = self.cfg.v_center_mps if v_center is None else v_center
        drive = self._drive_cmd()
        if drive is not None:
            v_cmd = drive[0]
        ld_cmd = self._lookahead_for(v_cmd, lookahead_dist)
        num_wheels = 2 * self.num_trailers

        if self.prev_pos is not None:
            self.dist_traveled += float(np.linalg.norm(pos_xy - self.prev_pos))
        self.prev_pos = pos_xy.copy()

        target_pt, at_goal = self._get_lookahead_point(pos_xy, ld_cmd)
        self.last_lookahead = target_pt.copy()
        self._advance_reference()

        if drive is None and self._passed_end(pos_xy):
            return [0.0] * num_wheels, list(self.last_joint_yaws), list(self.last_bar_lengths)

        kappa = drive[1] if drive is not None else self._shape_curvature(self._compute_pure_pursuit_curvature(pos_xy, lead_hdg_rad, target_pt))
        if drive is not None:
            self.kappa_raw = self.kappa_shaped = float(kappa)
        self.path_history.append((self.dist_traveled, kappa))
        self._record_dev(kappa)

        r_bar = self.cfg.nominal_rear_bar_m
        f_bar = self.cfg.nominal_front_bar_m
        seg_pitch = r_bar + f_bar

        joint_yaws = []
        for j in range(self.num_joints):
            delay_m = max(0.0, j * seg_pitch + r_bar - self.cfg.actuator_lead_offset_m)
            k_j = self._follow_curvature(delay_m)
            raw_yaw = self.cfg.yaw_gain * k_j
            joint_yaws.append(float(np.clip(raw_yaw, self.yaw_min_rad, self.yaw_max_rad)))

        axle_yaws = [
            joint_yaws[0] if i == 0
            else joint_yaws[-1] if i == self.num_trailers - 1
            else 0.5 * (joint_yaws[i - 1] + joint_yaws[i])
            for i in range(self.num_trailers)
        ]

        wheel_vels = []
        eff_len = 0.5 * seg_pitch
        if self.cfg.wheel_speed_from_ir and ir_readings is not None:
            wheel_vels = self._ir_wheel_vels(v_cmd, kappa, self.last_bar_lengths, self._ref_curvature(0.0) if self._use_ref() else None)
            axle_yaws = []
        for psi in axle_yaws:
            if abs(psi) < STRAIGHT_LINE_YAW_EPS:
                wl = wr = v_cmd / self.cfg.wheel_radius_m
            else:
                turn_radius = eff_len / np.tan(psi / 2.0)
                wl = (v_cmd * (1.0 + self.cfg.track_width_m / (2.0 * turn_radius))) / self.cfg.wheel_radius_m
                wr = (v_cmd * (1.0 - self.cfg.track_width_m / (2.0 * turn_radius))) / self.cfg.wheel_radius_m
            wheel_vels.extend([wl, wr])
        if drive is not None and len(wheel_vels) >= 2:
            # Driven (joystick/sandbox): the lead turns from the COMMANDED curvature, not the delayed path history, so it can
            # start a turn from standstill or a held base. Left turn (kappa > 0): right wheel faster. Followers unchanged.
            half = 0.5 * self.cfg.track_width_m * float(kappa)
            wheel_vels[0] = v_cmd * (1.0 - half) / self.cfg.wheel_radius_m
            wheel_vels[1] = v_cmd * (1.0 + half) / self.cfg.wheel_radius_m

        self.last_joint_yaws = list(joint_yaws)
        return wheel_vels, joint_yaws, list(self.last_bar_lengths)
