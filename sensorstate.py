"""Live exist / noise switches for the simulated sensors (no Tk, no MuJoCo, so they can be tested headless).

Each sensor has 'exist' (off: the controller gets nothing, a zero reading) and 'noise' (off: a clean value). They start from the config
(imu.enabled, gnss.enabled, loadcell.enabled; noise on where the config has noise) and are applied live: the config fields they stand for
are overridden with dataclasses.replace (cfg_overrides, like the algorithm flags), and the sandbox zeroes or noisifies the readings it
makes itself (IR camera, encoders, chassis pitch).
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

SENSORS = (
    ("enc", "Hinge encoders (yaw, pitch, roll)"),
    ("ir", "IR camera (relative R/P/Y of a hitch)"),
    ("imu", "IMU (chassis pitch, pitch rate)"),
    ("loadcell", "Cable load cells"),
    ("gnss", "GNSS (lead position)"),
    ("slide", "Bar slide lead screw (delay, speed limit; noise = backlash + jitter)"),
    ("brace", "Brace lead screw (delay, speed limit; noise = backlash + jitter)"),
)
IR_NOISE_DEFAULT_DEG = 0.3          # PLACEHOLDER: used when 'noise' is ticked but the config says the camera is perfect (ir_camera.noise_std_deg = 0)
ENC_NOISE_DEFAULT_DEG = 0.1         # PLACEHOLDER: hinge encoder noise (there is no encoder model in the config yet)


@dataclass
class Switch:
    exist: bool = True
    noise: bool = False


class SensorState:
    def __init__(self, cfg):
        self.base = cfg
        self.sw = {
            "enc": Switch(True, False),
            "ir": Switch(True, cfg.ir_noise_std_deg > 0.0),
            "imu": Switch(bool(cfg.imu_enabled), True),
            "loadcell": Switch(bool(cfg.loadcell_enabled), cfg.loadcell_noise_n > 0.0),
            "gnss": Switch(bool(cfg.gnss_enabled), cfg.gnss_pos_noise_m > 0.0),
            "brace": Switch(True, False),
            "slide": Switch(True, False),
        }
        self.rng = np.random.default_rng(7)

    def exist(self, key: str) -> bool:
        return self.sw[key].exist

    def noisy(self, key: str) -> bool:
        return self.sw[key].noise

    def sig(self) -> tuple:
        return tuple((k, s.exist, s.noise) for k, s in self.sw.items())

    def copy_from(self, old: "SensorState") -> None:
        if old is not None:
            for k, s in old.sw.items():
                if k in self.sw:
                    self.sw[k] = Switch(s.exist, s.noise)

    # -- config fields the switches stand for ------------------------------------------------------------------------
    def cfg_overrides(self) -> dict:
        c, sw = self.base, self.sw
        out = {
            "imu_enabled": sw["imu"].exist,
            "gnss_enabled": sw["gnss"].exist,
            "loadcell_enabled": sw["loadcell"].exist,
            "ir_noise_std_deg": (c.ir_noise_std_deg or IR_NOISE_DEFAULT_DEG) if sw["ir"].noise else 0.0,
        }
        if not sw["imu"].noise:
            out.update(imu_acc_noise_ug_rthz=(0.0, 0.0, 0.0), imu_gyro_noise_dps_rthz=0.0, imu_acc_offset_mg=0.0, imu_gyro_offset_dps=0.0)
        if not sw["gnss"].noise:
            out.update(gnss_pos_noise_m=0.0, gnss_vel_noise_mps=0.0, gnss_bias_m=0.0)
        if not sw["loadcell"].noise:
            out.update(loadcell_noise_n=0.0)
        return out

    # -- readings the sandbox makes itself ---------------------------------------------------------------------------
    def encoder(self, rad: float) -> float:
        s = self.sw["enc"]
        if not s.exist:
            return 0.0
        return float(rad + (self.rng.normal(0.0, np.radians(ENC_NOISE_DEFAULT_DEG)) if s.noise else 0.0))

    def imu_pitch(self, pitch: float, rate: float) -> tuple[float, float]:
        """(pitch rad, rate rad/s) as the chassis IMU would report them. Tilt noise from the accelerometer density over its bandwidth,
        rate noise from the gyro density over its bandwidth (the datasheet numbers in the config)."""
        s, c = self.sw["imu"], self.base
        if not s.exist:
            return 0.0, 0.0
        if s.noise:
            acc_g = float(np.mean(c.imu_acc_noise_ug_rthz[:2])) * 1e-6 * np.sqrt(c.imu_acc_bw_hz)
            gyr = np.radians(c.imu_gyro_noise_dps_rthz * np.sqrt(c.imu_gyro_bw_hz))
            pitch += float(self.rng.normal(0.0, acc_g)) + np.radians(c.imu_acc_offset_mg * 1e-3 / 9.81 * 57.3) * 0.0
            rate += float(self.rng.normal(0.0, gyr))
        return float(pitch), float(rate)
