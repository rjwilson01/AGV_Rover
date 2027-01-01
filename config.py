from dataclasses import dataclass
from pathlib import Path
import math
import tomllib


# Names are algorithm numbers (A1, A2, A3, A4) and chassis numbers with the same names (user, 2026-12-22): chassis A1 pairs with algorithm
# A1 and so on, see docs/nomenclature.md. The old chassis letters (A = A1, B = A2, C = A3) and the old descriptive names are still
# accepted so existing command lines and scripts keep working; they print nothing and are mapped here.
LEGACY_PRESETS = {"FixedDrawbarController": "A1", "VariableDrawbarController": "A2"}
LEGACY_CONTROLLERS = {"FixedDrawbarController": "A1Controller", "VariableDrawbarController": "A2Controller"}
LEGACY_CHASSIS = {"fixed": "A1", "variable": "A2", "A": "A1", "B": "A2", "C": "A3"}
CHASSIS_TYPES = {
    "A1": "fixed drawbars, passive 3-DOF ball joint (algorithm A1)",
    "A2": "telescoping drawbars with yaw tubes and four cables (algorithm A2)",
    "A3": "telescoping drawbars with yaw tubes, a pitch brace and a roll-free front bar, rigid tip, no cables (algorithm A3)",
    "A5": "fixed-length drawbar with a pitch brace at both ends, measured (passive) yaw, roll-free centre joint, rigid tip, no cables (algorithm A5)",
    "A4": "A2's bars, tubes and cables on a hanging chassis: large wheels, axles on ascenders above the frame (algorithm A4)",
}
CHASSIS_NOT_MODELLED: dict[str, str] = {}
CHASSIS_WITH_BARS = ("A2", "A3", "A4", "A5")  # chassis that have telescoping bars and yaw tubes (A2, A4: with cables; A3: brace bar, no cables)
CHASSIS_NO_CABLES = ("A3", "A5")             # the hitch is held by the bars alone: pitch by the brace, roll free, rigid tip, no cables


def _deep_merge(base: dict, override: dict) -> dict:
    """Recursively merge override dictionary into base dictionary."""
    merged = dict(base)
    for key, val in override.items():
        if key in merged and isinstance(merged[key], dict) and isinstance(val, dict):
            merged[key] = _deep_merge(merged[key], val)
        else:
            merged[key] = val
    return merged


@dataclass(frozen=True)
class AGVConfig:
    # Algorithm (controller class) and chassis type, ranges
    controller_class: str
    chassis_type: str          # A, B (C = brace bar, not modelled yet)
    rear_bar_range_m: tuple[float, float]
    front_bar_range_m: tuple[float, float]
    yaw_angle_range_deg: tuple[float, float]
    telescoping_kp: float
    telescoping_kv: float
    telescoping_max_force_n: float

    # Geometry
    num_trailers: int
    chassis_half_len_m: float
    chassis_half_width_m: float
    chassis_half_height_m: float
    wheel_y_offset_m: float
    wheel_z_offset_m: float
    wheel_radius_m: float
    wheel_half_width_m: float
    wheel_mass_kg: float
    lead_dry_mass_kg: float
    trailer_dry_mass_kg: float
    cable_anchor_y_m: float
    cable_anchor_z_m: float
    cable_preload_offset_m: float
    ball_joint_limit_deg: float
    ball_joint_damping: float

    # Tank Slosh
    water_liters_per_trailer: float
    slosh_mass_fraction: float
    slosh_pendulum_len_m: float
    slosh_roll_stiffness: float
    slosh_pitch_stiffness: float
    slosh_damping: float
    slosh_roll_limit_deg: float
    slosh_pitch_limit_deg: float

    # Actuators
    lead_wheel_kv: float
    trailer_wheel_kv: float
    capstan_kp: float
    capstan_kv: float
    capstan_max_pull_n: float

    # Controller
    active_path: str
    v_center_mps: float
    start_ramp_s: float
    lookahead_dist_m: float
    goal_tol_m: float
    max_curvature: float
    yaw_gain: float
    actuator_lead_offset_m: float
    use_ir_camera_feedback: bool
    waypoints: tuple[tuple[float, float], ...]

    # Simulation & Viewer
    udp_host: str
    udp_port: int
    stream_hz: float
    save_csv_log: bool
    post_stop_log_sec: float
    camera_distance_m: float
    camera_azimuth_deg: float
    camera_elevation_deg: float

    # Simulated IR camera (relative R/P/Y between adjacent trailers). Defaults = ideal sensor.
    ir_noise_std_deg: float = 0.0
    ir_latency_s: float = 0.0
    ir_quantization_deg: float = 0.0
    ir_seed: int = 0

    # Yaw-controlled drawbar tubes (see bar_geometry.py). Off = original rigid bars.
    bar_yaw_control: bool = False
    rear_bar_yaw_range_deg: tuple[float, float] = (-25.0, 25.0)
    front_bar_yaw_range_deg: tuple[float, float] = (-25.0, 25.0)
    bar_pivot_inset_m: float = 0.05             # tube pivot sits this far inside the chassis end
    bar_tube_outward_m: float | None = None     # tube length outward of the pivot (TOx); set = the bar ranges come from the tube geometry
    coupling_pin_spacing_m: float = 0.0         # coupling part: pitch pin to yaw pin (0 = single ball joint, as before)
    coupling_yaw_pin_range_deg: float = 85.0    # yaw pin travel either side of straight
    coupling_swivel_range_deg: float = 45.0     # roll swivel travel either side of straight
    bar_yaw_kp: float = 400.0                   # tube yaw position actuator gain (N*m per rad)
    bar_yaw_kv: float = 20.0                    # tube yaw actuator damping (N*m per rad/s)
    bar_yaw_max_torque_nm: float = 200.0
    bar_yaw_damping: float = 2.0                # passive hinge damping
    bar_yaw_hinge_margin_deg: float = 5.0       # hinge stop sits this far beyond the commanded range
    brace_pitch_kp: float = 8000.0              # A3: pitch brace position actuator gain (N*m per rad at the pitch hinge)
    brace_pitch_kv: float = 400.0               # A3: brace damping (N*m per rad/s)
    brace_pitch_max_torque_nm: float = 1500.0   # A3: brace torque limit at the pitch hinge
    slide_stroke_rate_mm_s: float = 20.0        # bar slide lead screw speed (PLACEHOLDER)
    slide_delay_s: float = 0.05                 # dead time before the bar screw moves (PLACEHOLDER)
    slide_backlash_mm: float = 0.5              # bar screw backlash, with the noise switch (PLACEHOLDER)
    slide_noise_mm: float = 0.2                 # bar screw jitter rms, with the noise switch (PLACEHOLDER)
    brace_stroke_rate_mm_s: float = 8.0         # lead screw speed (PLACEHOLDER)
    brace_delay_s: float = 0.05                 # dead time between command and screw moving (PLACEHOLDER)
    brace_backlash_mm: float = 0.5              # backlash, used when the noise switch is ticked (PLACEHOLDER)
    brace_noise_mm: float = 0.2                 # rms stroke jitter, used when the noise switch is ticked (PLACEHOLDER)
    brace_d_m: float = 0.35                     # A5: brace (above the drawbar) attachment along the drawbar from its pivot (PLACEHOLDER)
    brace_h_m: float = 0.25                     # A5: brace attachment on the chassis, above the drawbar pivot (PLACEHOLDER)
    brace_pitch_range_deg: float = 20.0         # A3: pitch hinge travel either side of level
    bar_roll_range_deg: float = 30.0            # A3: roll freedom of the follower's front bar, either side of level
    bar_roll_damping: float = 2.0               # A3: passive damping on the roll freedom

    # Follower wheel speeds from the MEASURED joint yaw (IR camera) via the hitch kinematics, not the commanded yaw
    wheel_use_ir_yaw: bool = False
    hitch_joint: str = "ball"                    # chassis A: 'ball' (passive 3-DOF) or 'yaw_roll' (yaw hinge c1rdby, rigid bar, roll hinge c2fdbo)
    control_levels: bool = False                # A2: layered control (snake_levels.py): wheels turn the path, bars from the desired chassis poses
    levels_pose_correction: bool = False        # A2 levels: L3 also nulls each chassis's measured-vs-desired pose error (needs measured poses: sandbox only so far)
    levels_trail: str = "measured"              # A2 levels: the path the followers take. 'measured' = where the lead really went (breadcrumbs); 'commanded' = the lead's commanded curvature history
    levels_kx: float = 1.0                      # L3 along-track gain (1/s)
    levels_ky: float = 1.0                      # L3 cross-track gain (1/m^2: w = ky * v * e_lat)
    levels_kth: float = 1.0                     # L3 heading gain (1/s)
    follower_wheel_law: str = "hitch"           # 'hitch': from measured hitch yaw; 'path': wheels steer, each follower tracks the lead's trail
    follower_lookahead_m: float = 0.6           # 'path' law: pure-pursuit lookahead on the lead's trail
    follower_long_gain: float = 1.0             # 'path' law: speed correction per metre of along-trail error (1/s)
    joint_yaw_sign: float = 1.0                 # -1 flips controller yaws to physical hinge/ball commands

    # --- Tooling / display ---
    launch_plotjuggler: bool = False
    plotjuggler_keep_open: bool = False
    drive_curvature_limit: float = 0.0
    view_lead_speed_mps: float = 0.0           # --view starting lead speed
    sim_timestep_s: float = 0.002              # MuJoCo step (XML)
    sim_integrator: str = "RK4"
    sim_gravity_mps2: float = 9.81
    ground_friction: tuple = (0.85, 0.005, 0.0005)   # sliding, torsional, rolling
    rough_height_mm: float = 0.0               # terrain.py
    rough_spacing_m: float = 1.0
    rough_seed: int = 1
    climb_height_m: float = 0.0
    climb_length_m: float = 30.0
    mound_height_m: float = 0.0
    mound_x_size_m: float = 5.0
    mound_y_size_m: float = 3.0
    mound_x_m: float = 7.0
    mound_y_m: float = 0.0
    stick_count: int = 0
    stick_diameter_mm: float = 30.0
    test_blocks: bool = True
    bar_slide_damping: float = 300.0           # telescoping-bar slide joints (XML)
    cable_damping: float = 200.0
    cable_strength: float = 1.0                 # scales the hitch cables' force, stiffness and damping (1 = as built, 0 = none); chassis B only
    cable_width_m: float = 0.005
    cable_anchor_z_low_m: float = 0.14         # lower cable anchor depth below the chassis centre (set by the loader)
    follower_max_speed_frac: float = 2.0       # follower speed limit, times the lead speed
    follower_max_yaw_rate: float = 3.0         # rad/s limit on the follower yaw rate in the wheel law
    nav_gnss_in_loop: bool = False             # controller gets the GNSS/gyro estimate instead of the true lead pose
    nav_use_gyro: bool = True
    nav_min_course_speed_mps: float = 0.15
    nav_course_tau_s: float = 2.0
    nav_pos_gain: float = 0.5
    view_pause_on_compression: bool = False    # --view: freeze the physics when a hitch goes into compression
    view_plates: bool = False                  # --view test rig: a tiltable plate under every chassis (mocap), each chassis tethered at its centre (horizontal + yaw only)
    view_plate_height_m: float = 0.12          # rig: plate surface height at its pivot (room for the tilt below the wheels)
    view_plate_height_max_m: float = 3.0       # rig: top of the plate height sliders (a continuous slope needs spacing x tan(slope): about 1.4 m for A2 at 20 deg)
    view_plate_height_rate_mps: float = 0.10   # rig: how fast a plate height follows its set-point (m/s)
    view_test_windows: bool = True              # runs (not --view): open the Forces and Levels windows (F2 / F6 hide or show)
    view_speed: float = 1.0                    # runs (not --view): speed against real time, 1 = real time, 0 = as fast as possible; the 3D view is then redrawn at ui_hz
    view_plate_rate_dps: float = 5.0           # rig: how fast a plate follows its set-point (deg/s)
    view_meshes: bool = False                  # --view: draw the CAD meshes (STL from FreeCAD, freecad_export_stl.fcmacro) instead of the simple chassis box and wheel cylinders
    view_mesh_dir: str = ""                     # folder of the STL files (blank = the 'meshes' folder beside the FreeCAD binaries, agv_paths)
    view_plate_friction: float = 0.02          # rig: sliding friction of the plates (their priority beats the wheels' mu)
    view_tether_k: float = 5000.0              # rig: horizontal tether stiffness at the chassis centre (N/m)
    view_tether_c: float = 600.0               # rig: horizontal tether damping (N*s/m)
    view_tether_yaw_k: float = 2500.0          # rig: yaw tether stiffness (N*m/rad)
    view_tether_yaw_c: float = 250.0           # rig: yaw tether damping (N*m*s/rad)
    view_steps_per_frame: int = 0              # --view: physics steps per frame (the controller runs once per frame). 0 = automatic: as many as keep up with real time
    view_max_steps_per_frame: int = 20         # --view: cap for the automatic setting (controller period = this x timestep)
    view_ui_hz: float = 15.0                   # --view: how often the Tk windows, charts and 3D view redraw (0 = every frame: slow, the sim then runs far below real time)
    view_show_force_window: bool = True        # --view sub-windows (can also be toggled in the control window)
    view_show_config_window: bool = True
    view_show_param_window: bool = True
    show_bar_overlay: bool = False             # orange (commanded) / green (measured) bar lines drawn over the model
    bar_min_engagement_m: float = 0.10         # minimum rod-in-tube overlap at full extension (build check)

    # --- Idealised reference path for the followers ---
    follow_ideal_path: bool = True             # followers use the smooth planned path's curvature, not the lead's history
    ref_smooth_m: float = 1.0                  # moving-average length applied to the reference curvature
    ref_progress_gain: float = 1.5             # max reference progress per metre the lead actually travels

    # --- Steering smoothness ---
    lookahead_gain_s: float = 2.0              # lookahead = max(lookahead_dist_m, gain * speed)
    curv_filter_m: float = 0.5                 # curvature low-pass length (distance domain); 0 = off
    curv_rate_limit_per_m: float = 0.6         # max change of curvature per metre travelled (1/m^2); 0 = off
    follower_min_speed_frac: float = 0.3       # follower speed floor as a fraction of the lead's commanded speed

    # --- Path planner ---
    planner_enabled: bool = True
    planner_margin: float = 0.85               # fraction of the hitch yaw range the planner may use
    planner_hitch_model: str = "legacy"        # "legacy" = hitch_angle formula; "three_part" = tube/yaw-pin/tube tracking + clearance model
    planner_spacing_m: float = 0.05
    planner_radius_cap_m: float = 8.0
    ref_dev_gain: float = 1.0                  # share of the lead's deviation from the ideal path passed on to followers (0 = pure ideal path)
    ref_dev_filter_m: float = 2.0              # distance low-pass on that deviation
    ref_dev_max: float = 0.35                  # clip on the deviation curvature, 1/m
    wheel_use_tube_geometry: bool = True        # follower wheel speeds use the ball's off-axis position from the tube yaws
    cable_use_measured_tubes: bool = True       # size the hitch cables for the measured tube angles (ball takes the lag)
    bar_pitch_limit: bool = True                # shorten the bars when hitch pitch would put a bar end on the ground
    bar_ground_margin_m: float = 0.06           # clearance kept under the bars (tube radius plus a little)
    planner_runout_m: float = 3.0              # straight extension past the goal; the train still stops at the real goal

    # --- Follower stall guard ---
    guard_enabled: bool = True
    guard_stall_ratio: float = 0.3
    guard_release_ratio: float = 0.6
    guard_stall_time_s: float = 0.5
    retension_guard: bool = False              # compression at a hitch (cable sum below its resting value) slows the trailer behind
    retension_baseline_s: float = 0.5          # resting cable sum is measured over the first this-many seconds
    retension_thresh_n: float = 30.0           # compression declared when the sum is this far below the baseline
    retension_gain_per_n: float = 0.005        # follower speed scale falls by this per N beyond the threshold
    retension_min_scale: float = 0.5
    retension_release_s: float = 1.0           # time to recover from min scale back to 1
    guard_min_cmd_mps: float = 0.15
    guard_ramp_s: float = 0.5

    # --- Lead GNSS (u-blox ZED-F9P class, RTK fixed) ---
    gnss_enabled: bool = True
    gnss_rate_hz: float = 10.0
    gnss_latency_s: float = 0.1
    gnss_pos_noise_m: float = 0.014
    gnss_bias_m: float = 0.01
    gnss_bias_tau_s: float = 10.0
    gnss_vel_noise_mps: float = 0.05
    gnss_outages_s: tuple = ()
    loadcell_enabled: bool = True              # simulated cable load cells (fixed end of each cable)
    loadcell_noise_n: float = 1.0
    loadcell_resolution_n: float = 0.5
    loadcell_range_n: float = 1000.0
    loadcell_bw_hz: float = 50.0
    loadcell_seed: int = 3
    bar_loadcell_enabled: bool = False         # optional axial force sensor on the bar (yaw-tube build)
    bar_force_sign: float = 1.0                # flip to -1 if a pull on the hitch reads negative
    gnss_seed: int = 2

    # --- IMU per trailer (defaults = Bosch BMI088 datasheet) ---
    imu_enabled: bool = True
    imu_rate_hz: float = 400.0
    imu_acc_noise_ug_rthz: tuple[float, float, float] = (160.0, 160.0, 190.0)
    imu_acc_bw_hz: float = 145.0
    imu_acc_offset_mg: float = 20.0
    imu_acc_range_g: float = 6.0
    imu_gyro_noise_dps_rthz: float = 0.014
    imu_gyro_bw_hz: float = 116.0
    imu_gyro_offset_dps: float = 1.0
    imu_gyro_g_sens_dps_per_g: float = 0.1
    imu_gyro_range_dps: float = 500.0
    imu_vibration_g_rms: float = 0.0            # extra broadband vibration on the accelerometer (engine/blade)
    imu_seed: int = 1

    # --- Mass layout (defaults reproduce the original model: all dry mass at the chassis centre) ---
    battery_mass_kg: float = 0.0                 # part of the dry mass, placed as its own block
    battery_z_m: float | None = None             # height vs chassis centre; None = axle height
    water_rigid_z_m: float = 0.06                # the non-sloshing water block
    slosh_pivot_z_m: float | None = None         # slosh pendulum pivot; None = chassis top + pendulum length

    # --- Test sequence info (set by load_config when test files are applied) ---
    test_name: str = ""
    test_duration_s: float | None = None

    # --- Derived Properties ---
    def descender_clearance_m(self, dip_deg: float) -> float:
        """Height of the lower cable anchor above the ground when the ground ahead of (or behind) the axle rises by dip_deg relative to
        the plane the chassis sits in (a dip or the foot of a slope; chassis parallel to the ground under its axle). Negative = a dig-in."""
        h = self.wheel_radius_m + self.cable_z(-1.0) - self.wheel_z_offset_m          # axle height + (anchor z - axle z)
        d = math.radians(dip_deg)
        return float(h * math.cos(d) - self.chassis_half_len_m * math.sin(d))

    def descender_clearance_level_m(self, slope_deg: float) -> float:
        """Tip height above the ground at the uphill chassis end when the chassis is held LEVEL (absolute pitch 0) on a steady slope.
        Exact: the wheel rests on the slope, the tip is level_h = axle height + (anchor z - axle z) above the axle plane."""
        t = math.radians(slope_deg)
        up = self.cable_z(-1.0) - self.wheel_z_offset_m
        return float(self.wheel_radius_m / math.cos(t) + up - self.chassis_half_len_m * math.tan(t))

    def cable_z(self, z_sign: float) -> float:
        """Cable anchor height in the chassis frame: upper bracket for z_sign > 0, lower descender end for z_sign < 0."""
        return self.cable_anchor_z_m if z_sign > 0 else -self.cable_anchor_z_low_m

    @property
    def num_joints(self) -> int:
        return self.num_trailers - 1

    @property
    def nominal_rear_bar_m(self) -> float:
        _, r_max = self.rear_bar_range_m
        return r_max

    @property
    def nominal_front_bar_m(self) -> float:
        _, f_max = self.front_bar_range_m
        return f_max

    @property
    def track_width_m(self) -> float:
        return 2.0 * self.wheel_y_offset_m


TEST_DIR = Path("configs") / "test"


def resolve_test_path(name: str) -> Path:
    """A bare name means configs/test/<name>.toml; anything with a folder or a .toml suffix is used as given."""
    base_dir = Path(__file__).resolve().parent
    p = Path(name)
    if not p.suffix:
        p = p.with_suffix(".toml")
    if len(p.parts) == 1:
        p = TEST_DIR / p
    return p if p.is_absolute() else base_dir / p


# Algorithm settings live in a sub-table named for the algorithm (controller.wheel_law.use_ir_yaw), the same names the Actuators window
# and the manual flags use. Old flat names still work in any TOML file and in --set: they are moved here as each file is read.
KEY_MOVES = {
    "controller.wheel_speed_from_ir": "controller.wheel_law.use_ir_yaw",       # a switch (true/false), not a speed or a factor
    "controller.follower_wheel_law": "controller.wheel_law.law",
    "controller.follower_lookahead_m": "controller.wheel_law.lookahead_m",
    "controller.follower_long_gain": "controller.wheel_law.long_gain",
    "controller.follower_min_speed_frac": "controller.wheel_law.min_speed_frac",
    "controller.follower_max_speed_frac": "controller.wheel_law.max_speed_frac",
    "controller.follower_max_yaw_rate": "controller.wheel_law.max_yaw_rate",
    "controller.wheel_use_tube_geometry": "controller.tube_geometry.enabled",
    "controller.bar_pitch_limit": "controller.pitch_limit.enabled",
    "controller.bar_ground_margin_m": "controller.pitch_limit.ground_margin_m",
    "controller.cable_use_measured_tubes": "controller.cable_measured.enabled",
    "controller.use_ir_camera_feedback": "controller.ball_hold_ir.enabled",
    "controller.levels_pose_correction": "controller.pose_corr.enabled",
}


def migrate_key(dotted_key: str) -> str:
    return KEY_MOVES.get(dotted_key, dotted_key)


def migrate_raw(raw: dict) -> dict:
    """Move any old flat algorithm keys of one TOML file's dict into their algorithm sub-table (new names win if both are present)."""
    out = {sec: (dict(tab) if isinstance(tab, dict) else tab) for sec, tab in raw.items()}
    for old, new in KEY_MOVES.items():
        osec, okey = old.split(".")
        tab = out.get(osec)
        if isinstance(tab, dict) and okey in tab:
            val = tab.pop(okey)
            *path, key = new.split(".")
            node = out
            for p in path:
                node = node.setdefault(p, {})
            node.setdefault(key, val)
    return out


def _parse_set(item: str) -> tuple[list[str], object]:
    """'section.key=value' -> (['section','key'], parsed value). Value is TOML (1.05, true, [1,2], "x")."""
    if "=" not in item:
        raise ValueError(f"--set needs section.key=value, got {item!r}")
    key, val = item.split("=", 1)
    try:
        parsed = tomllib.loads(f"v = {val.strip()}")["v"]
    except tomllib.TOMLDecodeError:
        parsed = val.strip()
    return migrate_key(key.strip()).split("."), parsed


def read_raw_config(
    impl_toml_path: Path | str | None = None,
    common_toml_path: Path | str | None = None,
    test_files=(),
    set_overrides=(),
) -> tuple[dict, list[dict]]:
    """Merged raw config: common < chassis < controller < each test file in order < --set overrides.

    Returns (raw, test_infos) where test_infos is one {file, TestName, duration_s} per test file."""
    base_dir = Path(__file__).resolve().parent

    common_path = Path(common_toml_path) if common_toml_path else base_dir / "configs" / "common.toml"
    if not common_path.is_absolute():
        common_path = base_dir / common_path

    if impl_toml_path is None:
        impl_path = base_dir / "configs" / "A1.toml"
    else:
        impl_path = Path(impl_toml_path)
        if impl_path.name in LEGACY_PRESETS:
            impl_path = impl_path.with_name(LEGACY_PRESETS[impl_path.name])
        if not impl_path.suffix:
            impl_path = base_dir / "configs" / f"{impl_path.name}.toml"
        elif not impl_path.is_absolute():
            impl_path = base_dir / impl_path

    with open(common_path, "rb") as f:
        common_raw = migrate_raw(tomllib.load(f))
    with open(impl_path, "rb") as f:
        impl_raw = migrate_raw(tomllib.load(f))

    # Chassis layer: configs/chassis/<id>.toml holds what depends on the chassis physics (size, wheels, masses, cable anchors and the
    # tuning constants matched to them). It sits between common and the controller file, which names the chassis.
    raw = common_raw
    chassis_name = impl_raw.get("drawbar", {}).get("chassis", impl_raw.get("drawbar", {}).get("mode"))
    if chassis_name is not None:
        chassis_path = base_dir / "configs" / "chassis" / f"{normalise_chassis(chassis_name)}.toml"
        if chassis_path.exists():
            with open(chassis_path, "rb") as f:
                raw = _deep_merge(raw, migrate_raw(tomllib.load(f)))
    raw = _deep_merge(raw, impl_raw)

    infos = []
    for name in test_files:
        tpath = resolve_test_path(name)
        if not tpath.exists():
            raise FileNotFoundError(f"test file not found: {tpath} (from {name!r})")
        with open(tpath, "rb") as f:
            t_raw = migrate_raw(tomllib.load(f))
        meta = t_raw.pop("test", {})      # [test] holds TestName / duration_s, not simulation parameters
        infos.append({
            "file": Path(name).stem,
            "TestName": str(meta.get("TestName", Path(name).stem)),
            "duration_s": float(meta["duration_s"]) if "duration_s" in meta else None,
        })
        raw = _deep_merge(raw, t_raw)

    for item in set_overrides:
        path, val = _parse_set(item)
        node = raw
        for k in path[:-1]:
            node = node.setdefault(k, {})
        node[path[-1]] = val
    return raw, infos


def _flatten(d: dict, prefix: str = "") -> dict:
    out = {}
    for k, v in d.items():
        key = f"{prefix}{k}"
        if isinstance(v, dict):
            out.update(_flatten(v, key + "."))
        else:
            out[key] = v
    return out


def config_diff(impl_toml_path=None, common_toml_path=None, test_files=(), set_overrides=()) -> dict:
    """Flat {'section.key': value} of everything that differs from the plain controller + common defaults."""
    base, _ = read_raw_config(impl_toml_path, common_toml_path)
    cur, _ = read_raw_config(impl_toml_path, common_toml_path, test_files, set_overrides)
    fb, fc = _flatten(base), _flatten(cur)
    return {k: v for k, v in fc.items() if fb.get(k, object()) != v}


def load_config(
    impl_toml_path: Path | str | None = None,
    common_toml_path: Path | str | None = None,
    test_files=(),
    set_overrides=(),
) -> AGVConfig:
    raw, infos = read_raw_config(impl_toml_path, common_toml_path, test_files, set_overrides)
    return config_from_raw(raw, infos)


def derived_bar_range_m(chassis_half_len_m: float, pivot_inset_m: float, tube_outward_m: float, min_cover_m: float) -> tuple[float, float]:
    """Drawbar range from the tube geometry, as bar length measured from the chassis centre to the yaw pin (the convention of
    [drawbar] rear_bar_range_m). With Cx the chassis half length, s the pivot set back from the chassis end, TOx the tube length outward
    of the pivot and p = Cx - s the pivot's distance from the centre, the tube runs inward from the pivot to the centre line, so reaching
    out from the pivot the rod gives:
        minimum reach = TOx                                   (rod fully in, its end at the tube's outer end)
        maximum reach = 2*TOx + Cx - s - min_cover           (the rod keeps min_cover inside the tube)
    and the bar length is p + reach."""
    p = chassis_half_len_m - pivot_inset_m
    return (p + tube_outward_m, p + 2.0 * tube_outward_m + p - min_cover_m)


def normalise_chassis(raw) -> str:
    """'A', 'B', 'fixed', 'a4' ... -> 'A1', 'A2', 'A4' (anything else is upper-cased and left for the caller to reject)."""
    key = str(raw)
    return LEGACY_CHASSIS.get(key.lower(), LEGACY_CHASSIS.get(key.upper(), key.upper()))


def _chassis_type(d: dict) -> str:
    """The chassis letter from [drawbar] chassis (or the old [drawbar] mode = fixed / variable)."""
    raw = d.get("chassis", d.get("mode"))
    if raw is None:
        raise KeyError("[drawbar] chassis is missing (A1, A2, A3 or A4)")
    letter = normalise_chassis(raw)
    if letter in CHASSIS_NOT_MODELLED:
        raise ValueError(f"[drawbar] chassis = {letter!r}: {CHASSIS_NOT_MODELLED[letter]}")
    if letter not in CHASSIS_TYPES:
        raise ValueError(f"[drawbar] chassis = {raw!r}: expected one of {', '.join(CHASSIS_TYPES)}")
    return letter


def config_from_raw(raw: dict, infos: list[dict] | None = None) -> AGVConfig:
    """Build the config from an already merged raw dict (the --view parameter window edits that dict directly)."""
    infos = infos or []
    test_name = " + ".join(i["TestName"] for i in infos)
    test_duration = next((i["duration_s"] for i in reversed(infos) if i["duration_s"] is not None), None)

    d = raw["drawbar"]
    g = raw["geometry"]
    s = raw["tank_slosh"]
    a = raw["actuators"]
    c = raw["controller"]
    sim = raw["simulation"]
    v = raw["viewer"]
    ir = raw.get("ir_camera", {})
    imu = raw.get("imu", {})
    bars = raw.get("bars", {})

    if bars.get("fixed_bar_length_m") is not None:
        # A5: one fixed bar length (chassis centre to the joint) for both bars: the range collapses to a point and the slide joints are not built
        r_min = r_max = f_min = f_max = float(bars["fixed_bar_length_m"])
    elif bars.get("tube_outward_m") is not None:
        # tube geometry decides the range: it replaces [drawbar] rear_bar_range_m / front_bar_range_m
        r_min, r_max = f_min, f_max = derived_bar_range_m(
            float(g["chassis_half_len_m"]), float(bars.get("pivot_inset_m", 0.05)),
            float(bars["tube_outward_m"]), float(bars.get("min_engagement_m", 0.10)))
    else:
        r_min, r_max = d["rear_bar_range_m"]
        f_min, f_max = d["front_bar_range_m"]
    yaw_min, yaw_max = d["yaw_angle_range_deg"]

    active_name = str(c["active_path"])
    raw_pts = raw["paths"][active_name]
    waypoints = tuple((float(x), float(y)) for x, y in raw_pts)

    return AGVConfig(
        controller_class=LEGACY_CONTROLLERS.get(str(d["controller_class"]), str(d["controller_class"])),
        chassis_type=_chassis_type(d),
        rear_bar_range_m=(float(r_min), float(r_max)),
        front_bar_range_m=(float(f_min), float(f_max)),
        yaw_angle_range_deg=(float(yaw_min), float(yaw_max)),
        telescoping_kp=float(d["telescoping_kp"]),
        telescoping_kv=float(d["telescoping_kv"]),
        telescoping_max_force_n=float(d["telescoping_max_force_n"]),
        num_trailers=int(g["num_trailers"]),
        chassis_half_len_m=float(g["chassis_half_len_m"]),
        chassis_half_width_m=float(g["chassis_half_width_m"]),
        chassis_half_height_m=float(g["chassis_half_height_m"]),
        wheel_y_offset_m=float(g["wheel_y_offset_m"]),
        wheel_z_offset_m=float(g["wheel_z_offset_m"]),
        wheel_radius_m=float(g["wheel_radius_m"]),
        wheel_half_width_m=float(g["wheel_half_width_m"]),
        wheel_mass_kg=float(g["wheel_mass_kg"]),
        lead_dry_mass_kg=float(g["lead_dry_mass_kg"]),
        trailer_dry_mass_kg=float(g["trailer_dry_mass_kg"]),
        cable_anchor_y_m=float(g["chassis_half_width_m"]) - float(g["cable_edge_gap_m"]),
        # derived from the chassis layer, unless a test file sets the anchor heights directly (cable_anchor_z_m = upper, cable_anchor_z_low_m = depth of the lower one)
        cable_anchor_z_m=float(g["cable_anchor_z_m"]) if "cable_anchor_z_m" in g else float(g["chassis_half_height_m"]) + float(g["cable_up_above_top_m"]),
        cable_anchor_z_low_m=float(g["cable_anchor_z_low_m"]) if "cable_anchor_z_low_m" in g else -(float(g["wheel_z_offset_m"]) + float(g["cable_low_rel_axle_m"])),
        cable_preload_offset_m=float(g["cable_preload_offset_m"]),
        ball_joint_limit_deg=float(g["ball_joint_limit_deg"]),
        ball_joint_damping=float(g["ball_joint_damping"]),
        water_liters_per_trailer=float(s["water_liters_per_trailer"]),
        slosh_mass_fraction=float(s["slosh_mass_fraction"]),
        slosh_pendulum_len_m=float(s["slosh_pendulum_len_m"]),
        slosh_roll_stiffness=float(s["slosh_roll_stiffness"]),
        slosh_pitch_stiffness=float(s["slosh_pitch_stiffness"]),
        slosh_damping=float(s["slosh_damping"]),
        slosh_roll_limit_deg=float(s["slosh_roll_limit_deg"]),
        slosh_pitch_limit_deg=float(s["slosh_pitch_limit_deg"]),
        lead_wheel_kv=float(a["lead_wheel_kv"]),
        trailer_wheel_kv=float(a["trailer_wheel_kv"]),
        capstan_kp=float(a["capstan_kp"]),
        capstan_kv=float(a["capstan_kv"]),
        capstan_max_pull_n=float(a["capstan_max_pull_n"]),
        active_path=active_name,
        v_center_mps=float(c["v_center_mps"]),
        start_ramp_s=float(c.get("start_ramp_s", 0.0)),
        launch_plotjuggler=bool(sim.get("launch_plotjuggler", False)),
        plotjuggler_keep_open=bool(sim.get("plotjuggler_keep_open", False)),
        show_bar_overlay=bool(v.get("show_bar_overlay", False)),
        view_lead_speed_mps=float(v.get("lead_speed_mps", 0.0)),
        sim_timestep_s=float(sim.get("timestep_s", 0.002)),
        sim_integrator=str(sim.get("integrator", "RK4")),
        sim_gravity_mps2=float(sim.get("gravity_mps2", 9.81)),
        ground_friction=tuple(float(x) for x in raw.get("terrain", {}).get("ground_friction", [0.85, 0.005, 0.0005])),
        rough_height_mm=float(raw.get("terrain", {}).get("rough_height_mm", 0.0)),
        rough_spacing_m=float(raw.get("terrain", {}).get("rough_spacing_m", 1.0)),
        rough_seed=int(raw.get("terrain", {}).get("rough_seed", 1)),
        climb_height_m=float(raw.get("terrain", {}).get("climb_height_m", 0.0)),
        climb_length_m=float(raw.get("terrain", {}).get("climb_length_m", 30.0)),
        mound_height_m=float(raw.get("terrain", {}).get("mound_height_m", 0.0)),
        mound_x_size_m=float(raw.get("terrain", {}).get("mound_x_size_m", 5.0)),
        mound_y_size_m=float(raw.get("terrain", {}).get("mound_y_size_m", 3.0)),
        mound_x_m=float(raw.get("terrain", {}).get("mound_x_m", 7.0)),
        mound_y_m=float(raw.get("terrain", {}).get("mound_y_m", 0.0)),
        stick_count=int(raw.get("terrain", {}).get("stick_count", 0)),
        stick_diameter_mm=float(raw.get("terrain", {}).get("stick_diameter_mm", 30.0)),
        test_blocks=bool(raw.get("terrain", {}).get("test_blocks", True)),
        bar_slide_damping=float(a.get("bar_slide_damping", 300.0)),
        cable_damping=float(a.get("cable_damping", 200.0)),
        cable_strength=float(a.get("cable_strength", 1.0)),
        cable_width_m=float(a.get("cable_width_m", 0.005)),
        follower_max_speed_frac=float(raw["controller"].get("wheel_law", {}).get("max_speed_frac", 2.0)),
        follower_max_yaw_rate=float(raw["controller"].get("wheel_law", {}).get("max_yaw_rate", 3.0)),
        nav_gnss_in_loop=bool(raw.get("nav", {}).get("gnss_in_loop", False)),
        nav_use_gyro=bool(raw.get("nav", {}).get("use_gyro", True)),
        nav_min_course_speed_mps=float(raw.get("nav", {}).get("min_course_speed_mps", 0.15)),
        nav_course_tau_s=float(raw.get("nav", {}).get("course_tau_s", 2.0)),
        nav_pos_gain=float(raw.get("nav", {}).get("pos_gain", 0.5)),
        view_pause_on_compression=bool(v.get("pause_on_compression", False)),
        view_plates=bool(v.get("plates", False)),
        view_meshes=bool(v.get("meshes", False)),
        view_mesh_dir=str(v.get("mesh_dir", "")),
        view_plate_height_m=float(v.get("plate_height_m", 0.12)),
        view_plate_rate_dps=float(v.get("plate_rate_dps", 5.0)),
        view_plate_height_max_m=float(v.get("plate_height_max_m", 3.0)),
        view_plate_height_rate_mps=float(v.get("plate_height_rate_mps", 0.10)),
        view_speed=float(v.get("speed", 1.0)),
        view_test_windows=bool(v.get("test_windows", True)),
        view_plate_friction=float(v.get("plate_friction", 0.02)),
        view_tether_k=float(v.get("tether_k", 5000.0)),
        view_tether_c=float(v.get("tether_c", 600.0)),
        view_tether_yaw_k=float(v.get("tether_yaw_k", 2500.0)),
        view_tether_yaw_c=float(v.get("tether_yaw_c", 250.0)),
        view_steps_per_frame=int(v.get("steps_per_frame", 0)),
        view_max_steps_per_frame=int(v.get("max_steps_per_frame", 20)),
        view_ui_hz=float(v.get("ui_hz", 15.0)),
        view_show_force_window=bool(v.get("show_force_window", True)),
        view_show_config_window=bool(v.get("show_config_window", True)),
        view_show_param_window=bool(v.get("show_param_window", True)),
        bar_min_engagement_m=float(bars.get("min_engagement_m", 0.10)),
        bar_tube_outward_m=(float(bars["tube_outward_m"]) if bars.get("tube_outward_m") is not None else None),
        follow_ideal_path=bool(raw["controller"].get("follow_ideal_path", True)),
        ref_smooth_m=float(raw["controller"].get("ref_smooth_m", 1.0)),
        ref_progress_gain=float(raw["controller"].get("ref_progress_gain", 1.5)),
        lookahead_gain_s=float(raw["controller"].get("lookahead_gain_s", 2.0)),
        curv_filter_m=float(raw["controller"].get("curv_filter_m", 0.5)),
        curv_rate_limit_per_m=float(raw["controller"].get("curv_rate_limit_per_m", 0.6)),
        follower_min_speed_frac=float(raw["controller"].get("wheel_law", {}).get("min_speed_frac", 0.3)),
        planner_enabled=bool(c.get("planner_enabled", True)),
        planner_margin=float(c.get("planner_margin", 0.85)),
        planner_hitch_model=str(c.get("planner_hitch_model", "legacy")),
        planner_spacing_m=float(c.get("planner_spacing_m", 0.05)),
        planner_radius_cap_m=float(c.get("planner_radius_cap_m", 8.0)),
        planner_runout_m=float(c.get("planner_runout_m", 3.0)),
        bar_pitch_limit=bool(c.get("pitch_limit", {}).get("enabled", True)),
        wheel_use_tube_geometry=bool(c.get("tube_geometry", {}).get("enabled", True)),
        cable_use_measured_tubes=bool(c.get("cable_measured", {}).get("enabled", True)),
        bar_ground_margin_m=float(c.get("pitch_limit", {}).get("ground_margin_m", 0.06)),
        ref_dev_gain=float(c.get("ref_dev_gain", 1.0)),
        ref_dev_filter_m=float(c.get("ref_dev_filter_m", 2.0)),
        ref_dev_max=float(c.get("ref_dev_max", 0.35)),
        guard_enabled=bool(c.get("guard_enabled", True)),
        guard_stall_ratio=float(c.get("guard_stall_ratio", 0.3)),
        guard_release_ratio=float(c.get("guard_release_ratio", 0.6)),
        guard_stall_time_s=float(c.get("guard_stall_time_s", 0.5)),
        retension_guard=bool(c.get("retension_guard", False)),
        retension_baseline_s=float(c.get("retension_baseline_s", 0.5)),
        retension_thresh_n=float(c.get("retension_thresh_n", 30.0)),
        retension_gain_per_n=float(c.get("retension_gain_per_n", 0.005)),
        retension_min_scale=float(c.get("retension_min_scale", 0.5)),
        retension_release_s=float(c.get("retension_release_s", 1.0)),
        guard_min_cmd_mps=float(c.get("guard_min_cmd_mps", 0.15)),
        guard_ramp_s=float(c.get("guard_ramp_s", 0.5)),
        lookahead_dist_m=float(c["lookahead_dist_m"]),
        goal_tol_m=float(c["goal_tol_m"]),
        max_curvature=float(c["max_curvature"]),
        drive_curvature_limit=float(c.get("drive_curvature_limit", 0.0)),
        yaw_gain=float(c["yaw_gain"]),
        actuator_lead_offset_m=float(c["actuator_lead_offset_m"]),
        use_ir_camera_feedback=bool(c.get("ball_hold_ir", {}).get("enabled", False)),
        waypoints=waypoints,
        udp_host=str(sim["udp_host"]),
        udp_port=int(sim["udp_port"]),
        stream_hz=float(sim["stream_hz"]),
        save_csv_log=bool(sim["save_csv_log"]),
        post_stop_log_sec=float(sim["post_stop_log_sec"]),
        camera_distance_m=float(v["camera_distance_m"]),
        camera_azimuth_deg=float(v["camera_azimuth_deg"]),
        camera_elevation_deg=float(v["camera_elevation_deg"]),
        ir_noise_std_deg=float(ir.get("noise_std_deg", 0.0)),
        ir_latency_s=float(ir.get("latency_s", 0.0)),
        ir_quantization_deg=float(ir.get("quantization_deg", 0.0)),
        ir_seed=int(ir.get("seed", 0)),
        bar_yaw_control=bool(bars.get("yaw_control", False)),
        rear_bar_yaw_range_deg=tuple(float(x) for x in bars.get("rear_yaw_range_deg", (-25.0, 25.0))),
        front_bar_yaw_range_deg=tuple(float(x) for x in bars.get("front_yaw_range_deg", (-25.0, 25.0))),
        bar_pivot_inset_m=float(bars.get("pivot_inset_m", 0.05)),
        coupling_pin_spacing_m=float(bars.get("pin_spacing_m", 0.0)),
        coupling_yaw_pin_range_deg=float(bars.get("coupling_yaw_range_deg", 85.0)),
        coupling_swivel_range_deg=float(bars.get("coupling_swivel_range_deg", 45.0)),
        bar_yaw_kp=float(bars.get("yaw_kp", 400.0)),
        bar_yaw_kv=float(bars.get("yaw_kv", 20.0)),
        bar_yaw_max_torque_nm=float(bars.get("yaw_max_torque_nm", 200.0)),
        bar_yaw_damping=float(bars.get("yaw_damping", 2.0)),
        bar_yaw_hinge_margin_deg=float(bars.get("yaw_hinge_margin_deg", 5.0)),
        brace_pitch_kp=float(bars.get("brace_pitch_kp", 8000.0)),
        brace_pitch_kv=float(bars.get("brace_pitch_kv", 400.0)),
        brace_pitch_max_torque_nm=float(bars.get("brace_pitch_max_torque_nm", 1500.0)),
        brace_pitch_range_deg=float(bars.get("brace_pitch_range_deg", 20.0)),
        brace_d_m=float(bars.get("brace_d_m", 0.35)),
        brace_h_m=float(bars.get("brace_h_m", 0.25)),
        slide_stroke_rate_mm_s=float(bars.get("slide_stroke_rate_mm_s", 20.0)),
        slide_delay_s=float(bars.get("slide_delay_s", 0.05)),
        slide_backlash_mm=float(bars.get("slide_backlash_mm", 0.5)),
        slide_noise_mm=float(bars.get("slide_noise_mm", 0.2)),
        brace_stroke_rate_mm_s=float(bars.get("brace_stroke_rate_mm_s", 8.0)),
        brace_delay_s=float(bars.get("brace_delay_s", 0.05)),
        brace_backlash_mm=float(bars.get("brace_backlash_mm", 0.5)),
        brace_noise_mm=float(bars.get("brace_noise_mm", 0.2)),
        bar_roll_range_deg=float(bars.get("roll_range_deg", 30.0)),
        bar_roll_damping=float(bars.get("roll_damping", 2.0)),
        joint_yaw_sign=float(raw["controller"].get("joint_yaw_sign", 1.0)),
        gnss_enabled=bool(raw.get("gnss", {}).get("enabled", True)),
        gnss_rate_hz=float(raw.get("gnss", {}).get("rate_hz", 10.0)),
        gnss_latency_s=float(raw.get("gnss", {}).get("latency_s", 0.1)),
        gnss_pos_noise_m=float(raw.get("gnss", {}).get("pos_noise_m", 0.014)),
        gnss_bias_m=float(raw.get("gnss", {}).get("bias_m", 0.01)),
        gnss_bias_tau_s=float(raw.get("gnss", {}).get("bias_tau_s", 10.0)),
        gnss_vel_noise_mps=float(raw.get("gnss", {}).get("vel_noise_mps", 0.05)),
        gnss_outages_s=tuple((float(a), float(b)) for a, b in raw.get("gnss", {}).get("outages_s", [])),
        gnss_seed=int(raw.get("gnss", {}).get("seed", 2)),
        loadcell_enabled=bool(raw.get("loadcell", {}).get("enabled", True)),
        loadcell_noise_n=float(raw.get("loadcell", {}).get("noise_n", 1.0)),
        loadcell_resolution_n=float(raw.get("loadcell", {}).get("resolution_n", 0.5)),
        loadcell_range_n=float(raw.get("loadcell", {}).get("range_n", 1000.0)),
        loadcell_bw_hz=float(raw.get("loadcell", {}).get("bw_hz", 50.0)),
        loadcell_seed=int(raw.get("loadcell", {}).get("seed", 3)),
        bar_loadcell_enabled=bool(raw.get("loadcell", {}).get("bar_enabled", False)),
        bar_force_sign=float(raw.get("loadcell", {}).get("bar_force_sign", 1.0)),
        imu_enabled=bool(imu.get("enabled", True)),
        imu_rate_hz=float(imu.get("rate_hz", 400.0)),
        imu_acc_noise_ug_rthz=tuple(float(v) for v in imu.get("acc_noise_ug_rthz", (160.0, 160.0, 190.0))),
        imu_acc_bw_hz=float(imu.get("acc_bw_hz", 145.0)),
        imu_acc_offset_mg=float(imu.get("acc_offset_mg", 20.0)),
        imu_acc_range_g=float(imu.get("acc_range_g", 6.0)),
        imu_gyro_noise_dps_rthz=float(imu.get("gyro_noise_dps_rthz", 0.014)),
        imu_gyro_bw_hz=float(imu.get("gyro_bw_hz", 116.0)),
        imu_gyro_offset_dps=float(imu.get("gyro_offset_dps", 1.0)),
        imu_gyro_g_sens_dps_per_g=float(imu.get("gyro_g_sens_dps_per_g", 0.1)),
        imu_gyro_range_dps=float(imu.get("gyro_range_dps", 500.0)),
        imu_vibration_g_rms=float(imu.get("vibration_g_rms", 0.0)),
        imu_seed=int(imu.get("seed", 1)),
        wheel_use_ir_yaw=bool(raw["controller"].get("wheel_law", {}).get("use_ir_yaw", False)),
        hitch_joint=str(raw["drawbar"].get("hitch_joint", "ball")),
        control_levels=bool(raw["controller"].get("control_levels", False)),
        levels_pose_correction=bool(raw["controller"].get("pose_corr", {}).get("enabled", False)),
        levels_trail=str(raw["controller"].get("levels_trail", "measured")),
        levels_kx=float(raw["controller"].get("levels_kx", 1.0)),
        levels_ky=float(raw["controller"].get("levels_ky", 1.0)),
        levels_kth=float(raw["controller"].get("levels_kth", 1.0)),
        follower_wheel_law=str(raw["controller"].get("wheel_law", {}).get("law", "hitch")),
        follower_lookahead_m=float(raw["controller"].get("wheel_law", {}).get("lookahead_m", 0.6)),
        follower_long_gain=float(raw["controller"].get("wheel_law", {}).get("long_gain", 1.0)),
        battery_mass_kg=float(raw.get("mass_layout", {}).get("battery_mass_kg", 0.0)),
        battery_z_m=raw.get("mass_layout", {}).get("battery_z_m"),
        water_rigid_z_m=float(raw.get("mass_layout", {}).get("water_rigid_z_m", 0.06)),
        slosh_pivot_z_m=raw.get("mass_layout", {}).get("slosh_pivot_z_m"),
        test_name=test_name,
        test_duration_s=test_duration,
    )


def cg_above_axle_m(cfg: AGVConfig, lead: bool = False) -> float:
    """Height of one cart's centre of gravity above its axle (negative = CG below the axle, pendulum-stable).

    Cart = chassis (dry mass less battery) at the chassis centre + battery block + rigid and slosh water + wheels."""
    dry = cfg.lead_dry_mass_kg if lead else cfg.trailer_dry_mass_kg
    water = cfg.water_liters_per_trailer
    m_slosh = water * cfg.slosh_mass_fraction
    pivot = cfg.slosh_pivot_z_m if cfg.slosh_pivot_z_m is not None else cfg.chassis_half_height_m + cfg.slosh_pendulum_len_m
    batt_z = cfg.battery_z_m if cfg.battery_z_m is not None else cfg.wheel_z_offset_m
    parts = [
        (dry - cfg.battery_mass_kg, 0.0),
        (cfg.battery_mass_kg, batt_z),
        (water - m_slosh, cfg.water_rigid_z_m),
        (m_slosh, pivot - cfg.slosh_pendulum_len_m),
        (2.0 * cfg.wheel_mass_kg, cfg.wheel_z_offset_m),
    ]
    total = sum(m for m, _ in parts)
    return sum(m * z for m, z in parts) / total - cfg.wheel_z_offset_m
