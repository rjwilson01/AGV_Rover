from A2Controller import A2Controller


class A5Controller(A2Controller):
    """Algorithm A5: fixed-length drawbar, a pitch brace at both ends (position servos act_pitch_rear_<j>, act_pitch_front_<j+1>), yaw hinges at
    both ends passive and measured (DB1RY, DB2FY), a roll-free centre joint, rigid tip, no cables. Chassis A5 = the common A2 chassis.

    First pass: the A2 layered laws still run, but the bar length is fixed (no slide joints) and the yaw tubes are unpowered (yaw_kp = 0), so the
    followers' wheels steer them along the lead's path through the passive hitch, as on A1. The braces are held level (ctrl 0); a pitch law is next.
    Constants: configs/A5.toml; chassis: configs/chassis/A5.toml."""
