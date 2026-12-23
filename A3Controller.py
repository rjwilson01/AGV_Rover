from A2Controller import A2Controller


class A3Controller(A2Controller):
    """Algorithm A3: A2's layered control (telescoping bars, yaw tubes, no cable commands) paired with chassis A3, the brace-bar hitch:
    controlled length, yaw and pitch, a roll-free follower bar, a rigid tip and no cables (docs/hitch_brace_concept.md).

    First pass: the yaw and length laws are A2's. The pitch brace is a position servo held at level (act_pitch_rear_<j> ctrl = 0) and the
    roll freedom is passive, so the train relies on the brace for pitch and on the wheels for roll. A roll-to-pitch feedforward
    (concept doc, table of brace pitch change against hitch yaw and roll) is the next step. Constants: configs/A3.toml; chassis: configs/chassis/A3.toml."""
