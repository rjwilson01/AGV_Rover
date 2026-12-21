from A2Controller import A2Controller


class A4Controller(A2Controller):
    """Algorithm A4: A2's layered control (telescoping bars, yaw tubes, cables) paired with chassis A4, the hanging chassis (large wheels,
    axles on ascenders above the frame). Behaviour is identical to A2 until the A4 tuning diverges; its constants live in configs/A4.toml,
    next to the chassis physics in configs/chassis/A4.toml."""
