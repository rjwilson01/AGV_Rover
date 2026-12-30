"""Command-line definition (kept free of heavy imports so the README generator can read it)."""
import argparse


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Snake AGV simulation")
    parser.add_argument("preset", nargs="?", default=None, help="preset = algorithm and its chassis: A1 (fixed drawbars), A2 (variable drawbars with cables), A3 (brace bar, no cables) or A4 (A2 on the hanging chassis)")
    parser.add_argument(
        "--tests", default=None, metavar="SPEC",
        help="test sequence, e.g. 200-a,b,c,100-d,e,100+f,g  (seconds, then - = reset to defaults / + = keep "
             "previous files, then files in configs/test/; each group runs once its files are loaded)",
    )
    parser.add_argument(
        "--set", action="append", default=[], metavar="SECTION.KEY=VALUE",
        help="override one config value (TOML syntax); beats every test file. Repeatable.",
    )
    parser.add_argument("--plotjuggler", action="store_true", help="launch PlotJuggler (off by default)")
    parser.add_argument("--freecad", action="store_true", help="animate the FreeCAD train from the simulation (starts FreeCAD; needs make parts first)")
    parser.add_argument("--selfcheck", action="store_true", help="measure the sign conventions with short open-loop moves, then exit")
    parser.add_argument("--no-bug", action="store_true", help="with --selfcheck: a failure does not raise a bug issue")
    parser.add_argument("--view", action="store_true",
                        help="MANUAL review: show the model (preset + the first --tests group) with physics running and every actuator "
                             "on keyboard hot keys (listed on screen); no controller, CSV or PlotJuggler")
    parser.add_argument("--base", choices=("free", "fixed", "planar"), default="fixed",
                        help="with --view (default fixed): 'fixed' welds the lead trailer to the world (only hitches/bars/wheels "
                             "move), 'planar' lets it slide in x and y only, 'free' is normal")
    parser.add_argument("--no-friction", action="store_true",
                        help="with --view: frictionless floor (floor friction 0 and condim=1 on all geoms)")
    parser.add_argument("--dump-xml", default=None, metavar="FILE", help="with --view: also write the generated MJCF to FILE")
    parser.add_argument("--drive", default=None, metavar="SPEC",
                        help="open-loop lead profile for impulse/step-response tests: start:end:speed:curvature,... "
                             "(replaces path following; followers run their normal algorithm)")
    parser.add_argument("--ir-camera", action="store_true",
                        help="close the cable pitch/roll trim on the simulated IR camera readings "
                             "(same as --set controller.ball_hold_ir.enabled=true); the sensor model itself is set in [ir_camera]")
    parser.add_argument("--speed", type=float, default=None, metavar="X",
                        help="speed up: runs (--tests, normal) go X times real time (0 = as fast as possible, the 3D view redrawn at [viewer] ui_hz); "
                             "with --view it is the physics steps per frame (0 = automatic). Same as --set viewer.speed=X / viewer.steps_per_frame=X")
    parser.add_argument("--no-viewer", action="store_true", help="run headless, faster than real time")
    return parser
