import runpy
import os

base_dir = os.path.dirname(os.path.abspath(__file__))

# 1. Build the assembly in the active FreeCAD session
runpy.run_path(os.path.join(base_dir, "freecad_build_train.fcmacro"))

# 2. Start the non-blocking UDP listener on the freshly built assembly
runpy.run_path(os.path.join(base_dir, "freecad_receive.fcmacro"))
