"""Run a FreeCAD macro: python bin/run_fc.py <FreeCADCmd> <macro>.

The Makefile goes through this because a recipe that starts with a quoted program path is not valid in every shell
(PowerShell needs `&` in front of it, cmd and sh reject that)."""
import subprocess
import sys

sys.exit(subprocess.call([sys.argv[1], sys.argv[2]]))
