"""Write (or empty) a make stamp file: python bin/touch.py <file>."""
import sys
from pathlib import Path

stamp = Path(sys.argv[1])
stamp.parent.mkdir(parents=True, exist_ok=True)
stamp.write_text("")
