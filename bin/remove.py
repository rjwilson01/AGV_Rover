"""Delete files that exist, quietly skip the rest: python bin/remove.py <file> ..."""
import sys
from pathlib import Path

for name in sys.argv[1:]:
    Path(name).unlink(missing_ok=True)
