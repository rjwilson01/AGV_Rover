"""Print the goals of a Makefile that carry a '## description' comment (the fallback when the make-menu script is not installed).
python make_help.py [Makefile]"""
import re
import sys

for line in open(sys.argv[1] if len(sys.argv) > 1 else "Makefile", encoding="utf-8"):
    m = re.match(r"^([A-Za-z0-9_.\-/ ]+?):.*?##\s*(.*)$", line)
    if m:
        print(f"  {m.group(1).strip():<20}{m.group(2)}")
