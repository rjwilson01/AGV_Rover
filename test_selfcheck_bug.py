"""One bug per set of failures, .01 on a second one in the same second.  Writes only to a temporary folder."""
import tempfile
from datetime import datetime
from pathlib import Path

import selfcheck_bug as B

with tempfile.TemporaryDirectory() as tmp:
    d, t = Path(tmp), datetime(2027, 1, 2, 3, 4, 5)
    a = ["FAIL | one | 1.0", "FAIL | two | 2.0"]
    first = B.report("A5", a, d, commit=False, now=t)
    assert first.name == "20270102_030405.md" and len(list(d.glob("2027*.md"))) == 1
    assert "20270102_030405.02: two | 2.0" in first.read_text(encoding="utf-8")
    assert B.report("A5", ["FAIL | two | 9.9", "FAIL | one | 9.9"], d, commit=False, now=t) is None
    assert B.report("A5", a[:1], d, commit=False, now=t).name == "20270102_030405.01.md"
    first.write_text(first.read_text(encoding="utf-8").replace("status: open", "status: closed"), encoding="utf-8")
    assert B.report("A5", a, d, commit=False, now=t).name == "20270102_030405.02.md"
print("ok")
