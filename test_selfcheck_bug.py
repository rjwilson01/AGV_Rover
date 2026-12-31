"""One bug per set of failures, .01 on a second one in the same second.  Writes only to a temporary folder."""
import contextlib
import io
import tempfile
from datetime import datetime
from pathlib import Path

import selfcheck_bug as B

with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stdout(io.StringIO()):    # its bugs are made up: do not print them as raised
    d, t = Path(tmp), datetime(2000, 1, 1)
    a = ["FAIL | one | 1.0", "FAIL | two | 2.0"]
    first = B.report("A5", a, d, commit=False, now=t)
    assert first.name == "20000101_000000.md" and len(list(d.glob("2000*.md"))) == 1
    assert "20000101_000000.02: two | 2.0" in first.read_text(encoding="utf-8")
    assert B.report("A5", ["FAIL | two | 9.9", "FAIL | one | 9.9"], d, commit=False, now=t) is None
    assert B.report("A5", a[:1], d, commit=False, now=t).name == "20000101_000000.01.md"
    first.write_text(first.read_text(encoding="utf-8").replace("status: open", "status: closed"), encoding="utf-8")
    assert B.report("A5", a, d, commit=False, now=t).name == "20000101_000000.02.md"
print("ok: bug raising (tested with made-up bugs in a temporary folder)")
