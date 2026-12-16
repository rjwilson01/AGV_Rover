import re
import runpy
import sys
from pathlib import Path
from functools import lru_cache

@lru_cache(maxsize=None)
def get_rel_path(filename: str) -> Path | None:
  if not filename or filename.startswith("<"):
    return None
  try:
    p = Path(filename).resolve()
  except OSError:
    return None
  if PROJECT_ROOT in p.parents and "site-packages" not in p.parts:
    return p.relative_to(PROJECT_ROOT)
  return None



PROJECT_ROOT = Path.cwd().resolve()
OUT_DIR = PROJECT_ROOT / "trace_calls"

stack = []
lines = []


def make_out_path(argv: list[str]) -> Path:
  script_stem = Path(argv[0]).stem
  raw_parts = [script_stem, *argv[1:]]
  slug = re.sub(r"[^A-Za-z0-9_.-]+", "_", "_".join(raw_parts)).strip("_")
  OUT_DIR.mkdir(parents=True, exist_ok=True)
  return OUT_DIR / f"call_tree_{slug}.txt"


def is_project_code(filename: str) -> bool:
  if not filename or filename.startswith("<"):
    return False
  try:
    p = Path(filename).resolve()
  except OSError:
    return False
  return PROJECT_ROOT in p.parents and "site-packages" not in p.parts


def profiler(frame, event, arg):
  if event not in ("call", "return"):
    return

  code = frame.f_code
  rel_path = get_rel_path(code.co_filename)
  if rel_path is None:
    return

  func = code.co_name

  cls_name = ""
  if "self" in frame.f_locals:
    cls_name = f"{type(frame.f_locals['self']).__name__}."
  elif "cls" in frame.f_locals and isinstance(frame.f_locals["cls"], type):
    cls_name = f"{frame.f_locals['cls'].__name__}."

  label = f"{rel_path}:{code.co_firstlineno} -> {cls_name}{func}()"

  if event == "call":
    indent = "  " * len(stack)
    lines.append(f"{indent}{label}")
    stack.append(label)
  elif event == "return" and stack:
    stack.pop()


if __name__ == "__main__":
  if len(sys.argv) < 2:
    print("Usage: uv run python trace_calls.py your_script.py [args...]")
    sys.exit(1)

  target_script = sys.argv[1]
  out_file = make_out_path(sys.argv[1:])
  sys.argv = sys.argv[1:]

  sys.setprofile(profiler)
  try:
    runpy.run_path(target_script, run_name="__main__")
  finally:
    sys.setprofile(None)
    out_file.write_text("\n".join(lines), encoding="utf-8")
    print(f"Wrote {len(lines)} calls to {out_file.relative_to(PROJECT_ROOT)}")
