from functools import lru_cache
import re
import runpy
import sys
from pathlib import Path

PROJECT_ROOT = Path.cwd().resolve()
OUT_DIR = PROJECT_ROOT / "trace_calls"

stack: list[dict] = []
root_nodes: list[dict] = []


def make_out_path(argv: list[str]) -> Path:
  script_stem = Path(argv[0]).stem
  raw_parts = [script_stem, *argv[1:]]
  slug = re.sub(r"[^A-Za-z0-9_.-]+", "_", "_".join(raw_parts)).strip("_")
  OUT_DIR.mkdir(parents=True, exist_ok=True)
  return OUT_DIR / f"call_tree_{slug}.txt"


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


def subtree_signature(node: dict) -> tuple:
  return (
      node["label"],
      tuple(subtree_signature(child) for child in node["children"]),
  )


def append_collapsed(siblings: list[dict], node: dict) -> None:
  node["sig"] = subtree_signature(node)
  if siblings and siblings[-1]["sig"] == node["sig"]:
    siblings[-1]["count"] += node["count"]
  else:
    siblings.append(node)


def render_nodes(nodes: list[dict], depth: int = 0, out: list[str] | None = None) -> list[str]:
  if out is None:
    out = []
  indent = "  " * depth
  for node in nodes:
    suffix = f"  [x{node['count']}]" if node["count"] > 1 else ""
    out.append(f"{indent}{node['label']}{suffix}")
    render_nodes(node["children"], depth + 1, out)
  return out


def profiler(frame, event, arg):
  if event not in ("call", "return"):
    return

  code = frame.f_code
  rel_path = get_rel_path(code.co_filename)
  if rel_path is None:
    return

  if event == "call":
    func = code.co_name
    cls_name = ""
    if "self" in frame.f_locals:
      cls_name = f"{type(frame.f_locals['self']).__name__}."
    elif "cls" in frame.f_locals and isinstance(frame.f_locals["cls"], type):
      cls_name = f"{frame.f_locals['cls'].__name__}."

    label = f"{rel_path}:{code.co_firstlineno} -> {cls_name}{func}()"
    stack.append({"label": label, "children": [], "count": 1})

  elif event == "return" and stack:
    finished = stack.pop()
    target_list = stack[-1]["children"] if stack else root_nodes
    append_collapsed(target_list, finished)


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
    # Flush any unclosed frames if exited via sys.exit() or exception
    while stack:
      finished = stack.pop()
      target_list = stack[-1]["children"] if stack else root_nodes
      append_collapsed(target_list, finished)

    lines = render_nodes(root_nodes)
    out_file.write_text("\n".join(lines), encoding="utf-8")
    print(f"Wrote {len(lines)} lines to {out_file.relative_to(PROJECT_ROOT)}")
