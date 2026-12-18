import re
from pathlib import Path

SAVE_BLOCK = """
# --- Auto-generated CLI save block ---
if App.ActiveDocument is not None:
    from pathlib import Path as _Path
    _macro_path = _Path(__file__).resolve()
    _idx = _macro_path.parts.index("Subdesigns")
    _repo_root = _Path(*_macro_path.parts[:_idx])
    _out_path = _repo_root / "OneDrive" / _Path(*_macro_path.parts[_idx:]).with_suffix(".FCStd")
    _out_path.parent.mkdir(parents=True, exist_ok=True)
    App.ActiveDocument.recompute()
    App.ActiveDocument.saveAs(str(_out_path))
    print(f"Saved: {_out_path}")
"""

# Only match direct statements (not if/elif/def/comments or already-guarded lines)
view_obj_pattern = re.compile(
    r"^([ \t]*)(?!if\b|elif\b|def\b|#|if\s+App\.GuiUp)([a-zA-Z0-9_.\[\]]+\.ViewObject\..*)$"
)

# Only patch part macros inside Subdesigns/<part>/<part>.fcmacro (skip root helper macros)
for macro in Path("Subdesigns").glob("*/*.fcmacro"):
    text = macro.read_text(encoding="utf-8")
    lines = text.splitlines()
    new_lines = []
    changed = False
    gui_block_indent = None

    for line in lines:
        stripped = line.strip()
        indent_len = len(line) - len(line.lstrip(" \t"))

        # Track multi-line `if App.GuiUp:` blocks so we don't re-wrap lines inside them
        if stripped.startswith("if App.GuiUp") and stripped.endswith(":"):
            gui_block_indent = indent_len
            new_lines.append(line)
            continue

        if gui_block_indent is not None and stripped and indent_len <= gui_block_indent:
            gui_block_indent = None

        if gui_block_indent is None:
            m = view_obj_pattern.match(line)
            if m:
                indent, stmt = m.groups()
                new_lines.append(f"{indent}if App.GuiUp: {stmt}")
                changed = True
                continue

        new_lines.append(line)

    updated_text = "\n".join(new_lines)

    if ".saveAs(" not in updated_text:
        updated_text = updated_text.rstrip() + "\n" + SAVE_BLOCK
        changed = True

    if changed:
        macro.write_text(updated_text + "\n", encoding="utf-8")
        print(f"Patched: {macro}")
    else:
        print(f"Skipped (already clean): {macro}")
