"""Make a fixed-pixel Tk layout fit its window. The layouts here are designed in 96-dpi pixels; z scales them, and fonts are set in
PIXELS (negative Tk sizes) so that Windows screen scaling cannot make the text outgrow the drawing."""
from __future__ import annotations


def font_px(spec, z: float, split=None):
    """('TkDefaultFont', 9, 'bold') or 'Courier 8' (points) -> the same font in pixels at zoom z. Already-pixel (negative) sizes are kept."""
    # cget may return a Tcl_Obj or a string like "{Segoe UI} 9 bold": split those as Tcl lists (pass a widget's tk.splitlist)
    parts = list(spec) if isinstance(spec, (tuple, list)) else list((split or str.split)(str(spec)))
    for i in range(1, len(parts)):
        try:
            size = int(str(parts[i]))
        except ValueError:
            continue
        if size > 0:
            parts[i] = -max(6, int(round(size * 4.0 / 3.0 * z)))
        return tuple(parts)
    return tuple(parts)


class ScaledCanvas:
    """Draws 96-dpi design coordinates onto a real canvas, scaled by f and shifted by (ox, oy)."""

    def __init__(self, cv, f: float, ox: float = 0.0, oy: float = 0.0):
        self.cv, self.f, self.ox, self.oy = cv, f, ox, oy

    def delete(self, what):
        self.cv.delete(what)

    def _xy(self, coords):
        return [v * self.f + (self.ox if i % 2 == 0 else self.oy) for i, v in enumerate(coords)]

    def _kw(self, kw):
        if "width" in kw:
            kw["width"] = kw["width"] * self.f
        if "font" in kw:
            kw["font"] = font_px(kw["font"], self.f)
        return kw

    def create_line(self, *c, **kw):
        return self.cv.create_line(*self._xy(c), **self._kw(kw))

    def create_rectangle(self, *c, **kw):
        return self.cv.create_rectangle(*self._xy(c), **self._kw(kw))

    def create_oval(self, *c, **kw):
        return self.cv.create_oval(*self._xy(c), **self._kw(kw))

    def create_polygon(self, *c, **kw):
        return self.cv.create_polygon(*self._xy(c), **self._kw(kw))

    def create_text(self, x, y, **kw):
        return self.cv.create_text(*self._xy((x, y)), **self._kw(kw))

    def design(self, x: float, y: float) -> tuple[float, float]:
        """Real pixel -> design coordinates."""
        return (x - self.ox) / self.f, (y - self.oy) / self.f


def zoom_column(cv, z: float) -> None:
    """Scale a built column (canvas with widgets on it) by z: item positions, fonts, line widths and slider sizes. Call once per build.
    Canvases nested inside widgets (the joystick pads) must already be built at their zoomed size; only their fonts change."""
    cv.scale("all", 0, 0, z, z)
    for item in cv.find_all():
        kind = cv.type(item)
        if kind == "text":
            cv.itemconfig(item, font=font_px(cv.itemcget(item, "font"), z, cv.tk.splitlist))
        elif kind == "line":
            cv.itemconfig(item, width=float(cv.itemcget(item, "width")) * z)

    def walk(w):
        for child in w.winfo_children():
            keys = child.keys()
            if "font" in keys:
                child.config(font=font_px(child.cget("font"), z, child.tk.splitlist))
            if child.winfo_class() == "Scale":
                child.config(length=int(round(130 * z)), width=max(4, int(round(9 * z))), sliderlength=max(7, int(round(12 * z))),
                             highlightthickness=0, borderwidth=1)
            walk(child)
    walk(cv)
