"""The small pop-up box for typing a handle's value (right-click in the Hitch and Pose windows). Enter sets it, Escape closes it."""
from __future__ import annotations


class NumBox:
    def __init__(self, cv, tk):
        self.cv, self.tk = cv, tk
        self.box = self.entry = None

    def bind_right_click(self, win, handler) -> None:
        aqua = win.tk.call("tk", "windowingsystem") == "aqua"
        for button in ("<ButtonPress-3>", "<ButtonPress-2>") if aqua else ("<ButtonPress-3>",):
            self.cv.bind(button, handler)

    def open(self, x: int, y: int, title: str, now: float, apply) -> None:
        """apply(value) is called with the typed number. x, y = where on the canvas."""
        self.close()
        box = self.tk.Frame(self.cv, bd=1, relief="solid", bg="#ffffe1")
        self.tk.Label(box, text=title, bg="#ffffe1").pack(padx=4)
        ent = self.tk.Entry(box, width=10, justify="center")
        ent.insert(0, f"{now:+.2f}")
        ent.select_range(0, "end")
        ent.pack(pady=(0, 4))

        def done(_e=None):
            try:
                new = float(ent.get())
            except ValueError:
                ent.config(bg="#f4cccc")                                    # not a number: stays open
                return
            self.close()
            apply(new)
        ent.bind("<Return>", done)
        ent.bind("<KP_Enter>", done)
        ent.bind("<Escape>", lambda _e: self.close())
        box.place(x=max(0, min(x, self.cv.winfo_width() - 260)), y=max(0, min(y + 14, self.cv.winfo_height() - 60)))
        ent.focus_force()
        self.box, self.entry = box, ent

    def close(self) -> None:
        if self.box is not None:
            self.box.destroy()
            self.box = self.entry = None
