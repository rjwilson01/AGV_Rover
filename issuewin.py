"""The Issues window: the list of issue files and an editor for one of them (fields and text)."""
from __future__ import annotations

from tkinter import messagebox, ttk

import issuestore

COLUMNS = (("id", 155), ("type", 55), ("title", 400), ("status", 90), ("priority", 70), ("owner", 100))


class IssueWindow:
    def __init__(self, root, tk, on_new=None, directory=None) -> None:
        self.tk, self.dir = tk, directory or issuestore.ISSUES_DIR
        self.paths: dict = {}
        self.path = None                      # the file in the editor
        self.loaded = None                    # (fields, body) as loaded, to spot unsaved edits
        self.mtime = None
        w = self.win = tk.Toplevel(root)
        w.title("Issues")
        w.protocol("WM_DELETE_WINDOW", self.close)

        top = tk.Frame(w)
        top.pack(fill="x", padx=6, pady=4)
        self.hide_closed = tk.BooleanVar(master=w, value=True)
        tk.Checkbutton(top, text="Hide closed", variable=self.hide_closed, command=self.refresh).pack(side="left")
        tk.Button(top, text="Refresh", command=self.refresh).pack(side="left", padx=4)
        if on_new is not None:
            tk.Button(top, text="New report...", command=on_new).pack(side="left")

        lst = tk.Frame(w)
        lst.pack(fill="x", padx=6)
        self.tree = ttk.Treeview(lst, columns=[c for c, _ in COLUMNS], show="headings", height=10, selectmode="browse")
        for name, width in COLUMNS:
            self.tree.heading(name, text=name.title() if name != "id" else "ID")
            self.tree.column(name, width=width, stretch=name == "title")
        scroll = tk.Scrollbar(lst, command=self.tree.yview)
        self.tree.configure(yscrollcommand=scroll.set)
        scroll.pack(side="right", fill="y")
        self.tree.pack(side="left", fill="x", expand=True)
        self.tree.bind("<<TreeviewSelect>>", self._selected)

        form = tk.Frame(w)
        form.pack(fill="x", padx=6, pady=4)
        self.vars = {k: tk.StringVar(master=w) for k in issuestore.FIELDS}
        tk.Label(form, text="Title").grid(row=0, column=0, sticky="e")
        tk.Entry(form, textvariable=self.vars["title"]).grid(row=0, column=1, columnspan=3, sticky="we")
        tk.Label(form, text="Type").grid(row=0, column=4, sticky="e")
        ttk.Combobox(form, textvariable=self.vars["type"], values=issuestore.TYPES, state="readonly",
                     width=9).grid(row=0, column=5, sticky="w")
        tk.Label(form, text="Status").grid(row=1, column=0, sticky="e")
        ttk.Combobox(form, textvariable=self.vars["status"], values=issuestore.STATUSES, state="readonly",
                     width=12).grid(row=1, column=1, sticky="w")
        tk.Label(form, text="Priority").grid(row=1, column=2, sticky="e")
        ttk.Combobox(form, textvariable=self.vars["priority"], values=issuestore.PRIORITIES, state="readonly",
                     width=9).grid(row=1, column=3, sticky="w")
        tk.Label(form, text="Owner").grid(row=1, column=4, sticky="e")
        tk.Entry(form, textvariable=self.vars["owner"], width=18).grid(row=1, column=5, sticky="w")
        tk.Label(form, text="Commit").grid(row=2, column=0, sticky="e")
        tk.Entry(form, textvariable=self.vars["commit"]).grid(row=2, column=1, columnspan=4, sticky="we")
        tk.Button(form, text="Pick commit...", command=self.pick_commit).grid(row=2, column=5, sticky="w")
        form.columnconfigure(3, weight=1)

        bottom = tk.Frame(w)
        bottom.pack(side="bottom", fill="x", padx=6, pady=6)
        tk.Button(bottom, text="Save", command=self.save).pack(side="left")
        tk.Button(bottom, text="Close", command=self.close).pack(side="right")
        self.msg = tk.Label(bottom, text="", anchor="w")
        self.msg.pack(side="left", fill="x", expand=True, padx=8)

        mid = tk.Frame(w)
        mid.pack(fill="both", expand=True, padx=6)
        self.body = tk.Text(mid, width=100, height=18, wrap="word", undo=True, font=("Courier", 10))
        bar = tk.Scrollbar(mid, command=self.body.yview)
        self.body.configure(yscrollcommand=bar.set)
        bar.pack(side="right", fill="y")
        self.body.pack(side="left", fill="both", expand=True)
        self.refresh()

    # --- list
    def refresh(self) -> None:
        self.tree.delete(*self.tree.get_children())
        self.paths = {}
        for path, meta in issuestore.list_issues(self.dir):
            if self.hide_closed.get() and meta["status"] == "closed":
                continue
            self.paths[path.name] = path
            self.tree.insert("", "end", iid=path.name, values=[meta[c] for c, _ in COLUMNS])
        issuestore.write_readme(self.dir)
        if self.path is not None and self.path.name in self.paths:
            self.tree.selection_set(self.path.name)

    def _selected(self, _event=None) -> None:
        chosen = self.tree.selection()
        if not chosen or (self.path is not None and chosen[0] == self.path.name):
            return
        if not self._leave():                  # cancelled: stay on the edited issue
            if self.path.name in self.paths:
                self.tree.selection_set(self.path.name)
            return
        self.load(self.paths[chosen[0]])

    # --- editor
    def _form(self):
        meta = dict(self.loaded[0])
        meta.update({k: v.get().strip() for k, v in self.vars.items() if k != "id"})
        return meta, self.body.get("1.0", "end").strip("\n")

    def load(self, path) -> None:
        meta, body = issuestore.read(path)
        self.path, self.mtime = path, path.stat().st_mtime_ns
        self.loaded = (meta, body.strip("\n"))
        for k, var in self.vars.items():
            var.set(meta[k])
        self.body.delete("1.0", "end")
        self.body.insert("1.0", self.loaded[1])
        self.body.edit_reset()
        self.msg.config(text=path.name, fg="#555555")

    def dirty(self) -> bool:
        return self.path is not None and self._form() != self.loaded

    def _leave(self) -> bool:
        """True when it is safe to drop what is in the editor."""
        if not self.dirty():
            return True
        answer = messagebox.askyesnocancel("Unsaved changes", f"Save changes to {self.path.name}?", parent=self.win)
        if answer is None:
            return False
        return self.save() if answer else True

    def save(self) -> bool:
        if self.path is None:
            return False
        try:
            if self.path.exists() and self.path.stat().st_mtime_ns != self.mtime and not messagebox.askyesno(
                    "File changed", f"{self.path.name} changed on disk since you opened it. Overwrite it?", parent=self.win):
                return False
            meta, body = self._form()
            issuestore.save(self.path, meta, body)
        except (OSError, ValueError) as exc:
            self.msg.config(text=str(exc), fg="#b00000")
            return False
        self.mtime, self.loaded = self.path.stat().st_mtime_ns, (meta, body)
        self.refresh()
        self.msg.config(text=f"saved {self.path.name} and README.md - commit and push", fg="#005a00")
        return True

    def pick_commit(self) -> None:
        if self.path is None:
            return
        tk = self.tk
        lines = issuestore.commits(self.vars["id"].get())
        if not lines:
            self.msg.config(text="git gave no commits: type the hash", fg="#b00000")
            return
        pick = tk.Toplevel(self.win)
        pick.title("Double-click the commit that fixed it")
        box = tk.Listbox(pick, width=90, height=20)
        box.pack(fill="both", expand=True)
        for line in lines:
            box.insert("end", line)

        def use(_event=None):
            if box.curselection():
                self.vars["commit"].set(box.get(box.curselection()[0]).split()[0])
                pick.destroy()
        box.bind("<Double-Button-1>", use)
        box.bind("<Return>", use)

    # --- window
    def show(self) -> None:
        self.refresh()
        self.win.deiconify()
        self.win.lift()

    def close(self) -> None:
        if self._leave():
            self.win.destroy()

    def alive(self) -> bool:
        return bool(self.win.winfo_exists())
