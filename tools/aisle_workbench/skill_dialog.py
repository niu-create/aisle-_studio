"""Native selection window for the Studio evidence worker. No dataset is extracted."""
import os
from pathlib import Path
from queue import Queue, Empty
from threading import Event, Thread
import tkinter as tk
from tkinter import filedialog, ttk
from collections import Counter

from export_grasp_skill import scan, select_rows, export_selection


class SkillDialog:
    def __init__(self, root, trial, out, zh):
        self.root, self.trial, self.out = root, trial, out
        self.tr = tr = lambda cn, en: cn if zh else en
        self.receipt = {"cancelled": True}
        self.events = Queue()
        self.stop = Event()
        self.exporting = False
        self.rows, self.rejected = [], []
        self.source = None
        self.group = self.default_name = ""
        self.mode = tk.StringVar(value="current")
        self.title = tk.StringVar()
        self.success = tk.BooleanVar(value=True)
        self.dedup = tk.BooleanVar(value=True)
        self.search = tk.StringVar()
        self.picked = set()
        self.duplicates = set()
        root.title(tr("生成 Skill", "Generate Skill") + "  ·  AISLE Studio")
        root.protocol("WM_DELETE_WINDOW", self.cancel)
        root.bind("<Escape>", lambda _: self.cancel())
        root.configure(bg="#191c21")
        font = ("Microsoft YaHei UI" if os.name == "nt" else "TkDefaultFont", 10)
        style = ttk.Style(root)
        style.theme_use("clam")
        bg, panel, text, accent = "#191c21", "#292e36", "#edf1f7", "#1976d2"
        style.configure(".", font=font, background=bg, foreground=text, fieldbackground=panel,
                        bordercolor="#424a56", lightcolor=panel, darkcolor=panel,
                        insertcolor=text, arrowcolor=text, focuscolor=bg)
        style.configure("TButton", background=panel, padding=(10, 5))
        style.configure("Primary.TButton", background=accent, padding=(15, 6))
        style.configure("TEntry", padding=5)
        style.configure("TCombobox", padding=5)
        style.configure("Treeview", background=panel, rowheight=int(root.winfo_fpixels("20p")))
        style.configure("Treeview.Heading", background="#323945", padding=4)
        style.configure("Hint.TLabel", foreground="#aab9cc")
        style.configure("Count.TLabel", foreground="#69c2ff", font=(font[0], 11, "bold"))
        for widget in ("TButton", "Primary.TButton", "Treeview.Heading"):
            style.map(widget, background=[("disabled", panel), ("active", "#285888")],
                      foreground=[("disabled", "#868e9c")])
        for widget in ("TRadiobutton", "TCheckbutton"):
            style.map(widget, background=[("active", bg)], foreground=[("disabled", "#868e9c")],
                      indicatorbackground=[("selected", "#39a8ff"), ("!selected", "#a7b1c0")])
        style.map("TCombobox", fieldbackground=[("readonly", panel)],
                  selectbackground=[("readonly", panel)], selectforeground=[("readonly", text)])
        root.option_add("*TCombobox*Listbox.font", font)
        root.option_add("*TCombobox*Listbox.background", panel)
        root.option_add("*TCombobox*Listbox.foreground", text)
        body = ttk.Frame(root, padding=(18, 14))
        body.pack(fill="both", expand=True)
        def line():
            frame = ttk.Frame(body)
            frame.pack(fill="x", pady=4)
            return frame

        name = line()
        ttk.Label(name, text=tr("技能名称", "Skill name")).pack(side="left", padx=(0, 12))
        self.name = ttk.Entry(name, textvariable=self.title)
        self.name.pack(side="left", fill="x", expand=True)
        opts = line()
        modes = [
            ("current", tr("仅当前运行", "Current run")),
            ("scene", tr("当前场景成功记录", "Same scene")),
            ("auto", tr("自动匹配同类历史", "Similar history")),
            ("manual", tr("手动选择历史", "Choose history")),
            ("import", tr("导入已有数据集", "Import dataset")),
        ]
        self.buttons = {}
        for key, label in modes:
            button = ttk.Radiobutton(opts, text=label, value=key, variable=self.mode, command=self.reload)
            button.pack(side="left", padx=(0, 10))
            self.buttons[key] = button

        self.files = ttk.Frame(body)
        for text, folder in (("ZIP", False), (tr("文件夹", "Folder"), True)):
            ttk.Button(self.files, text=text, command=lambda f=folder: self.browse(f)).pack(side="left", padx=(0, 6))
        self.path = ttk.Label(self.files, style="Hint.TLabel")
        self.path.pack(side="left", fill="x", expand=True)
        self.options = line()
        ttk.Label(self.options, text=tr("任务分组", "Task group")).pack(side="left", padx=(0, 12))
        self.groups = ttk.Combobox(self.options, state="readonly")
        self.groups.pack(side="left", fill="x", expand=True)
        self.groups.bind("<<ComboboxSelected>>", lambda _: self.set_group())
        checks = line()
        self.success_btn = ttk.Checkbutton(checks, variable=self.success, text=tr("仅使用成功记录", "Success only"),
                                           command=self.filter_changed)
        self.success_btn.pack(side="left")
        self.dedup_btn = ttk.Checkbutton(checks, variable=self.dedup, text=tr("排除重复数据", "Remove duplicates"),
                                         command=self.update_count)
        self.dedup_btn.pack(side="left", padx=14)
        self.note = ttk.Label(checks, style="Hint.TLabel")
        self.note.pack(side="left")
        self.tools = ttk.Frame(body)
        ttk.Label(self.tools, text=tr("查找记录", "Find run")).pack(side="left")
        ttk.Entry(self.tools, textvariable=self.search).pack(side="left", fill="x", expand=True, padx=8)
        for label, value in [(tr("全选可见", "Select visible"), True), (tr("取消可见", "Clear visible"), False)]:
            ttk.Button(self.tools, text=label, command=lambda v=value: self.select_visible(v)).pack(side="left", padx=3)
        self.list_frame = ttk.Frame(body)
        self.list_frame.pack(fill="both", expand=True, pady=6)
        self.table = ttk.Treeview(self.list_frame, columns=("check", "run", "scene", "target"), show="headings",
                                  height=9, selectmode="browse")
        scroll = ttk.Scrollbar(self.list_frame, orient="vertical", command=self.table.yview)
        scroll.pack(side="right", fill="y")
        self.table.configure(yscrollcommand=scroll.set)
        self.table.pack(fill="both", expand=True)
        for key, label, width in [
            ("check", tr("选择", "Use"), 65), ("run", tr("运行记录", "Run"), 234),
            ("scene", tr("场景 · 版本", "Scene · revision"), 226), ("target", tr("目标 XYZ（米）", "Target XYZ (m)"), 192)
        ]:
            self.table.heading(key, text=label, anchor="w")
            self.table.column(key, width=width, stretch=key!="check", minwidth=50)
        self.table.tag_configure("excluded", foreground="#97a3b2")
        self.table.bind("<ButtonRelease-1>", lambda e: self.toggle(self.table.identify_row(e.y)))
        self.table.bind("<space>", lambda _: self.toggle(self.table.focus()))
        self.summary = ttk.Label(line(), style="Count.TLabel")
        self.summary.pack(side="left")
        self.detail = ttk.Label(body, style="Hint.TLabel", wraplength=700)
        self.detail.pack(fill="x", pady=(0, 5))
        bottom = line()
        self.generate = ttk.Button(bottom, style="Primary.TButton", text=tr("生成 Skill", "Generate Skill"), command=self.save)
        self.generate.pack(side="right")
        self.cancel_btn = ttk.Button(bottom, text=tr("取消", "Cancel"), command=self.cancel)
        self.cancel_btn.pack(side="right", padx=9)
        ttk.Label(bottom, text=tr("仿真参考包 · 不下发实机动作", "Simulation references only · No hardware commands"),
                  style="Hint.TLabel").pack(side="left")
        self.title.trace_add("write", lambda *_: self.check_name())
        self.search.trace_add("write", lambda *_: self.render())
        self.reload()
        root.update_idletasks()
        sw, sh = root.winfo_screenwidth(), root.winfo_screenheight()
        w = min(sw-24, max(root.winfo_reqwidth()+8, int(root.winfo_fpixels("595p"))))
        h = min(sh-76, root.winfo_reqheight()+95)
        root.geometry(f"{w}x{h}+{(sw-w)//2}+{max(0,(sh-h)//2-20)}")
        root.minsize(min(w, root.winfo_reqwidth()), min(h, root.winfo_reqheight()))
        root.lift()
        root.after(60, self.poll)

    def browse(self, folder):
        if folder:
            value = filedialog.askdirectory(parent=self.root, mustexist=True)
        else:
            value = filedialog.askopenfilename(parent=self.root, filetypes=[("ZIP", "*.zip")])
        if value:
            self.source = Path(value)
            self.reload()

    def reload(self):
        if self.exporting:
            return
        self.stop.set()
        token = self.stop = Event()
        self.rows, self.rejected, self.group = [], [], ""
        self.groups.set("")
        self.groups.configure(values=(), state="disabled")
        self.picked.clear()
        self.duplicates.clear()
        self.search.set("")
        self.files.pack_forget()
        self.tools.pack_forget()
        mode, source = self.mode.get(), self.source
        if mode in ("manual", "import"):
            self.tools.pack(before=self.list_frame, fill="x", pady=3)
        if mode == "import":
            self.files.pack(before=self.options, fill="x", pady=4)
            self.path.configure(text=source.name[:55] if source else self.tr("选择 ZIP 或包含运行结果的目录", "Choose a ZIP or run folder"))
        self.detail.configure(text="")
        self.filter_changed()
        if mode == "import" and not source:
            self.summary.configure(text=self.tr("等待选择数据集", "Choose a dataset"))
            return
        self.summary.configure(text=self.tr("正在校验…", "Checking…"))
        def progress(i, total):
            if token.is_set():
                raise InterruptedError()
            self.events.put((token, "progress", f"{i} / {total}"))
        self.work("scan", lambda: scan(self.trial, mode, source, progress))

    def work(self, event, fn):
        token = self.stop
        def run():
            try:
                self.events.put((token, event, fn()))
            except Exception as error:
                self.events.put((token, "error", str(error)))
        Thread(target=run, daemon=True).start()

    def poll(self):
        try:
            while True:
                token, event, data = self.events.get_nowait()
                if token.is_set():
                    continue
                if event == "saved":
                    self.receipt = data
                    self.root.destroy()
                    return
                if event == "progress":
                    self.summary.configure(text=self.tr("正在校验  ", "Checking  ")+data)
                elif event == "error":
                    if self.exporting:
                        self.lock(False)
                    self.summary.configure(text=self.tr("无法完成，请检查数据和名称", "Check dataset and name"))
                    self.detail.configure(text=data)
                else:
                    self.loaded(*data)
        except Empty:
            pass
        self.root.after(60, self.poll)

    def description(self, spec):
        tr = self.tr
        arm = tr("左臂", "Left") if spec["arm"] == "left" else tr("右臂", "Right")
        task = {"nano-room-mobile-pick": tr("移动抓取", "Mobile pick"),
                "nano-room-stationary-pick": tr("原地抓取", "Stationary pick")}.get(spec["kind"])
        task = task or (tr("抓放", "Pick & place") if spec["task"] == "pick_place" else tr("抓取保持", "Lift & hold"))
        obj = spec.get("object", {}).get("name", tr("固定方块", "Fixture cube"))
        return f"{arm} {task} {obj}"

    def loaded(self, rows, rejected):
        self.rows, self.rejected = rows, rejected
        counts = Counter(r["group"] for r in rows)
        if not counts:
            self.summary.configure(text=self.tr("未找到可用的抓取记录", "No compatible grasp records"))
            self.detail.configure(text=(rejected[0]["reason"] if rejected else
                self.tr("需包含 result.json、场景和观测轨迹。", "Include results, scene and observation files.")))
            return
        self.group_keys = list(counts)
        labels = []
        for i, key in enumerate(counts, 1):
            spec = next(r["spec"] for r in rows if r["group"] == key)
            size = "×".join(f"{s*1000:g}" for s in spec["size_m"])
            room = " · "+"×".join(map(str, spec["room_m"]))+" m" if spec.get("room_m") else ""
            obj = spec.get("object", {})
            appearance = obj.get("color") or obj.get("appearance")
            color = f" · {appearance}" if appearance and appearance != "neutral" else ""
            labels.append(f"{i}. {self.description(spec)}{color} · {size} mm{room} · {counts[key]}")
        self.groups.configure(values=labels, state="readonly")
        self.groups.current(0)
        self.set_group()

    def set_group(self):
        self.group = self.group_keys[self.groups.current()]
        candidates = [r for r in self.rows if r["group"] == self.group]
        if self.mode.get() == "manual":
            self.picked = {r["run"] for r in candidates if r["run"] == self.trial.name}
        else:
            self.picked = {r["run"] for r in candidates}
        proposed = self.description(candidates[0]["spec"])
        new_name = "".join(c if c.isprintable() and c not in '<>:"/\\|?*' else "_" for c in proposed)[:64].rstrip(". ")
        if not self.title.get().strip() or self.title.get() == self.default_name:
            self.title.set(new_name)
        self.default_name = new_name
        self.search.set("")
        self.detail.configure(text=self.tr("按手臂、任务、物体和坐标系分组。目标、导航和观测轨迹相同才去重。",
            "Grouped by arm, task, object and frame. Duplicates share target, navigation and trajectory."))

    def filter_changed(self):
        self.note.configure(text="" if self.success.get() else self.tr("失败记录仅附诊断，不作为示范。", "Failures are diagnostics only."))
        self.render()

    def render(self):
        self.table.delete(*self.table.get_children())
        query = self.search.get().strip().casefold()
        for i, row in enumerate(self.rows):
            if row["group"] != self.group or ("failure" in row and self.success.get()):
                continue
            scene, rev = row["scene"]
            scene = f"{scene} · v{rev}" if scene else "—"
            xyz = "  ".join(f"{v:.3f}" for v in row["info"]["target"]["pick_m"])
            if query and query not in f"{row['run']} {scene} {xyz}".casefold():
                continue
            self.table.insert("", "end", iid=str(i), values=(self.mark(row), row["run"], scene, xyz))
        self.update_count()

    def mark(self, row):
        if row["run"] in self.duplicates:
            return self.tr("重复", "Dup.")
        return ("☑" if row["run"] in self.picked else "☐") + (" !" if "failure" in row else "")

    def select_visible(self, select):
        for item in self.table.get_children():
            row = self.rows[int(item)]
            (self.picked.add if select else self.picked.discard)(row["run"])
            self.table.set(item, "check", self.mark(row))
        self.update_count()

    def toggle(self, item):
        if item and not self.exporting and self.mode.get() in ("manual", "import"):
            row = self.rows[int(item)]
            self.picked.symmetric_difference_update([row["run"]])
            self.table.set(item, "check", self.mark(row))
            self.update_count()

    def check_name(self):
        ready = self.title.get().strip() and getattr(self, "valid_count", 0) and not self.exporting
        self.generate.configure(state="normal" if ready else "disabled")

    def update_count(self):
        records, failures, dup = select_rows(self.rows, self.group, self.picked, self.success.get(), self.dedup.get())
        previous = self.duplicates
        self.duplicates = set(dup)
        if previous or dup:
            for iid in self.table.get_children():
                row = self.rows[int(iid)]
                self.table.set(iid, "check", self.mark(row))
                self.table.item(iid, tags=("excluded",) if row["run"] in self.duplicates else ())
        n, d, f = len(records), len(dup), len(failures)
        total = len(self.rows)+len(self.rejected)
        self.valid_count = n
        self.check_name()
        if self.group:
            self.summary.configure(text=self.tr(
                f"有效示范 {n}   ·   重复 {d}   ·   诊断 {f}   ·   其他排除 {total-n-d-f}   ·   共 {total}",
                f"{n} examples   ·   {d} duplicates   ·   {f} diagnostics   ·   {total-n-d-f} excluded   ·   {total} total"))

    def lock(self, value):
        self.exporting = value
        if value:
            self.disabled = []
            def disable(container):
                for item in container.winfo_children():
                    if isinstance(item, (ttk.Entry, ttk.Button, ttk.Radiobutton, ttk.Checkbutton)) and item.instate(["!disabled"]):
                        self.disabled.append(item)
                        item.state(["disabled"])
                    disable(item)
            disable(self.root)
        else:
            for item in self.disabled:
                item.state(["!disabled"])

    def save(self):
        if self.exporting or self.generate.instate(["disabled"]):
            return
        self.lock(True)
        self.summary.configure(text=self.tr("正在打包并校验…", "Packaging and verifying…"))
        args = (self.out, self.title.get(), self.mode.get(), self.rows, self.rejected, self.group,
                self.picked.copy(), self.success.get(), self.dedup.get())
        self.work("saved", lambda: export_selection(*args))

    def cancel(self):
        if not self.exporting:
            self.stop.set()
            self.root.destroy()


def choose_skill(trial, out, zh):
    if os.name == "nt":
        import ctypes
        ctypes.windll.user32.SetProcessDPIAware()
    root = tk.Tk()
    dialog = SkillDialog(root, trial, out, zh)
    root.mainloop()
    return dialog.receipt
