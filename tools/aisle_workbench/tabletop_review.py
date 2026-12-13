"""Review tabletop photo measurements before committing them to the open Studio scene."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tkinter as tk
from tkinter import filedialog, messagebox, simpledialog, ttk

from PIL import Image, ImageTk

from workcell_overlay import rectangle_map, projected_edges, checkpoint
from workcell_camera import camera_key, profile, restore, save_json
from tabletop_photo import (camera_points, load_capture, measure, photo_item,
                            pose_from_marks, reviewed, rgb_proposals, sample_box_colour)

FIELDS = ("长 (mm)", "宽 (mm)", "高 (mm)", "底面中心 X (mm)", "底面中心 Y (mm)", "底面中心 Z (mm)", "绕 Z 角度 (°)")
SOURCES = {"depth":"深度估算", "default":"模板默认", "manual":"手动填写"}


def candidate_name(item):
    if item["kind"] == "table":
        return "工作台"
    return {"red":"红色方块", "green":"绿色方块", "blue":"蓝色方块"}.get(item.get("appearance"), "方块")


class Review:
    def __init__(self, root):
        self.root = root
        self.workcell = json.loads(os.environ.get("AISLE_WORKCELL_CONTEXT", "null"))
        root.title("AISLE Studio · 从照片或深度图建桌面场景")
        root.geometry("1030x660")
        self.image = self.capture = None
        self.result, self.items, self.edits = [], [], []
        self.checked, self.choice_buttons = [], []
        self.index, self.mode, self.marks = None, None, []
        bar = ttk.Frame(root, padding=8)
        bar.pack(fill="x")
        for label, action in (("打开照片 / RGB-D 采集文件", self.open),
                              ("本机相机拍一帧", self.take_frame),
                              ("标定桌面坐标", self.calibrate), ("框选方块", lambda:self.mark("box")),
                              ("框选桌子", lambda:self.mark("table"))):
            ttk.Button(bar, text=label, command=action).pack(side="left", padx=3)
        tools = ttk.Frame(root, padding=(8,0))
        tools.pack(fill="x")
        self.tools = tools
        for label, command in (("保存工位标定", self.save_profile), ("载入工位标定", self.load_profile)):
            ttk.Button(tools, text=label, command=command).pack(side="left", padx=3)
        self.overlay = tk.BooleanVar(value=True)
        ttk.Checkbutton(tools, text="叠加模型轮廓", variable=self.overlay, command=self.draw).pack(side="left")
        for label, command in (("标定照片平面", self.planar_registration), ("核对独立测点", self.start_check),
                               ("导出误差", self.export_checks)):
            ttk.Button(tools, text=label, command=command).pack(side="left", padx=3)
        if self.workcell:
            options = ttk.Frame(root, padding=(8,0))
            options.pack(fill="x")
            ttk.Label(options,text="固定支撑面").pack(side="left")
            tables = [f"{t['name']} · Z {t['z_mm']:.1f} mm" for t in self.workcell["tables"]]
            self.desk = ttk.Combobox(options,state="readonly",values=tables,width=32)
            self.desk.pack(side="left")
            self.desk.current(0)
            self.desk.bind("<<ComboboxSelected>>",lambda e:self.select())
            ttk.Label(options,text="更新目标").pack(side="left")
            self.target = ttk.Combobox(options,state="readonly",values=["新增方块"]+[name for _,name in self.workcell["boxes"]],width=24)
            self.target.pack(side="left")
            self.target.current(0)
        self.status = tk.StringVar(value="选择 JPG、PNG 或 RGB-D 采集清单 (.json)。")
        ttk.Label(root, textvariable=self.status, padding=6, wraplength=970).pack(fill="x")
        body = ttk.Panedwindow(root, orient="horizontal")
        body.pack(expand=True, fill="both")
        self.canvas = tk.Canvas(body, background="#232832", highlightthickness=0, width=600)
        body.add(self.canvas, weight=3)
        self.canvas.bind("<Configure>", lambda e:self.draw())
        self.canvas.bind("<Button-1>", self.click)
        panel = ttk.Frame(body, padding=10)
        body.add(panel, weight=1)
        actions = ttk.Frame(panel)
        actions.pack(fill="x")
        self.editing_name = tk.StringVar()
        if not self.workcell:
            ttk.Button(actions,text="全选",command=lambda:self.select_all(True)).pack(side="left")
            ttk.Button(actions,text="清空选择",command=lambda:self.select_all(False)).pack(side="left")
        self.current_choice = tk.IntVar(value=-1)
        scroll = ttk.Frame(panel)
        scroll.pack(fill="x")
        self.choices_canvas = tk.Canvas(scroll, height=100, width=200, highlightthickness=0)
        self.choices_canvas.pack(side="left",expand=True,fill="x")
        bar = ttk.Scrollbar(scroll, orient="vertical", command=self.choices_canvas.yview)
        bar.pack(side="right", fill="y")
        self.choices_canvas.configure(yscrollcommand=bar.set)
        self.choices = ttk.Frame(self.choices_canvas)
        self.choices_canvas.create_window(0,0,anchor="nw",window=self.choices)
        self.choices.bind("<Configure>",lambda _:self.choices_canvas.configure(scrollregion=self.choices_canvas.bbox("all")))
        ttk.Label(panel,textvariable=self.editing_name).pack(anchor="w")
        form = ttk.Frame(panel)
        form.pack(fill="x", pady=6)
        self.fields, self.source_labels = [], []
        for i, name in enumerate(FIELDS):
            ttk.Label(form, text=name).grid(row=i,column=0,sticky="w")
            var = tk.StringVar()
            entry = ttk.Entry(form, textvariable=var, width=12)
            entry.grid(row=i,column=1,padx=4,pady=3)
            if self.workcell and i==5:
                entry.configure(state="readonly")
            source = ttk.Label(form, width=9)
            source.grid(row=i,column=2)
            self.fields.append(var)
            self.source_labels.append(source)
            var.trace_add("write", lambda *_, n=i:self.show_source(n))
        ttk.Label(panel, text="坐标以机器人底座在地面的投影为原点，X 向前、Y 向左、Z 向上。桌腿默认落地，方块默认质量 20 g。", wraplength=280).pack(anchor="w",pady=5)
        self.apply_button = ttk.Button(panel, command=self.apply)
        self.apply_button.pack(fill="x",pady=6)
        self.sync_apply()
        ttk.Button(panel,text="取消", command=root.destroy).pack(fill="x")

    def open(self):
        path = filedialog.askopenfilename(parent=self.root, filetypes=[
            ("照片或采集清单","*.jpg *.jpeg *.png *.json"),("所有文件","*.*")])
        if path:
            try:
                self.load(path)
            except Exception as exc:
                messagebox.showerror("导入失败", str(exc), parent=self.root)

    def take_frame(self):
        if getattr(self, "recording", False):
            return
        folder=filedialog.askdirectory(parent=self.root,title="选择采集文件保存位置")
        if not folder:
            return
        serial=simpledialog.askstring("选相机","多相机时请输入机身序列号；单相机可留空。",parent=self.root)
        if serial is None:
            return
        cmd=[sys.executable,str(Path(__file__).with_name("capture_tabletop.py")),folder]
        if serial.strip():
            cmd.extend(["--serial",serial.strip()])
        import threading
        import queue
        replies=queue.Queue()
        def record():
            try:
                p=subprocess.run(cmd,capture_output=True,timeout=30,creationflags=getattr(subprocess,"CREATE_NO_WINDOW",0))
                if p.returncode:
                    raise ValueError(p.stderr.decode("utf-8","replace").strip().splitlines()[-1])
                replies.put((True,p.stdout.decode("utf-8","replace").strip().splitlines()[-1]))
            except Exception as exc:
                replies.put((False,str(exc)))
        def poll():
            if replies.empty():
                self.root.after(100,poll)
                return
            self.recording=False
            ok,value=replies.get()
            try:
                if not ok:
                    raise ValueError(value)
                self.load(value)
            except Exception as exc:
                self.status.set(str(exc))
        self.recording=True
        self.status.set("正在读取相机的一组彩色和深度帧…")
        threading.Thread(target=record,daemon=True).start()
        self.root.after(100,poll)

    def load(self, path):
        image, capture, digest = load_capture(path)
        items = rgb_proposals(image)
        hint = "尺寸和位置已填入模板默认值，可直接应用或按实测修改。方块默认放在 750 mm 高的桌面上。"
        if capture is not None:
            if capture[3] is not None:
                items = measure(*capture)
                hint = "深度估算为可见范围。请核对遮挡、桌边和接触尺寸，勾选要添加的物品。"
            else:
                hint = "已载入深度。点「标定桌面坐标」可估算尺寸和位置。"
        self.plane, self.plane_marks, self.checks = None, [], []
        self.key = camera_key(path, image, capture[1]) if capture is not None else None
        self.calibration_digest, self.calibration_pixels = digest, []
        self.image, self.capture, self.digest = image, capture, digest
        self.mode, self.marks = None, []
        self.set_items(items)
        self.status.set(hint)

    def save_profile(self):
        if self.capture is None or self.capture[3] is None:
            self.status.set("请先打开 RGB-D 采集文件并完成坐标标定。")
            return
        path = filedialog.asksaveasfilename(parent=self.root, title="保存工位标定",
                                            defaultextension=".json", filetypes=[("工位标定","*.json")])
        if path:
            try:
                save_json(path, profile(self.key, self.capture[3], self.calibration_digest, self.calibration_pixels))
                self.status.set("已保存工位标定。相机或机器人底座移动后需重新标定。")
            except (ValueError, OSError) as exc:
                self.status.set(str(exc))

    def load_profile(self):
        if self.capture is None:
            self.status.set("请先打开同一工位的 RGB-D 采集文件。")
            return
        path = filedialog.askopenfilename(parent=self.root, title="载入工位标定", filetypes=[("工位标定","*.json")])
        if not path:
            return
        try:
            data = json.loads(Path(path).read_bytes())
            depth, intr, scale, current = self.capture
            pose = restore(data, self.key, current)
            if not messagebox.askyesno("核对采集姿态", "相机与机器人底座之间的位置和朝向是否与标定时相同？腕部相机需回到同一姿态。载入后将重新计算候选模型。",parent=self.root):
                return
            items = measure(depth, intr, scale, pose)
            self.capture = (depth, intr, scale, pose)
            self.calibration_digest = data["calibration_capture"]
            self.calibration_pixels = data["calibration_pixels"]
            self.mode, self.marks = None, []
            self.checks = []
            self.set_items(items)
            self.status.set("工位坐标已载入，已按机器人底座坐标重新计算。")
        except (ValueError, KeyError, TypeError, OSError) as exc:
            self.status.set(f"标定载入失败 · {exc}")

    def set_items(self, items):
        self.index = None
        if self.workcell:
            items = [item for item in items if item["kind"]=="box"]
        for item in items:
            sample_box_colour(self.image, item)
        self.items = items
        for child in self.choices.winfo_children():
            child.destroy()
        self.checked.clear()
        self.choice_buttons.clear()
        self.current_choice.set(-1)
        self.choices_canvas.yview_moveto(0)
        self.edits = [["" if v is None else str(v) for v in item["values"]] for item in items]
        for i in range(len(items)):
            self.add_choice(i)
        self.editing_name.set("")
        if items:
            self.select(0)
        else:
            for var in self.fields:
                var.set("")
        self.sync_apply()
        self.draw()

    def add_choice(self, index):
        item = self.items[index]
        var = tk.BooleanVar(value=False)
        self.checked.append(var)
        row = ttk.Frame(self.choices)
        row.pack(anchor="w")
        name = f"{index+1}  {candidate_name(item)}"
        command = lambda: self.select(index)
        if self.workcell:
            button = ttk.Radiobutton(row,text=name,variable=self.current_choice,value=index,command=command)
        else:
            button = ttk.Checkbutton(row,text=name,variable=var,command=command)
        button.pack(side="left")
        if "srgb" in item:
            colour = "#{:02x}{:02x}{:02x}".format(*item["srgb"])
            swatch = tk.Label(row, background=colour, width=2, relief="solid", borderwidth=1)
            swatch.pack(side="left", padx=3)
            swatch.bind("<Button-1>", lambda _: button.invoke())
        self.choice_buttons.append(button)

    def select_all(self, checked):
        for var in self.checked:
            var.set(checked)
        self.sync_apply()

    def sync_apply(self):
        count = sum(var.get() for var in self.checked)
        ready = self.index is not None if self.workcell else count > 0
        self.apply_button.configure(text="更新所选方块" if self.workcell else f"添加勾选的物品（{count}）",
                                    state="normal" if ready else "disabled")

    def store(self):
        if self.index is not None:
            self.edits[self.index] = [v.get() for v in self.fields]

    def select(self, index=None):
        if index is None:
            index = self.index
        if index is None:
            return
        self.store()
        self.index = index
        self.current_choice.set(index)
        self.editing_name.set(f"正在编辑：{index+1}  {candidate_name(self.items[index])}")
        self.sync_apply()
        if self.workcell:
            self.edits[self.index][5] = str(self.workcell["tables"][self.desk.current()]["z_mm"])
        for var, value in zip(self.fields,self.edits[self.index]):
            var.set(value)
        self.draw()

    def show_source(self,n):
        if self.index is None:
            self.source_labels[n].configure(text="")
            return
        item = self.items[self.index]
        try:
            same = float(self.fields[n].get()) == item["values"][n]
            label = SOURCES[item["sources"][n]] if same else SOURCES["manual"]
        except ValueError:
            label = "待填写"
        if self.workcell and n==5:
            label = "工位桌面"
        self.source_labels[n].configure(text=label)
        if getattr(self, "draw_pending", None) is not None:
            self.root.after_cancel(self.draw_pending)
        self.draw_pending = self.root.after_idle(self.refresh_overlay)

    def refresh_overlay(self):
        self.draw_pending = None
        self.draw()

    def draw(self):
        if self.image is None:
            return
        self.canvas.delete("all")
        self.scale = min(max(1,self.canvas.winfo_width())/self.image.width,
                         max(1,self.canvas.winfo_height())/self.image.height)
        size = tuple(max(1,round(v*self.scale)) for v in self.image.size)
        self.preview = ImageTk.PhotoImage(self.image.resize(size,Image.Resampling.BILINEAR))
        self.canvas.create_image(0,0,anchor="nw",image=self.preview)
        for i,item in enumerate(self.items):
            xy = [float(v)*self.scale for p in item["outline"] for v in p]
            color = "#ffbe35" if i==self.index else "#49d9ff"
            self.canvas.create_polygon(*xy,fill="",outline=color,width=2)
            self.canvas.create_text(*xy[:2],text=str(i+1),fill=color,anchor="sw")
        if self.overlay.get():
            for i,item in enumerate(self.items):
                values = [v.get() for v in self.fields] if i==self.index else self.edits[i]
                try:
                    edges = projected_edges(item["kind"], list(map(float,values)), self.capture, self.plane)
                except (ValueError, ArithmeticError):
                    continue
                for a,b in edges:
                    self.canvas.create_line(*(n*self.scale for n in [*a,*b]), fill="#6cff81", width=2, dash=(6,3))
        for check in self.checks:
            x,y = [v*self.scale for v in check["pixel"]]
            self.canvas.create_text(x,y,text="+",fill="magenta")
        for u,v in self.marks:
            x,y = u*self.scale,v*self.scale
            self.canvas.create_oval(x-4,y-4,x+4,y+4,fill="yellow")

    def mark(self, mode):
        if self.workcell and mode == "table":
            self.status.set("当前复用固定工作台，请框选方块。")
            return
        if self.image is not None:
            self.mode, self.marks = mode, []
            self.status.set("点击目标外框的两个对角。")
            self.draw()

    def planar_registration(self):
        if self.image is None:
            self.status.set("请先载入照片。")
            return
        if self.capture is not None and self.capture[3] is not None:
            self.status.set("这帧已有三维标定，可直接叠加或核对。")
            return
        s = simpledialog.askstring("同平面四点", "准备与机器人 X/Y 轴平行的实测矩形。输入起点 X,Y,Z 和沿 +X、+Y 的两条边长（毫米）。",parent=self.root)
        if s is None:
            return
        try:
            self.reference = list(map(float,s.replace("，",",").split(",")))
            if len(self.reference)!=5:
                raise ValueError()
        except ValueError:
            self.status.set("请输入五个以逗号分隔的数值。")
            return
        self.mode, self.marks = "plane", []
        self.status.set("依次点矩形的起点、+X 角、对角、+Y 角。绿色虚线表示同平面上的模型边界。")
        self.draw()

    def start_check(self):
        if self.image is None or (self.plane is None and (self.capture is None or self.capture[3] is None)):
            self.status.set("先标定照片平面或载入已标定的 RGB-D 帧。")
            return
        self.mode,self.marks = "check",[]
        self.status.set("点击一个独立实测点，避开标定点。普通照片的测点须位于参考平面。")

    def export_checks(self):
        if not getattr(self,"checks",[]):
            self.status.set("请先核对至少一个独立实测点。")
            return
        path = filedialog.asksaveasfilename(parent=self.root,title="保存核对结果",defaultextension=".json")
        if path:
            try:
                save_json(path,dict(schema="aisle.workcell-checks.v1",frame="robot_ground",unit="mm",
                                    capture_sha256=self.digest,checks=self.checks))
                self.status.set("已保存独立测点、实测坐标和逐轴误差。")
            except OSError as exc:
                self.status.set(str(exc))

    def calibrate(self):
        if self.capture is None:
            self.status.set("坐标标定需要 RGB-D 采集清单和已对齐的深度图。")
            return
        point = simpledialog.askstring("桌面标定", "桌面参考点在机器人地面坐标系中的 X,Y,Z (毫米)：",parent=self.root)
        if point is None:
            return
        try:
            import math
            self.origin = list(map(float,point.replace("，",",").split(",")))
            if len(self.origin)!=3 or not all(map(math.isfinite,self.origin)):
                raise ValueError()
        except ValueError:
            self.status.set("请输入三个用逗号分隔的有限数值。")
            return
        self.mode,self.marks="calibrate",[]
        self.status.set("在同一桌面依次点击：参考点 → 沿机器人正前方的点 → 从参考点朝机器人正左方的点。")
        self.draw()

    def click(self,event):
        if not self.mode or self.image is None:
            return
        u,v = int(event.x/self.scale), int(event.y/self.scale)
        if not (0<=u<self.image.width and 0<=v<self.image.height):
            return
        if self.mode == "check":
            self.mode = None
            depth_mode = self.capture is not None and self.capture[3] is not None
            axes = "XYZ" if depth_mode else "XY"
            s = simpledialog.askstring("独立测点", f"输入尺量的 {axes} 坐标（毫米，逗号分隔）。",parent=self.root)
            if s is None:
                return
            try:
                references = (self.calibration_pixels if self.calibration_digest==self.digest else []) if depth_mode else self.plane_marks
                result = checkpoint((u,v),list(map(float,s.replace("，",",").split(","))),
                                    self.capture,self.plane,references)
                self.checks.append(result)
                errors = "，".join(f"{axis} {n:+.1f}" for axis,n in zip(axes,result["error_mm"]))
                self.status.set(f"核对点 {len(self.checks)} · 估算减实测 · {errors} mm")
                self.draw()
            except (ValueError, ArithmeticError) as exc:
                self.status.set(str(exc))
            return
        self.marks.append((u,v))
        self.draw()
        if self.mode=="plane":
            if len(self.marks)==4:
                try:
                    self.plane = rectangle_map(self.marks,self.reference)
                    self.plane_marks,self.checks = list(self.marks),[]
                    self.status.set("平面标定完成。绿色虚线叠加桌面和同高度方块底边；核对点报告 X、Y 误差。")
                except ValueError as exc:
                    self.status.set(str(exc))
                self.mode,self.marks=None,[]
                self.draw()
            return
        if self.mode=="calibrate" and len(self.marks)==3:
            try:
                depth,intr,scale,_=self.capture
                pose = pose_from_marks(camera_points(depth,intr,scale),self.marks,self.origin)
                items=measure(depth,intr,scale,pose)
                self.checks = []
                self.calibration_digest, self.calibration_pixels = self.digest, list(self.marks)
                self.capture=(depth,intr,scale,pose)
                self.set_items(items)
                self.status.set("标定完成。请核对桌面边界及方块估算值。")
            except ValueError as exc:
                self.status.set(str(exc))
            self.mode,self.marks=None,[]
            self.draw()
        elif self.mode!="calibrate" and len(self.marks)==2:
            (a,b),(c,d)=self.marks
            if abs(a-c)>2 and abs(b-d)>2:
                self.store()
                box_index = sum(item["kind"] == "box" for item in self.items)
                item = photo_item(self.mode, [[a,b],[c,b],[c,d],[a,d]], box_index)
                sample_box_colour(self.image, item)
                self.items.append(item)
                self.edits.append(["" if v is None else str(v) for v in item["values"]])
                index = len(self.items)-1
                self.add_choice(index)
                self.select(index)
            self.mode,self.marks=None,[]
            self.status.set("已切换到手动核对。")
            self.draw()

    def apply(self):
        self.store()
        result = []
        for i,(item,values,on) in enumerate(zip(self.items,self.edits,self.checked)):
            if (i==self.index if self.workcell else on.get()):
                try:
                    fitted = dict(reviewed(item,values),capture_sha256=self.digest)
                    if self.workcell:
                        table = self.workcell["tables"][self.desk.current()]
                        idx = self.target.current()
                        fitted.update(target=self.workcell["boxes"][idx-1][0] if idx>0 else None,
                                      support=table["link"])
                    result.append(fitted)
                except ValueError:
                    self.status.set(f"请补全第 {i+1} 个模型的尺寸、位置和角度，或取消勾选。")
                    return
        if result:
            self.result=result
            self.root.destroy()
        else:
            self.status.set("请先选择至少一个模型。")


if __name__=="__main__":
    window=tk.Tk()
    review=Review(window)
    if len(sys.argv)==2:
        review.load(sys.argv[1])
    window.mainloop()
    print(json.dumps(review.result, allow_nan=False))
