from pathlib import Path
import os, json, sys
import argparse
import numpy as np
from PIL import Image

root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/"tools"))
from studio_native import NativeStudio
from check_scene_editor import fixtures

parser = argparse.ArgumentParser(description="Exercise native tabletop creation, update and collision checks in a fresh session.")
for key in ("session", "studio", "remote"):
    parser.add_argument("--"+key, type=Path, required=True)
parser.add_argument("--backend", default="headless")
args = parser.parse_args()
run = args.session.resolve()
run.mkdir(parents=True, exist_ok=False)
project=run/"state/aisle/survey"
fixtures(project)
sample=run/"sample"
sample.mkdir()
# One downward-facing, registered pinhole camera. Depth millimetres.
d=np.zeros((480,640),np.uint16)
d[40:440,55:585]=650
d[195:243,342:402]=600
rgb=np.full((*d.shape,3),[43,52,63],np.uint8)
rgb[d==650]=[190,156,114]
rgb[d==600]=[54,116,204]
Image.fromarray(d).save(sample/"depth.png")
Image.fromarray(rgb).save(sample/"color.png")
pose=np.diag([1.,-1.,-1.,1.])
pose[:3,3]=[.35,0,1.40]
manifest=sample/"capture.json"
manifest.write_text(json.dumps(dict(color="color.png",depth="depth.png",aligned_to="color",
    intrinsics=[600,600,320,240],depth_scale_mm=1.,base_from_camera=pose.tolist()),indent=2))
# Drive the real Tk input controls only in this isolated test process.
(run/"sitecustomize.py").write_text('''
import sys
if sys.argv and sys.argv[0].endswith("tabletop_review.py"):
    import tkinter, os
    original=tkinter.Tk.mainloop
    def scripted(self,*a,**kw):
        import __main__ as main
        def interact():
            try:
                tool=main.review
                tool.load(os.environ["TEST_TABLETOP_CAPTURE"])
                if tool.workcell:
                    from pathlib import Path
                    mode = Path(os.environ["TEST_UPDATE_MODE"]).read_text().strip()
                    tool.target.current(0 if mode=="add" else 1)
                    offset = {"replace":10,"outside":5000,"add":-120}[mode]
                    tool.fields[3].set(str(float(tool.fields[3].get())+offset))
                    tool.apply()
                    return
                assert [i["kind"] for i in tool.items]==["table","box"]
                tool.choice_buttons[0].invoke()
                tool.choice_buttons[1].invoke()
                tool.fields[0].set("55")
                tool.apply()
            except Exception:
                import traceback
                traceback.print_exc()
                self.destroy()
        self.after(200,interact)
        return original(self,*a,**kw)
    tkinter.Tk.mainloop=scripted
''',encoding="utf8")
mode = run/"mode.txt"
mode.write_text("replace")
os.environ.update(TEST_UPDATE_MODE=str(mode), PYTHONPATH=str(run), PYTHONDONTWRITEBYTECODE="1",DOROBOT_AISLE_PYTHON=sys.executable,
    TEST_TABLETOP_CAPTURE=str(manifest), DOROBOT_AISLE_ROOT=os.environ.get("DOROBOT_AISLE_ROOT",str(root.parent/"aisle-workbench-runtime")))
app = NativeStudio(args,run)
print("Verifying",run,flush=True)
with app.launch():
    app.click("tabs.plugin_tab_aisle_scene")
    app.show_scene_library()
    app.modeling_menu("add",11)
    def objects(s):
        return "2 objects" in s["controls"].get("aisle_scene.composer.header",{}).get("text","")
    app.wait(objects,"RGB-D preview accepted",timeout=20)
    app.click("aisle_scene.composer.save")
    app.wait(lambda s:"Scene revision saved" in s["controls"].get("aisle_scene.composer.feedback",{}).get("text",""))
    wait_saved=lambda s: "Scene revision saved" in s["controls"].get("aisle_scene.composer.feedback",{}).get("text","")
    app.modeling_menu("add",15)
    app.wait(lambda s:"桌面物品已更新" in s["controls"].get("aisle_scene.composer.feedback",{}).get("text",""),"replace existing target",timeout=30)
    app.click("aisle_scene.composer.save")
    app.wait(wait_saved)
    mode.write_text("outside")
    app.modeling_menu("add",15)
    app.wait(lambda s:"位置核对失败" in s["controls"].get("aisle_scene.composer.feedback",{}).get("text",""),"reject box outside table")
    mode.write_text("add")
    app.modeling_menu("add",15)
    app.wait(lambda s:"3 objects" in s["controls"].get("aisle_scene.composer.header",{}).get("text",""),"add second box")
    app.click("aisle_scene.composer.save")
    app.wait(wait_saved)
records = [json.loads(p.read_bytes()) for p in project.glob("scenes/*/*.json")]
revs = sorted((r for r in records if any(i["name"].startswith("照片") for i in r["instances"])),key=lambda r:r["revision"])
assert len(revs)>=3
old,new,extra=revs[-3:]
assert len(extra["instances"])==3 and extra["instances"][:2]==new["instances"]
assert extra["instances"][2]["support"]==new["instances"][1]["support"]
assert old.get("registration")==new.get("registration")
assert len(old["instances"])==len(new["instances"])==2
assert old["instances"][0]==new["instances"][0]
a,b=old["instances"][1],new["instances"][1]
assert a["id"]==b["id"] and a["support"]==b["support"] and a["asset"]!=b["asset"]
assert abs(b["position_m"][0]-a["position_m"][0]-.010)<.00001
pin=b["asset"]
asset=json.loads((project/"assets"/pin["id"]/f'{pin["revision"]}.json').read_bytes())
assert asset["photo_fit"]["sources"][5]=="support"
print("Verified native create, replace, reject outside table, and add: table pin and box identity preserved; X moved 10 mm, named support retained.")
