"""Capture stock Blender showing a room, as the calibration point for the visual review.

Run with Blender 4.5:
    blender --factory-startup --python tools/capture_blender_reference.py -- ROOM.glb OUT_DIR ["Left front island"]

Writes blender-object.png (Object Mode, Move tool, the named object selected) and blender-edit.png
(Local View, Edit Mode, its largest upward face selected) plus receipt.json, then quits.
"""
import sys
import bpy
bpy.context.preferences.view.show_splash = False
import bmesh
import json
from mathutils import Vector
from pathlib import Path
from math import sin, cos

args = sys.argv[sys.argv.index('--') + 1:] if '--' in sys.argv else []
if len(args) < 2:
    raise SystemExit('usage: blender --factory-startup --python capture_blender_reference.py -- ROOM.glb OUT_DIR [OBJECT]')
source = Path(args[0]).resolve()
out = Path(args[1]).resolve()
out.mkdir(parents=True, exist_ok=True)
target_name = (args[2] if len(args) > 2 else 'Left front island').lower()
def setup():
    bpy.ops.object.select_all(action='SELECT')
    bpy.ops.object.delete(use_global=False)
    bpy.ops.import_scene.gltf(filepath=str(source))
    scene = bpy.context.scene
    objects = [o for o in scene.objects if o.type=='MESH']
    selected=next(o for o in objects if target_name in o.name.lower())
    bpy.ops.object.select_all(action='DESELECT')
    for o in objects:
        if 'ceiling' in o.name.lower() or o.name.lower()=='left wall': o.hide_set(True)
        o.select_set(False)
    selected.select_set(True)
    bpy.context.view_layer.objects.active=selected
    w=bpy.context.window_manager.windows[0]
    area=next(a for a in w.screen.areas if a.type=='VIEW_3D')
    region=next(r for r in area.regions if r.type=='WINDOW')
    tb=next(r for r in area.regions if r.type=='TOOLS')
    side=next(a for a in w.screen.areas if a.type=='OUTLINER')
    (out/'ui.json').write_text(json.dumps({'source':'Blender measured bpy screen areas', 'controls':{'aisle_scene.composer.side':{'rect':[side.x,0,side.width,side.height]}, 'aisle_scene.composer.tool_shelf':{'rect':[tb.x,0,tb.width,w.height]}}},indent=2))
    camera=area.spaces.active.region_3d
    camera.view_rotation=Vector((-sin(.53)*cos(.42),-cos(.53)*cos(.42),sin(.42))).to_track_quat('Z','Y')
    camera.view_location=(0,0,1.3); camera.view_distance=19; camera.view_perspective='ORTHO'
    area.spaces.active.shading.color_type='MATERIAL'
    area.spaces.active.shading.show_shadows=True
    area.spaces.active.shading.show_cavity=True
    area.spaces.active.shading.cavity_type='WORLD'
    for a in w.screen.areas:
        if a.type=='PROPERTIES': a.spaces.active.context='OBJECT'
    with bpy.context.temp_override(window=w, area=area, region=region):
        bpy.ops.wm.tool_set_by_id(name='builtin.move')
    def object_shot():
        with bpy.context.temp_override(window=w,area=area,region=region):
            bpy.ops.screen.screenshot(filepath=str(out/'blender-object.png'))
            bpy.ops.view3d.localview(frame_selected=True)
            bpy.ops.object.mode_set(mode='EDIT')
            bpy.ops.mesh.select_mode(type='FACE')
            bpy.ops.mesh.select_all(action='DESELECT')
            b=bmesh.from_edit_mesh(selected.data)
            face=max((f for f in b.faces if f.normal.z>.5),key=lambda f:f.calc_area(), default=None)
            if face is not None:
                face.select_set(True)
                b.faces.active=face
                bmesh.update_edit_mesh(selected.data)
            bpy.ops.wm.tool_set_by_id(name='builtin.move')
        return None
    def edit_shot():
        with bpy.context.temp_override(window=w,area=area,region=region):
            bpy.ops.screen.screenshot(filepath=str(out/'blender-edit.png'))
        (out/'receipt.json').write_text(json.dumps({'version':bpy.app.version_string,'objects':len(objects),'selected':selected.name,'source':str(source)},indent=2))
        bpy.ops.wm.quit_blender()
        return None
    bpy.app.timers.register(object_shot,first_interval=3)
    bpy.app.timers.register(edit_shot,first_interval=6)
    return None

bpy.app.timers.register(setup,first_interval=2)
