# Model and place assets in AISLE Studio

Open **Scene** to enter the modeling workspace. Search the **Outliner** or click geometry to select a scene instance. The eye control toggles visibility. Expand the disclosure beside a mesh object to see its pinned geometry revision. Click that child row to edit the instance’s mesh. Entering Edit Mode reveals its geometry in the tree. Clicking the geometry again opens Mesh Data Properties, where you can inspect its name, size and median. The labelled **Object**, **Assets** and **Room** tabs beside Properties open the corresponding settings. **‹ Studio** exposes scene revisions, agent proposals and the other Studio pages. Drag the divider to resize the sidebar or Outliner. Small scenes leave more space for Properties until you set the split yourself. A single header row holds the project, mode, viewport menus, **Find tool** and view options. In a narrow window the viewport menus and options wrap onto a second line. When the viewport is narrow, open **View** to isolate a selection, switch lighting, toggle wireframes or snap movement to a 10 cm grid. Use **File → Scene library** to browse saved rooms, **File → Room from photo** to start reconstruction and **File → Save scene** to keep edits. You can also press **⌘S** on Mac or **Ctrl+S** with focus in the editor. The document selector in the header switches between saved rooms. The status bar shows the current revision, object count and save state.

Open **Add** above the viewport to create a primitive or import a mesh. Choose **Object → Edit mesh**, or **Geometry → Edit mesh** in Object Properties, to work on the selected object's polygons. In Edit Mode, press **1**, **2** or **3** for vertex, edge or face selection. The menu beside **Mesh** changes with the selection mode. For example, **Edge → Loop cut** works on an edge strip and **Face → Inset faces** works on face regions. **Mesh** contains shared commands such as Subdivide and Mirror.

Press **Tab** to switch modes with viewport focus. **Done**, **Apply mesh**, and **Discard** sit beside the mode selector. After applying mesh changes, save the scene to keep its updated asset reference. Use **»** below the last tool for a shelf with tool names. **T** toggles the shelf and **N** toggles the sidebar. Middle-drag or Alt-drag orbits, adding Shift pans, and scrolling zooms.

Right-click an object to edit its mesh, frame it, duplicate it, move it to a collection, hide it or delete it. Right-click empty space to add a cube, import a model or build a room from a photo. In Edit Mode, right-click to choose a mesh tool. Use the arrow keys and **Enter** to choose an item, or **Esc** to close the menu.

Press **F3** while working in the viewport or inspector, or click the magnifying glass beside the viewport menus. In Object Mode, type a command such as **Top view** and press **Enter** to run it. In Edit Mode, search for an operation such as **Loop cut** to open its settings and select the appropriate component type. Apply the operation in **Tool** settings after choosing the components. **Esc** closes the search. Search for **Save scene** in Object Mode or **Export mesh** in Edit Mode to run the corresponding File command.

## Import a room

For a photograph, drop a JPEG or PNG onto the Object Mode viewport or choose **Add → Room from photo…**. Click four corners of a rectangular patch on the rear wall in clockwise order, starting at the upper left. The preview shows how Studio straightens the patch. **Undo last corner** lets you adjust a point. Enter the room width, depth and height in metres. Use site measurements when scale matters.

Use **Add → Save workcell as…** to share a scene bundle with its pinned assets and robot registration. Open the saved layout and choose **Add → Update tabletop object…** to add or replace one box from a photo or a registered depth capture. Choose the fixed support and either **新增方块** or the existing instance name. The reviewed bottom snaps to the named surface. The editor checks its footprint and collisions before applying the update. Replacing preserves the instance ID and physical properties. Save to record the new scene revision; keep the camera registration JSON alongside the scene when sharing the RGB-D calibration.

For a table and loose boxes, choose **Add → Tabletop from photo or RGB-D…**. In the review window, open a JPEG/PNG for outline suggestions or open an aligned RGB-D capture manifest for metric estimates. Plain photos and manually outlined objects start with editable template dimensions and positions. The default table is 1200 × 600 × 750 mm at (900, 0, 0) mm in the robot ground frame. The first box is 50 × 40 × 30 mm at (450, 0, 750) mm. Additional boxes have separate starting positions. These are example placements; edit them to match the real setup. Select a candidate to edit its length, width, height, bottom-centre position (mm) and yaw (degrees). Tick the checkbox beside each object to add. A new photo starts with no boxes checked. Use Select all to import every candidate together. Missed objects can be outlined manually. Apply the selection, then save the scene. Box mass defaults to 20 g. The resulting asset revision records the capture digest and source of each value.

To record a Gemini observation on the computer the camera is connected to, use the local capture button or run `python capture_tabletop.py <existing-output-directory> --serial <camera-serial>` from `tools/aisle_workbench` with OpenCV, NumPy and a compatible Orbbec Python SDK. Copy the resulting capture folder to the Studio computer and open its `capture.json`. Keep the two PNGs alongside it. The manifest names the rectified colour image (`color`), aligned 16-bit depth PNG (`depth`), `aligned_to: "color"`, colour `intrinsics: [fx, fy, cx, cy]` in pixels, and `depth_scale_mm` in millimetres per depth unit.

A capture can include `base_from_camera`, a 4×4 rigid transform with translation in metres, from optical axes (right, down, forward) to robot ground axes (forward, left, up). For a wrist camera this transform is specific to the capture pose. Without it, select **标定桌面坐标**, enter the measured XYZ of one tabletop mark relative to the robot's ground origin, and click that mark, a mark in the robot's forward direction, then a mark to its left. Use perpendicular lines on a level table. Capture the tabletop edges and separated boxes; the fit uses visible surfaces and can underestimate occluded sizes. Use a separate measured point to check the resulting position before collecting training data.

For a simulation-ready Nano floor pickup, choose **Add → Nano training room with red cube**. The preset creates a 6 × 4 m open-front room, a fixed workbench at (0, 1) m and one movable 40 mm red cube at (0.76, 0.16) m on the floor. The Nano mobile transfer controller searches the floor for the cube and uses the oak tabletop as the destination. The scene and matching task are saved in their libraries. In **Task → Scene binding**, select **Nano · 红方块搬运训练** and use the task. Repeating the command reuses an unchanged preset; an unsaved editor draft stays open.

Choose **Place room shell** to add the floor, rear wall and two side walls together. The rear wall has editable polygon colours sampled from the photograph. The floor and side walls are plain solids. Furniture and areas hidden from the camera need separate assets. In an empty scene, Studio sets the footprint from your dimensions. **Undo** removes the complete placement in one step. **Save scene** makes a revision you can reopen or bind to a Nexus task.

Drop an OBJ or binary glTF file on the viewport, or choose **Import**. Studio uses metres. OBJ uses Z up. GLB nodes use their glTF transforms and Y-up convention. A multi-node GLB opens a library of named parts. Select a part to work on it, or choose **Place all parts** to reconstruct the layout. Whole-room placement keeps the relative positions, assigns independent asset pins and expands the room footprint as needed.

Rooms with recognizable architectural parts open in a cutaway view. **View → Cutaway room from view** hides the ceiling and the near perimeter walls for the current angle. **Select → Show all** reveals the complete room. Combined floor and wall meshes stay intact. Under **Scene** properties, **Section** clips drawing and picking above a height you choose. Both controls affect editing visibility only. The saved room and Nexus retain its geometry.

The room opens in perspective. Studio draws a 0.5 m editing grid across horizontal surfaces at floor level. **View → Hide floor grid** hides these guides. **View → Perspective / Orthographic** or **Numpad 5** switches the projection. Picking, floor placement and gizmo dragging follow the active camera. Front and back show an X/Z grid. Left and right show a Y/Z grid. Place assets from an angled or top view where a pointer ray intersects the floor. Drag the magnifier, hand or orbit control below the compass to zoom, pan or orbit. The frame control fits the selection. Click an axis on the viewport compass to align the view. Click the centre axis again to look from the opposite side. **View** also contains named orthographic views. The Blender numpad bindings are **1** for front, **3** for right and **7** for top, with **Ctrl** for the opposite view. **F** frames the selected geometry.

In Object Mode, choose **View → Isolate selected object** or press **/** over the viewport to isolate and frame the selected object. You can orbit it, transform it or edit its mesh in place. Click **Room view** or press **/** again to restore the previous room camera and visibility. Selecting another Outliner object returns to the room.

The two sphere buttons at the right of the viewport header switch between studio lighting and flat material color. Flat color shows the authored face colors for paint inspection. For an imported architectural room, **View → Cutaway room from view** opens the near wall and reveals the benches behind it. Wall fittings and elevated equipment wholly inside the cut strip follow that wall. Open the Outliner filter and choose **Show hidden** to see the full assembly again. In Object Mode, **View → Hide cast shadows** switches off directional shadows while keeping studio lighting.

## Organize room objects

Open the funnel beside the Outliner search field. Choose **Visible only** or **Hidden only** to inspect those objects. Choose **All objects** to restore the full tree. **Show hidden** reveals all hidden objects in the room. Each object and collection has its own eye in the same column, just inside the scrollbar. In the Outliner filter, enable **Picking column**. Click the pointer beside a floor or wall to let viewport clicks pass through it. A crossed pointer marks this setting. You can still select the object by name in the Outliner. Click the crossed pointer to restore picking. **Save scene** records this choice.

Select an object and choose **Object → Move to collection** or press **M** with the viewport focused. The folder-arrow button beside the Outliner search field opens the same control. Choose **New collection…**, enter a name, and select **Move**. Choose an existing collection to add another object. **Original hierarchy** puts an object back under its imported assembly or at the scene root.

Use a collection’s disclosure arrow to fold its rows or its eye to hide or show the whole group in the viewport. Search for a collection name to find its members. **Undo** and **Redo** cover membership edits. **Save scene** persists the grouping with the object poses and pinned mesh revisions. Collection membership is independent of the physical assembly used by Nexus.

## Browse and edit reusable assets

Open **Add → Browse assets** or the **Assets** tab in Properties. The Asset Browser below the viewport shows native 3D previews. Search by name or category and drag a preview into the room. The status bar names the target and shows its height. The viewport draws the asset at the proposed pose with its footprint and support outline. Its materials remain visible while you position it. Release to place it or press **Esc** to cancel. **Close** restores the full viewport.

With viewport focus, press **Shift‑A** or choose **Add → Find and place**. Type an asset name and choose **Place** followed by its name. Move the pointer over the floor or a tabletop to preview the landing position and height. Click to place or press **Esc** to cancel. **Place in scene** in the asset inspector starts the same gesture for the selected catalog asset. An occupied spot or overhang leaves the placement active so you can choose another spot. The same search also opens editable Cube, Plane, Cylinder and UV sphere primitives.

To put a cube on a table, point at the top until its perimeter lights up. A red cube outline means its footprint extends past the edge. Move it inward and release. A surveyed tabletop preserves its named support for robotics tasks. Studio also recognizes a fixed imported worktop formed by two triangles covering a horizontal rectangle, including the lab island. A drop there preserves the cube’s height and shows **Mesh top** in the status bar. Over clear floor the status bar reads **Room floor**. An object covering the drop point blocks placement there. **Snap** in the viewport rounds the drop position to the 10 cm grid. **Undo** removes a placement. **File → Save scene** stores the poses in a new revision.

To change a reusable asset, select its preview, choose **Edit asset**, edit its polygons or face colors and choose **Save asset**. New placements use the new library revision. Existing scene objects keep their pinned revision. To edit one placed object, open its mesh from the Outliner or use **Object → Edit mesh**. **Save scene** records the room layout.

## Edit the geometry

Press **B**, click the dashed rectangle on the tool shelf or choose **Select → Box select**. Drag over the visible parts of the mesh and release. The current Vertex, Edge or Face mode determines what you select. Studio tests vertices, edge midpoints and tessellated face centres against the geometry in front. Shift-drag adds components and Ctrl-drag subtracts them. Escape cancels an open rectangle. Selection alone keeps the saved asset revision clean.

In the Outliner, expand a placed object to see its pinned geometry. Survey-built objects show a cube and a **colliders** child. Open it to work with the editable faces generated from the collision boxes. A polygon asset shows its mesh revision. **Done** closes either one after inspection.

When inspecting an existing mesh, click **Done** to return to Object Mode. After a change, use **Apply mesh** for the selected scene instance or **Save asset** for a library item. **Discard** abandons pending changes. Undoing back to the original mesh restores **Done**. Save the scene after applying a change to an instance.

The Edit Mode inspector identifies the mesh, its source revision and whether you are editing a placed instance, a library asset or a new mesh. **Tool** shows the active operation above the selection measurements. Collapse **Selection** to keep the selected component count in its header. **Mesh** shows the editable name, local dimensions and the selection's median. **Color** opens face materials. Returning to **Tool** restores the previous modeling operation. Long assets open broadside to expose their working surfaces. Edit Mode opens with the tool that matches its operation, so the shelf, **Tool** settings and the viewport handle agree. Leaving Edit Mode restores the Object Mode tool. Click a visible component to select it. Shift-click extends or toggles the selection. The number row keys **1**, **2** and **3** choose vertices, edges and faces. **A** selects all components of the current type. The Edit Mode shelf exposes **Extrude**, **Inset**, **Bevel**, **Draw** and **Loop cut**. Selecting a tool opens its settings and chooses the appropriate component type. Hold **Preview** beside the operation’s action to inspect the edited geometry. Release to restore the current mesh. The named action under **Tool** applies the operation as one undoable edit. **Median** under **Tool** and **Mesh** positions the selected vertices, edges or faces. X, Y and Z show the mean position of the unique selected vertices: **Local** in the mesh’s own coordinates and, for a placed object, **Global** in room coordinates. Typing a Global value moves the selection to that room position. The status bar counts the selected vertices and faces against the mesh and shows its triangle count. Drag an axis to preview the translation, or type an exact coordinate. Release or press **Enter** to apply one undoable edit. **Esc** restores the starting coordinate.

Drag a coloured handle to transform a selection. As in Blender, shortcuts act on the viewport under the pointer unless a text field is being edited, and **Ctrl/Cmd Z** undoes from anywhere in the editor. With the pointer over the viewport, **G**, **R** or **S** follows the pointer. Press **X**, **Y** or **Z** to constrain it, then click or press **Enter** to apply. Right-click or **Esc** cancels. Typing a signed value instead applies exactly that amount. **Esc** cancels before applying the value. For example, **G X -1.25 Enter** moves an object 1.25 m in negative X. **R Z 45 Enter** rotates it 45 degrees. **S Z 1.5 Enter** scales the selected geometry to 1.5 times its original height. The same quantities can be entered under **Tool**. Move takes metres, rotation takes degrees and scale takes a factor. Each operation remembers its own value while the mesh is open. Rotation starts at 15°, scale at 1× and a loop cut at the midpoint. The **Normal** axis uses the selection normal for direction; for Scale, **All** scales uniformly. The transform handle shows only the chosen axis: a single arrow for Move and Scale, a single ring for Rotate, and a cyan arrow along the selection normal for **Normal**. Scale with **All** keeps every handle. While **G**, **R** or **S** is constrained, a line through the pivot marks the axis. To move a selection freely, drag the selected component itself with **Move**, or press **G**.

In **Tool Settings**, drag the chevrons beside **Distance**, **Angle**, **Scale** or **Fraction** to preview an adjustment on the current selection. Hold **Shift** for finer increments or **Ctrl** for snapping. Release to commit once, or press **Esc** to restore both the original value and geometry. With an empty selection the drag sets the amount for the next operation. Click the number to enter an exact value.

**Components** shows the selected faces’ surface area in square metres, the combined length of selected edges in metres, or the local centre of selected vertices. The area uses the same triangles as the viewport, including for concave polygons.

| To do this | Select and apply |
| --- | --- |
| Extend a surface | Select one or more faces and use **Extrude region**. **E** repeats extrusion with the displayed axis and distance. Extrusion starts along the face normal. A fixed axis parallel to a side is refused with an explanation. |
| Add a border | Select faces and use **Inset faces** with a fraction between zero and one. |
| Add detail | **Subdivide** faces or edges. **Loop cut** follows the opposite edges around a quad strip from one selected edge. |
| Cut or remove an edge | **Split face** connects two non-neighbouring vertices on one face. **Dissolve edge** joins the two faces beside a shared edge. |
| Shape corners | **Bevel vertices** trims closed corners by a fraction below 0.5. |
| Close an opening | **Bridge edges** joins two open edges. **Fill boundary** closes a selected boundary loop. |
| Draw a new polygon | **Draw face**, choose a Z plane, then click corners in order. Clicking an existing visible vertex reuses it. **Finish face** closes the polygon. |
| Rebuild quads in a triangulated import | Select adjacent triangles in Face mode, then **Face → Tris to Quads** or **Alt‑J**. The command pairs coplanar triangles into convex quads, favoring square corners. It preserves creases, material boundaries and unpaired faces. Undo reverses the batch in one step. |
| Clean or style geometry | Merge selected vertices at their centre, delete components, duplicate faces, mirror across an axis, reverse normals or paint faces by hex colour. |

Alt-drag orbits, Shift-Alt-drag pans and the scroll wheel zooms. **Top view** gives a plan projection. **Frame** restores the fitted view. Use **Undo** and **Redo** to traverse the mesh history. Invalid operations leave the previous geometry available.

**Select → Select linked** or **Ctrl L** selects the entire connected piece containing the selected components. Coincident vertices on separate unwelded parts stay separate. **Select → Invert selection** or **Ctrl I** reverses the selection in the current component mode.

## Place and save

In Edit Mode, **Color** opens the face material controls. Choose a swatch or enter a six-digit hex colour, then press **Paint faces**. For a polished surface, lower **Roughness** toward 0. For a matte surface, raise it toward 1. Set **Metallic** to 0 for paint or plastic and 1 for bare metal. **Apply finish to selection** updates the selected faces together and supports Undo. Use studio lighting to inspect the finish or flat shading to inspect the colour.

**Apply mesh** saves an asset revision and pins the edited instance to it. **Discard** returns to the scene. GLB import and export preserve base colour, roughness and metallic factors. OBJ export preserves material colours. Assets saved by older versions open with a matte finish. Import their source GLB as a new asset to recover its original finishes.

As in Blender, **Move**, **Rotate** and **Scale** show the transform handle; **Select** picks and drags without one. In Object Mode, drag the body of an object with **Select** or **Move**. In a perspective or top view it moves across the floor plane. **Front** and **Right** views move it in X/Z and Y/Z. Drag the shaft or tip of a colored arrow to move along one axis, or a colored square between two arrows to move in that plane. While an arrow, scale square or rotation ring is being dragged, only that handle stays on screen, and a line through the pivot marks the axis for a move or resize, as in Blender. Hover over the square to highlight it and see which coordinate stays fixed. In Edit Mode the handle follows the tool's **Axis** setting instead, as described above. With **Scale**, drag a colored square along its axis to resize that local dimension, or drag the gold square for uniform scaling. The mesh keeps its bottom centre fixed. **Esc** cancels a drag and **Undo** restores a committed change. The magnet in the viewport header toggles snapping to 10 cm steps, for objects and for vertices, edges and faces in Edit Mode. Location, rotation, scale, size and median fields show X, Y and Z side by side. Narrowing the Properties panel stacks them vertically. Under **Object Properties → Transform**, drag an X, Y, Z or yaw value to preview the pose. Release to commit the gesture as one edit. Hold **Shift** for finer movement or **Ctrl** for stepped values. Click the number to type an exact value, then press **Enter**. **Esc** cancels a drag or typed edit. Under **Geometry → Size**, use the same controls to resize in local metres. Studio keeps the bottom centre fixed and creates a geometry revision for the selected instance. One **Undo** restores its previous dimensions and pin. **Rotation X** and **Y** tilt the mesh, and **Scale** resizes it about its bottom centre. Placed objects store only a yaw, so both apply to the instance geometry and the fields return to 0° and 1× after **Enter**. **Frame**, **Hide**, **Duplicate** and **Delete** sit in the Object Properties header. Expand **Placement** and use **Snap** to align the object with the floor or a measured placement surface. Click **Save scene** to keep the layout and its asset pins for a task.

## Nexus behavior

Fixed geometry uses its authored triangles. Movable geometry uses a convex collision hull, its declared mass, and the authored mesh for camera rendering. Concave movable assemblies need separate bodies for internal gaps to participate in physics. The room compiler treats parts of a fixed imported assembly as architectural geometry. The built-in floor supplies contact at grade, including beneath an imported floor slab. The original triangles remain visible. Pose and placement checks use metric bounds and fixed triangle surfaces.

## Makepad support

Upstream Makepad documents a GPU 3D renderer and a glTF example. [Makepad project](https://github.com/makepad/makepad#what-makepad-is)

Studio pins the OctoSense Makepad fork at `44d8220`. Its CAD example uploads edited indexed geometry and renders it in a native 3D viewport. Its libraries provide polygon topology and modeling operations, transactional scene edits and interactive transform gizmos. [CAD viewport](https://github.com/OctoSense-org/makepad/blob/44d8220f12acfa46157019267e119e0866dd6b05/examples/cad/src/main.rs#L1158), [mesh kernel](https://github.com/OctoSense-org/makepad/tree/44d8220f12acfa46157019267e119e0866dd6b05/libs/mesh_edit), [scene model](https://github.com/OctoSense-org/makepad/tree/44d8220f12acfa46157019267e119e0866dd6b05/libs/model), [gizmos](https://github.com/OctoSense-org/makepad/tree/44d8220f12acfa46157019267e119e0866dd6b05/libs/gizmo)

The fork’s CPU mesh kernel includes checked extrusion, inset, bevel, subdivision and UV tools. Its gizmo library supplies handle geometry, hit tests and drag transforms. Studio currently uses its own Z-up polygon document, edit operations and scene revision store. The fork’s mesh kernel uses metres and Y-up. Adopting its operations would require preserving stable selections, unit axes and saved asset revisions across that boundary. [Kernel conventions and operations](https://github.com/OctoSense-org/makepad/blob/44d8220f12acfa46157019267e119e0866dd6b05/libs/mesh_edit/README.md) · [Studio polygon document](../crates/dorobot-studio-core/src/survey/mesh.rs)

On macOS, all 63 Makepad mesh kernel tests and nine document, scene and selection tests passed on the pinned revision. A separate pointer test picked the X-axis handle of the fork’s gizmo, snapped a drag to 0.50 m, and verified both exact cancellation and commit. Run `cargo test --locked -p makepad-mesh-edit` in that checkout. For Studio, the native room exercise covered 50 independently editable objects and 53,144 triangles. Larger production scenes, UV editing inside Studio and Blender project interchange require separate qualification.

The modeling viewport uploads authored triangles to a native Makepad color and depth pass. Instances of an asset revision share its GPU geometry. Pan, orbit and zoom update the camera without rebuilding mesh buffers. Wire overlay, face and vertex selection, the visible-object outline, transforms and section clipping use the same Z-up metric geometry that Studio stores. Picking tests the triangles under the pointer. The viewport renders at its window resolution and display density. The separate task previews retain their portable image renderer. To test the studio-light shadow pass on a synthetic slab with a removable block, run `tools/check_modeling_shadows.py --studio "$STUDIO" --remote "$MAKEPAD_REMOTE" --session "$OUTPUT/shadows"`. The check measures both self-shadowing on the bare slab and the cast shadow outside the block’s silhouette.

## Repeat the checks

Use the Makepad revision pinned by Studio and set the variables below to the local executable paths. Each native check expects a new output directory. The full room check needs the AISLE Python environment, Nexus and a GLB with named components around a clear robot start.

```sh
cargo test --locked -p dorobot-studio-core --lib
cargo build --locked -p aisle-studio
python3 tools/check_mesh_editor.py --studio "$STUDIO" --remote "$MAKEPAD_REMOTE" \
  --backend offscreen --session "$OUTPUT/editor" --model "$ROOM_GLB" --bulk
"$AISLE_PYTHON" tools/check_mesh_contacts.py
"$AISLE_PYTHON" tools/check_mesh_room.py --studio "$STUDIO" --remote "$MAKEPAD_REMOTE" \
  --session "$OUTPUT/room" --model "$ROOM_GLB"
```

For the Asset Browser exercise, set `ROOM_STATE` to a saved Studio state directory and `ASSET_NAME` to a placed, colored mesh. The check copies the room, edits the library version, and verifies a drag placement and the original scene pins on disk.

To exercise the photo workflow with the workshop lab image, run the following against a fresh output directory. It checks corner correction, cancellation, shell placement, Undo and Redo, save and reopen, and editing the resulting wall.

```sh
python3 tools/check_photo_room.py --studio "$STUDIO" --remote "$MAKEPAD_REMOTE" \
  --session "$OUTPUT/photo-room" --photo "$LAB_PHOTO" --backend offscreen
```

```sh
python3 tools/check_modeling_assets.py --studio "$STUDIO" --remote "$MAKEPAD_REMOTE" \
  --state "$ROOM_STATE" --asset "$ASSET_NAME" --session "$OUTPUT/asset-browser"
```

For a DevHub capture, add `--devhub "$MAKEPAD_DEVHUB"` to the offscreen editor check. Set `MAKEPAD_HOME` for the configured master. The check records the instrumented process ID, window size and captured pixels alongside the edit and reopen receipts.

For the current Blender-style workspace score, measured deductions and visual evaluation procedure, see the [modeling workspace qualification](design/modeling/qualification.md).

## Historical functional acceptance

The original macOS functional acceptance run earned **96/100**. This rubric measures the editing and simulation workflows. Blender-style usability and visual design require a separate evaluation. The rubric gives four points to each of 25 checks. Creation and interchange, polygon editing, room placement and Nexus execution earned 20/20 each. Interaction and recovery earned 16/20. The remaining four points require an independent first-time operator to complete the exercise unaided.

The run imported 50 named parts containing 53,144 triangles. In native Nexus Metal, G1 completed a 0.100 rad standing shoulder reach under a bounded impact. Both feet carried load for all 2,000 scored steps. The wrist finished 6.3 mm from target against a 10 mm tolerance. A separate pair of drops produced final centre heights of 0.040 m through a shelf opening and 0.540 m on the shelf. A movable convex mesh also settled at 0.540 m. Makepad headless input and offscreen rendering exercised the editor, and DevHub inspected the running process and captured its pixels.

To recompute the project score, run the editor check in both headless and offscreen modes. Include the multi-node model in both runs and enable DevHub capture for the offscreen run. Save the output of the workspace tests and contact check, then run the scorer.

```sh
python3 tools/score_mesh_editor.py --headless "$OUTPUT/headless" --offscreen "$OUTPUT/offscreen" \
  --room "$OUTPUT/room" --workspace-log "$OUTPUT/workspace-tests.log" \
  --contacts-log "$OUTPUT/contacts.log" --out "$OUTPUT/score.json"
```
