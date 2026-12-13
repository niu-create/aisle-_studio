# Modeling workspace qualification

The reference is the Blender Layout workspace and its default keymap. The supplied design target adapts this to a robotics scene. Evaluate the running Object Mode and Edit Mode at desktop size. Capture a room with multiple independently selectable assets and an isolated mesh containing selected components. Keep tool tests and visual judgments separate.

| Category | Points | Evidence to inspect |
| --- | ---: | --- |
| Visual hierarchy | 10 | An uninterrupted dark modeling workspace, compact header, narrow tool shelf, dominant 3D view and a thin status bar. |
| Viewport legibility | 10 | The geometry fills a useful part of the view. The floor grid is subordinate. Visible selection, axes and transform handles stand apart from the mesh. |
| Outliner | 10 | Scene collection hierarchy, recognizable object and visibility icons, readable names and a single legible active row synchronized to the viewport. |
| Properties and edit tools | 10 | Visually distinct sections, aligned numeric inputs with axes and units, coherent density and legible components in both object and mesh modes. |
| Workspace and navigation | 20 | Four points each for middle-drag orbit, Shift-middle-drag pan, wheel zoom, frame selection, and Tab/T/N mode and region shortcuts. Verify camera changes with rendered output. |
| Scene editing | 15 | Three points each for adding or importing objects, selecting and hiding via the Outliner, viewport translation, rotation, and scaling with independent instance identity. |
| Mesh editing | 15 | Three points each for depth-aware component picking, selection modes, face extrusion, a second topology edit, and undo/redo. |
| Recovery and runtime | 10 | Five points each for exact scene/asset save and reopen, and opening authored geometry through the real AISLE/Nexus backend. |

The visual categories require a separate review of actual screenshots against the reference. Award full visual credit only for an observable match. Each material defect costs at least two points in its category. For interaction categories award points only for demonstrated behavior. Record all deductions. A numerical result is meaningful only for the reviewed build and captured scene.

**Acceptance.** A build passes modeling qualification when it earns **60/60** interaction points and achieves **≥ 95/100** overall (**≥ 35/40** across the four visual categories) in an independent visual review of the release build's full Retina frames and lossless close-ups.

**Separate Blender benchmark.** Side-by-side comparison against stock Blender 4.5.17 showing the same room is retained as an informative calibration benchmark, **not** as a substitute for the 95/100 acceptance requirement. Build one review packet for Studio and one for Blender with `tools/make_review_packet.py`: both full Retina frames plus lossless crops of the viewport around the selection, the right-hand column and the header, cut by the same procedure. Give each reviewer the [review brief](visual-review-brief.md) with each packet without showing earlier scores. The [calibration](#independent-review-and-calibration-1-december-2026) below records both the comparative Blender benchmark and the current gap against 95/100.

[Blender viewport](https://docs.blender.org/manual/en/latest/editors/3dview/introduction.html) · [Blender shortcuts](https://docs.blender.org/manual/en/latest/interface/keymap/blender_default.html) · [Studio design target](workspace-target.jpg)

## Measured on macOS, 30 November 2026

Build 47 scored **94/100** on native Retina frames on the 50-part laboratory. The editing and runtime exercises earned 60/60. The automated screenshot review awarded 8 for hierarchy, 9 for the viewport, 9 for the Outliner and 8 for Properties. The 1280 × 800 offscreen run scored 92/100. The pass threshold is 95.

The native reviewer cited crowding near the top of Properties and the relative prominence of the Components section. Earlier native runs scored 92 and 94 on almost identical frames. Only six of 4,096,000 Edit Mode pixels differed, each by one RGB level. Object Mode and both detail strips were identical. Both runs used the same model snapshot, prompt and rubric. A first-time operator usability review is outstanding.

The native and offscreen input exercises dragged a position field, resized a dimension, cancelled a live preview and undid each committed gesture. They also orbited, panned and zoomed with the on-screen camera controls. A separate synthetic top view compared a bare slab and the same slab with a block. Enabling shadows changed 4 of 463,331 measured pixels on the bare slab and darkened 2,716 pixels outside the block silhouette with the block present. Differences used a 12-level luminance threshold and excluded a three-pixel band around the silhouette.

On the same executable, the Asset Browser exercise recolored 2,244 faces of the right front island and saved library revision 2. It then dragged the revised asset onto the floor. The saved laboratory contained 51 instances, preserving every original placement and revision pin. The native desktop and offscreen runs each passed this exercise using separate copies of the room. The navigation exercise also opened the selected instance’s pinned geometry from the Outliner and verified both camera projections. These checks add coverage without changing the scoring weights.

The input checks also exercised F3 command search in both modes and precise component translation. The Edit Mode inspector separates Tool, Mesh and Color. Native input selected Rotate, opened the mesh dimensions, switched to face materials and returned to Rotate. Dragging the selected face’s local X coordinate changed 45,241 viewport pixels by at least 12 luminance levels. One Undo restored every pixel of the measured viewport region. In a separate check two benches were placed in a named Outliner collection, hidden and restored together, saved and reopened. Nexus compiled identical specifications for all 55 physical bodies before and after grouping.

Object Mode can isolate a placed object while preserving its world-space transform. The tests hid the isolated bench to check the empty view, orbited it and restored the room camera. The restored view passed the original camera and visibility comparison. A separate input run moved an isolated bench 0.125 m, exited Local View through the Outliner and verified both the move and its Undo in room coordinates.

The inspector arranges X, Y and Z side by side and stacks them when narrowed. Move distance, rotation angle, scale factor and loop-cut fraction retain independent values. Holding the preview eye for an inset changed 11,150 viewport pixels by at least 12 luminance levels. Releasing the button restored every measured pixel. Committing the inset reproduced its preview pixel for pixel. The compact shelf retains tool names and expands to a horizontal icon-and-name layout.

Dragging the inset parameter with Shift changed 13,230 viewport pixels. Snapping to 0.3 produced a selected face area of 0.1225 m² from an initial 0.2500 m². Release reproduced the preview exactly. Escape and Undo each restored the original pixels. The same Makepad input sequence passed headless and offscreen. The Outliner check used the outer edge of the assembly eye while the scrollbar was present, counted all 50 objects as hidden, revealed them through the collection header and restored the cutaway.

The same visual reviewer inspected stock Blender 4.5.17 LTS showing the same imported room in Object and Edit Mode. It awarded 32/40 across the four visual categories. This comparison used the original design reference, rubric, model, and generation settings. The Studio interaction tests apply only to Studio.

The Studio debug executable had SHA-256 `f71ff8b053bc2a83ecb1294402b83b6eaeb9734e0b8d36d6c1f410b55e2986a7`. The reviewer was Qwen3-VL-8B-Instruct-4bit at snapshot `defcdea7cc7a4b0858fea563cbbce171d328e457`. The same build loaded 53,144 authored triangles into Nexus on Metal. G1 completed its standing reach with both feet loaded for 2,000 of 2,000 steps.

## Direct manipulation follow-up

The next build makes Select drag the object body and provides separate local X, Y and Z resize handles. Headless input moved the selected object, scaled its X dimension by 1.5, verified the other dimensions and undid both operations. A separate offscreen Metal input run dragged the front island in the 50-object room and verified its restored pose after Undo. Across 20 pointer moves at 1280 × 800, command round-trip to the next completed frame was 34.0 ms median and 39.7 ms at the 95th percentile. These timings include the remote command and UI instrumentation. These timings describe the development build used for the original body drag test.

### Saved click-through and room picking

Build 50 scored **92/100** on native Retina frames from the 50-object laboratory. Hierarchy earned 8, viewport 9, Outliner 8 and Properties 7. The functional exercises earned 60/60. The separate offscreen review also scored 92/100. The native reviewer identified the crowded Move inspector, tool icon clarity and the separation between the hidden count and the visibility controls. Build 49 scored 93/100. The required score remains 95.

The Outliner pointer control lets a viewport click pass through a visible object. `tools/check_modeling_selection.py` clicked an island, enabled click-through and clicked the same pixel to select the floor behind it. Undo and Redo restored each picking behavior. The test saved both restrictions, opened a fresh process, restored normal picking and verified that every original scene instance matched the original serialized record.

Screening the projected mesh bounds preserved the selected object at all 495 measured pointer locations across room views and cut heights. Median CPU picking time fell from 12.12 ms to 0.46 ms and the 95th percentile fell from 12.53 ms to 2.93 ms on the same machine in a debug build. An independent instrumented drag with 20 pointer moves measured 33.34 ms median and 35.66 ms at the 95th percentile from remote command to presented frame. Undo restored the original bench pose.

### Tool settings and Outliner filters

Build 52 scored **93/100** on native Retina frames, including 60/60 functional points. The Move settings precede the collapsible selection measurements, the Preview control has a visible label, and F3 opens command search with focus in either the viewport or inspector. Native and offscreen input exercised the selection disclosure before opening search.

Build 53 scored **94/100** on native Retina frames and **92/100** offscreen. Its native visual score comprised 8 for hierarchy, 9 for the viewport, 9 for the Outliner and 8 for Properties. The Outliner filter selected hidden objects and visible objects in the 50-instance room and restored the complete tree. The optional picking column preserved click-through across reopening. A restricted object always displays its crossed pointer. Both shelf widths retain accessible tool names.

With the UX reporter disabled, 20 instrumented pointer moves on the 2560 × 1600 hidden desktop window measured 226 ms median and 236 ms at the 95th percentile from command to completed frame. The same window took 200 ms median for hover events. The bench moved and Undo restored the original viewport crop exactly. The framework trace measured median CPU input, draw and build times of 2.84, 3.01 and 1.21 ms respectively. These measurements include background-window pacing and remote input. Foreground pointer-to-display latency has not been measured.

Build 54 scored **94/100** in both the native Retina and offscreen reviews. Each awarded 8 for hierarchy, 9 for viewport, 9 for Outliner and 8 for Properties, plus 60/60 for the demonstrated editing and runtime behavior. The search control now sits beside the viewport menus. Export, Discard and Apply mesh form a separate document action group. Native input checked control bounds on both rows at 1024, 1280 and 1440 logical pixels. The native review still described partial occlusion of Apply mesh. On the 2560 × 1600 Edit Mode capture, OCR located the full Discard label at x = 2187–2291 and Apply mesh at x = 2340–2512. The numerical evaluation remains one point below the threshold.

On the same executable, the reference Nano controller picked the bound cube from a pair and released it onto the selected table in native Nexus. Its wheels remained supported for 11,266 of 11,266 simulation ticks, with zero measured joint-limit excursion. The native Studio test also renamed and deleted the bound object and restored the original revision. G1 completed a standing reach in the 50-part imported laboratory with both feet loaded for all 2,000 ticks.

### Photo reconstruction and mesh selection

Build 56 scored **93/100 on native Retina** and **94/100 offscreen**, including 60/60 functional points in both. The frozen native review awarded 8 for hierarchy, 9 for viewport, 8 for Outliner and 8 for Properties. It identified small shelf and tree icons and crowded tool settings. The 95-point threshold remains open. At 1024, 1280 and 1440 logical pixels, the modified-mesh header exposed Apply and Discard. Undo restored Done, and closing the clean mesh preserved the original revision.

The native photo workflow used a 478 × 360 JPEG, four rear-wall points and a supplied 10 × 14.5 × 3.3 m room size. Studio placed four editable objects and saved the original photo association. The rear wall contained 3,648 faces and 1,223 sampled colours. Separate offscreen and headless exercises rejected an invalid outline, cancelled a draft, undid and redid the full shell, and reopened the saved wall in Edit Mode. In the furnished room, all ten scene objects loaded as 31 environment bodies in Nexus on Metal. G1 maintained foot contact on both feet for all 2,000 steps. The two cube bases settled within 0.002 m of the floor and the 0.90 m worktop respectively.

Build 57 scored **94/100 on native Retina** and **92/100 offscreen**, with 60/60 behavioral points in both. The native scores were 8 for hierarchy, 9 for viewport, 9 for Outliner and 8 for Properties. A native rectangle on the photograph-derived rear wall selected 88 of 3,648 faces. The same gesture selected 88 in offscreen and headless runs. The cube exercise selected four visible vertices in a top view, removed two with Ctrl, added them with Shift and preserved them after Escape. Opening a surveyed chair's collider geometry through its Outliner child exposed eight vertices and six faces. Closing the mesh preserved the saved scene digest.

### Desktop navigation and text fit

The Studio workflow runs from Robot through Scene, Task and Run to Evidence. Task has three independent views for controller preparation, scene binding and the skill library. Scene's File menu contains the room library, photo reconstruction, model import and scene save. In mesh edit mode it offers mesh export. On compact windows the View menu also exposes isolation, grid snapping, wireframes and lighting.

The layout check opens each page with native Makepad input, visits its secondary views and repeats at widths of 800, 900, 1024, 1280 and 1440 logical pixels. It compares the painted glyph bounds of visible buttons with their control and clipping rectangles. The scene exercise names a mesh with 88 characters, enters Edit Mode and checks that its viewport readout leaves room for the orientation compass. The full name remains available in the inspector. Run `tools/check_workspace_layout.py --studio STUDIO --remote REMOTE --session NEW_DIRECTORY` to reproduce the captures.

Build 67 passed 1,311 button-label measurements across 100 view and window-size combinations. All 18 mesh tools also passed 171 label checks at 800 × 640. The earlier compact capture clipped Local view, Retry trial and Export. The revised layout makes those commands available through the View menu, trial history and File menu respectively. The frozen modeling review scored **94/100 on native Retina** and **92/100 offscreen**. Both runs earned 60/60 for behavior. The 95-point target remains open.

### Room authoring and open menus

Build 82 scored **94/100 on native Retina** and **92/100 offscreen** on the same 50-object lab. Both runs earned 60/60 functional points. The Retina reviewer awarded 8 for hierarchy, 9 for viewport, 9 for Outliner and 8 for Properties. The 95-point target remains open.

Across 100 page and window-size combinations, all 1,298 measured button labels fit. With an unsaved mesh at 800 × 640, another 174 labels fit across all 18 tool settings. The navigation test also checked the complete header bounds with pending edits at 800, 900, 1024, 1200, 1280 and 1440 pixels. This caught Discard and shading controls that could otherwise extend past the window even when their labels fit their buttons.

The open File menu previously cut off the import and photo commands at 150 pixels. Makepad now measures the open menu against its items. A separate native capture test reads 38 command and shortcut strings across 12 open menus. It covers both screen widths, Object and Edit modes, and scrolls the View menu. Reproduce it with `tools/check_modeling_menus.py --studio STUDIO --remote REMOTE --session NEW_DIRECTORY` and a local Tesseract executable.

The right-click exercise adds a cube, duplicates the selected object by keyboard, undoes the duplicate, and chooses Inset faces through pointer hover and Enter. It also checks the actual ink bounds of a long object name, the lower-right viewport boundary and dismissal with Escape or an outside click. Run `tools/check_modeling_context.py` against a fresh test directory. The imported-lab exercise confirms that the cutaway hides the near wall cabinet and its equipment while preserving the front island, opposite cabinets and floor. Revealing the assembly restores the complete room.

### Tabletop placement and compact controls

Build 85 scored **94/100 on native Retina** and **92/100 offscreen** on the 50-object laboratory. Both earned 60/60 functional points. The native reviewer scored hierarchy 8, viewport 9, Outliner 9 and Properties 8. It cited toolbar icon clarity and the prominence of the Local transform section. All 1,298 measured page button labels and 174 compact mesh-tool labels fit. Open-menu OCR read 38 commands in 12 captures.

The placement test dragged two cubes to different points on a rotated coffee table, then dropped a third on the floor. It repeated the exercise with the imported Left front island mesh. The saved cube bottoms were 0.5743 m high on the surveyed table, 0.9000 m on the island and 0 m on the floor. The fixtures ran through native Metal and offscreen Studio. They exercised an overhang, Escape, release outside the viewport, Undo, Redo and save/reopen. Nexus then advanced each saved scene under gravity for 240 steps of 5 ms. The greatest cube-centre displacement was under 0.002 mm.

### Viewport controls, planar movement and occupied surfaces

Build 92 scored **94/100 on native Retina** and **92/100 offscreen** on the same lab and rubric. Both earned 60/60 functional points. The native visual scores were 8 for hierarchy, 9 for viewport, 9 for Outliner and 8 for Properties. The reviewer cited toolbar icon ambiguity and crowding in Tool Settings. It also flagged the Done button. A separate OCR check on the full native screenshots read “Done”, “Location”, “Rotation”, “Size” and “Scene Collection” in their respective regions. The 95-point acceptance target remains open.

Across 100 page and window-size combinations, all 1,311 measured button labels fit. An additional 173 button labels fit across 18 compact mesh tool panels with pending edits. OCR read 38 commands or shortcuts in 12 open menus. In Object and Edit modes, the command strip stays with the viewport. File, scene selection, mode and document actions occupy the window header.

Using Makepad pointer input, the test moved a scene instance in Front and Right views and verified that each drag preserved its depth coordinate. A face moved in XY using its plane handle, preserving Z. Undo restored each starting state. The Geometry section opened the selected instance's pinned mesh and returned to that object. All 100 core tests passed.

On both render backends, dragging a second cube through an occupied spot left the scene unchanged. Two cubes could be placed side by side on the same support and a third on clear floor. Tests covered both a rotated coffee table and the imported lab island. Nexus stepped all four saved scenes under gravity for 1.2 seconds. The maximum observed cube-centre displacement was under 0.002 mm.

Build 93 places Done, Apply mesh and Discard beside the mode selector and ends the tool shelf at its last control. A middle-button drag begun below the shelf orbited the room on both native Retina and offscreen Makepad. With pending edits, the header test verified the completion controls alongside the mode selector at six widths from 800 to 1440 logical pixels. The 1,311 page button-label checks, 173 compact mesh-tool label checks and 100 core tests passed again. The unchanged rubric scored **94/100 native** and **92/100 offscreen**. The native reviewer still called out the distinction between toolbar icons and the prominence of Local transform. The 95-point target remains open.

### Imported topology and interactive asset placement

Build 100 scored **94/100 on native Retina** and **92/100 offscreen**. Both earned 60/60 on the interaction checks. On the native captures, the fixed visual reviewer awarded 8/10 for hierarchy, 9/10 for the viewport, 9/10 for the Outliner and 8/10 for Properties. It cited toolbar icon ambiguity and the prominence of Local transform. It also reported a partially obscured Edit mesh label. OCR on the full-resolution inspector read both “Edit mesh” and “v1 · 2244 faces”, and clicking the face count opened the selected mesh. The 95-point target remains open.

The native and offscreen runs each opened the left front island in the 50-object laboratory and used **Face → Tris to Quads**. After saving and reopening, the new revision contained 1,122 quads from 2,244 triangles. All 1,200 vertex positions, six material groups and the original asset file were preserved. The other 49 instances retained their original asset revisions and placements. Undo and Redo restored the original and converted topology respectively.

**Shift‑A** opened asset search. Selecting a saved asset displayed its geometry at the pointer on the desk or floor. In the native capture, the edited island preview changed 28,382 interior pixels and Escape restored the measured viewport region exactly. Placement tests covered a blocked position, a tabletop overhang, placing two cubes on a support and one on the floor, Undo, Redo, save and reopen. The largest measured drift across the four Nexus runs was 0.0011 mm after 240 physics steps. Selecting a table behind a cube produced zero orange contour pixels around the cube. Selecting the cube produced 366 on Retina and 89 offscreen.

Across 100 page and window-size combinations, all 1,313 measured button labels fit. In the 19 compact tool panels with pending mesh edits, another 182 labels fit. OCR read 54 command or shortcut entries across 15 open menus. All 102 core unit tests passed. Both simulated robot checks passed through the SPEC bridge, including Nano’s table transfer and G1’s standing reach.

### Independent review and calibration, 1 December 2026

The fixed reviewer above returned 34/40 for every build from 85 onwards, including captures with materially different layouts. Two independent multimodal reviewers were therefore given the same four categories, the design target and fresh Retina offscreen captures, with no previous scores. Stock Blender 4.5.17 showing the same laboratory was reviewed with the identical brief as a calibration point.

| Captures | Reviewer A | Reviewer B | Fixed reviewer |
| --- | ---: | ---: | ---: |
| Stock Blender 4.5.17 | 12 | 16 | 32 |
| Build 100 with the interaction fixes | 22 | 23 | 34 |
| Re-imported quads, Outliner collections, outline and handle changes | 22 | 23 | 34 |
| Full Transform, denser Outliner and floor start decal | 26 | 23 | 34 |
| Same, with lower viewport navigation buttons | 26 | 23 | not run |
| One header row, interface about 15% smaller, crisp Edit Mode edges, handle limited to the tool's axis, Median position, labelled property tabs | 30 | 23 | not run |

The independent reviewers ranked this workspace well above stock Blender on the comparative benchmark (30 vs 12 and 23 vs 16), combining with the 60/60 interaction score to 86.5/100 (Blender 74/100 on the same basis). However, neither reviewer awarded ≥ 35/40, so **the 95/100 acceptance target remained open**. The subsequent build differed from the reviewed captures only in a wider document name in the Edit Mode header.

The later builds also make vertex dots round and visible in every Edit Mode selection mode, darken the floor under the furniture, draw the plane handles as outlines until hovered, give the Outliner the height Properties does not use, and show rotation to two decimals and scale to three.

Full frames are reduced before a reviewer sees them, which hides one-point lines. The final build and stock Blender were therefore reviewed again with lossless close-ups of the viewport, the right-hand column and the header, by three reviewers each:

| Close-up review (each /40) | Reviewer A1 | Reviewer A2 | Reviewer B | Mean | With 60/60 interaction | Status vs 95/100 target |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| Stock Blender 4.5.17 (separate benchmark) | 12 | 12 | 16 | 13.3 | 73.3/100 | Reference benchmark |
| Recorded build (pre-`7bdf155`) | 28 | 28 | 23 | 26.3 | **86.3/100** | **Open (-8.7 pts)** |

Every reviewer scored Studio above stock Blender on the comparative benchmark (26.3/40 vs 13.3/40), confirming strong relative legibility, **but 86.3/100 remains below the 95/100 release acceptance bar** (the close-ups did not raise either score; reviewers inspecting thin lines also caught smaller defects, and Reviewer B scored 23 across builds).

The close-up reviewers' most repeated requests were one active tool shown consistently in the shelf, Tool Settings and the viewport; the snapping control kept in the Edit Mode header; vertex and triangle counts in the status bar; and a Global Median. Follow-up commits (`7bdf155`, `5fa60c0`, and subsequent editor fixes) addressed those UI requests plus Edit Mode rotation axis parity, Object Mode X/Y pointer-following rotation, and room-bounded `Place at centre` clearance. Those later builds were verified with automated interaction checks and **have not yet received a new independent visual score; the 95/100 UX target remains open until a fresh release build is independently re-scored at ≥ 95/100**.

A separate task suite exercises 25 Blender conventions headlessly on the 50-object laboratory: pointer-following G, R and S in both modes, axis constraints, cancellation, typed values, undo from the side panel, text-field focus, extrusion along the face normal, scaling on the floor and placing new objects clear of the robot start. Build 100 passed 8 of 25, with some later failures following from the first; the current build passes 25 of 25.

## Reproduce an evaluation

Run `tools/check_modeling_quads.py --studio STUDIO --remote REMOTE --state ROOM_STATE --object "Left front island" --session NEW_DIRECTORY --backend native` to inspect a saved polygon revision. Run `tools/check_modeling_outline.py --studio STUDIO --remote REMOTE --session NEW_DIRECTORY --backend native` with a different empty session directory to measure the table and cube contours. Both checks also accept `--backend offscreen`.

Run `tools/check_modeling_placement.py --studio STUDIO --remote REMOTE --session NEW_DIRECTORY --backend offscreen` to repeat the surveyed table exercise. Supply `--mesh-state STATE_DIRECTORY` to use a copy of the imported lab island. Use `--nexus` with the AISLE/Nexus Python runtime to measure cube drift after reopening the saved scene.

Run `tools/check_modeling_navigation.py` with the room state, selected object name, Studio binary and Makepad remote executable. Choose `--backend offscreen` for an isolated render or `--backend native` for a real desktop window. Run the mesh editor and Nexus room checks in the [editor guide](../../mesh-editor.md) against the same build.

Use `tools/review_modeling_ux.py` with the Object Mode and Edit Mode screenshots, the local model snapshot and an output path. The optional `--details` argument takes the navigation run’s `ui.json` and adds lossless strips of both tool shelves and sidebars. Record the full-frame and detail-assisted judgments separately. Both use the same four visual categories.

For acceptance, run `tools/check_modeling_navigation.py` with `--backend offscreen` and `MAKEPAD_WINDOW=1280x800@2` to capture `object.png` and `edit.png`. Run `tools/make_review_packet.py OBJECT EDIT PACKET_DIR` for Studio, give a copy of [the review brief](visual-review-brief.md) (with `TARGET` and `DIR` substituted) to three independent multimodal reviewers with no earlier scores, and evaluate the release against **≥ 95/100** (60/60 interaction + ≥ 35/40 visual). For the separate comparative benchmark, also run `blender --factory-startup --python tools/capture_blender_reference.py -- ROOM.glb OUT_DIR` with Blender 4.5 on the same room, generate its review packet, and record all six JSON results side by side.

Combine the visual result with recorded native behavior, including an isolated duplicate scaled by a measured factor, using `tools/score_modeling_workspace.py --navigation NAV_DIR --editing EDIT_DIR --nexus NEXUS_DIR --visual REVIEW_JSON --out SCORE_JSON`. The scorer checks the screenshot hashes and gives each missing interaction zero credit.

<details>
<summary>ImageGen design reference prompt</summary>

Desktop UX design reference for AISLE Studio, a precise Blender-style 3D room and mesh authoring workspace at 1440x900. Full bleed application screenshot, dark graphite chrome and compact legible typography. A single slim top project header shows AISLE Studio, Test Room, Scene and compact Object Mode. The dominant 75% left viewport shows an open cutaway scientific laboratory with white counters, floor grid, one bench outlined orange with XYZ arrows, small camera orientation axes top right. A narrow icon tool shelf at the left edge. The right column is split into a hierarchical scene Outliner with mesh and eye icons above an Object Properties inspector with an aligned table of X Y Z transforms below. A thin bottom shortcut/status bar. Use Blender proportions and information hierarchy, compatible with a native robotics workbench. No timeline for this still scene, no marketing, no laptop frame, no logo imitation.

</details>
