# Visual usability review: AISLE Studio modeling workspace

You are reviewing a desktop 3D room and mesh editor for robotics (AISLE Studio). Users are robotics engineers who
also know Blender. Judge only what is visible in the screenshots. Do not give credit for intentions or for features
you cannot see. Be strict: a score of 10 means you could not name a material defect in that category.

## Images (read all nine with your image-viewing tool)

1. Design target (Blender-inspired reference): `TARGET`
2. Object Mode screenshot of the running app (2560x1600, Retina): `DIR/object.png`
3. Edit Mode screenshot of the running app, one face selected on a lab bench: `DIR/edit.png`

Images 2 and 3 are reduced when you view them, so thin lines and small text can disappear. The following
images are lossless crops at full resolution, cut from images 2 and 3 by the same fixed procedure. Use them to
judge edges, vertices, handles, icons and text before you name a defect, and do not report as missing anything
these crops show.

4. Object Mode viewport around the selection: `DIR/object-viewport.png`
5. Edit Mode viewport around the selected face: `DIR/edit-viewport.png`
6. Object Mode right-hand column (Outliner and Properties): `DIR/object-panel.png`
7. Edit Mode right-hand column: `DIR/edit-panel.png`
8. Object Mode header, left half above right half: `DIR/object-header.png`
9. Edit Mode header, left half above right half: `DIR/edit-header.png`

## Score four categories, 0 to 10 each

- **Hierarchy**: uninterrupted dark workspace, compact header, narrow tool shelf, dominant 3D viewport, thin status bar.
- **Viewport**: scene fills a useful area, grid is subordinate, selected versus unselected geometry is clear, transform
  handles and orientation axes are legible and unambiguous. In Edit Mode, mesh topology and the selected component
  must read clearly.
- **Outliner**: visible collection hierarchy, recognizable object and visibility icons, readable names, one clear active
  row matching the viewport.
- **Properties**: distinct compact sections, aligned numeric fields with clear axes and units, edit tools and component
  feedback legible in context, and the information a user needs (for an object: location, rotation, scale or size).

Deduct at least 2 points per material defect in a category. Compare against the design target and against what a
Blender user expects, but this is a robotics tool: judge clarity and usefulness, not pixel-identical Blender cloning.

## Output

Reply with only this JSON (no prose before or after):

```json
{"hierarchy": {"score": 0, "defects": ["..."]},
 "viewport": {"score": 0, "defects": ["..."]},
 "outliner": {"score": 0, "defects": ["..."]},
 "properties": {"score": 0, "defects": ["..."]},
 "top_fixes": ["the 5 changes that would most improve usability, most important first"]}
```
