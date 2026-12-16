use super::*;
use dorobot_studio_core::survey::{
    asset::{Dimension, Origin, Unit},
    mesh::{Element, Mesh, Mode, Selection, SurfaceFinish, Tessellation, Tool, export_mesh, import_mesh},
};
use dorobot_studio_plugin::makepad_platform::file_dialogs::{FileDialog, FileDialogAction};
use std::path::Path;

#[derive(Clone)]
pub(super) struct State {
    pub mesh: Mesh,
    pub selection: Selection,
}
#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum MeshInspector {
    Tool,
    Data,
    Material,
}
impl MeshInspector {
    pub(super) fn title(self) -> &'static str {
        match self {
            Self::Tool => "Tool Settings",
            Self::Data => "Mesh Data Properties",
            Self::Material => "Material Properties",
        }
    }
}
pub(super) struct Draft {
    pub state: State,
    pub mode: Mode,
    pub tess: Tessellation,
    pub camera: Camera,
    undo: Vec<State>,
    redo: Vec<State>,
    source: Asset,
    instance: Option<String>,
    library_edit: bool,
    pub(super) inspector: MeshInspector,
    last_model_tool: usize,
    operation: usize,
    amounts: [String; MESH_TOOLS.len()],
    /// The constraint axis each tool last used: X, Y, Z, or 3 for Normal/All.
    axes: [usize; MESH_TOOLS.len()],
    amount_drag: Option<AmountDrag>,
    pub(super) box_select: Option<BoxSelect>,
    center_open: bool,
    selection_open: bool,
    parts: Vec<(String, Mesh)>,
    part: usize,
    dirty: bool,
    slide: Option<Slide>,
    pub(super) sketch: Option<Vec<(Option<usize>, [f64; 3])>>,
}
struct AmountDrag {
    start_x: f64,
    initial: f64,
    original: String,
    moved: bool,
}
#[derive(Clone, Copy)]
pub(super) enum BoxSelect {
    Armed,
    Drag { start: [f64; 2], add: bool, subtract: bool },
}
pub(super) struct NumericTransform {
    tool: ActiveTool,
    axis: Option<usize>,
    value: String,
}
impl NumericTransform {
    fn parameters(&self) -> Result<(Tool, usize, f64), String> {
        let amount: f64 = self
            .value
            .parse()
            .ok()
            .filter(|v: &f64| v.is_finite())
            .ok_or("Enter a finite transform value")?;
        let axis = match (self.axis, self.tool) {
            (Some(axis), _) => axis,
            (None, ActiveTool::Scale) => 3,
            _ => return Err("Choose a transform axis with X, Y or Z".into()),
        };
        let tool = match self.tool {
            ActiveTool::Move => Tool::Move,
            ActiveTool::Rotate => Tool::Rotate,
            ActiveTool::Scale => Tool::Scale,
            _ => return Err("Choose a transform tool".into()),
        };
        Ok((tool, axis, amount))
    }
    fn name(&self) -> &'static str {
        match self.tool {
            ActiveTool::Rotate => "Rotate",
            ActiveTool::Scale => "Scale",
            _ => "Move",
        }
    }
    fn prompt(&self) -> String {
        let axis = self.axis.map_or(
            if self.tool == ActiveTool::Scale {
                "uniform"
            } else {
                "choose X/Y/Z"
            },
            |a| ["X", "Y", "Z"][a],
        );
        let unit = match self.tool {
            ActiveTool::Rotate => "°",
            ActiveTool::Scale => "×",
            _ => "m",
        };
        if self.value.is_empty() {
            format!(
                "{} · {} · move the pointer or type a value · Click or Enter applies · Esc cancels",
                self.name(),
                axis
            )
        } else {
            format!(
                "{} · {} · {} {} · Enter to apply · Esc cancels",
                self.name(),
                axis,
                self.value,
                unit
            )
        }
    }
}

struct Slide {
    start: [f64; 2],
    before: State,
    tool: usize,
    axis: usize,
    plane: Option<usize>,
    /// Started by G, R or S: follows the pointer until a click or Enter confirms it.
    modal: bool,
}
impl State {
    fn pivot(&self) -> Option<[f64; 3]> {
        let ids = self.mesh.selected_vertices(&self.selection);
        if ids.is_empty() {
            return None;
        }
        let mut p = [0.; 3];
        for &i in &ids {
            for (k, v) in p.iter_mut().enumerate() {
                *v += self.mesh.vertices[i][k];
            }
        }
        Some(p.map(|v| v / ids.len() as f64))
    }
}
pub(super) const MESH_TOOLS: [&str; 19] = [
    "Move",
    "Rotate",
    "Scale",
    "Extrude region",
    "Inset faces",
    "Subdivide",
    "Duplicate faces",
    "Delete selection",
    "Merge at centre",
    "Fill boundary",
    "Reverse normals",
    "Paint faces",
    "Dissolve edge",
    "Loop cut",
    "Split face",
    "Bevel vertices",
    "Mirror",
    "Bridge edges",
    "Tris to Quads",
];

impl Draft {
    pub(super) fn edits_instance(&self, id: &str) -> bool {
        self.instance.as_deref() == Some(id)
    }

    fn set_operation(&mut self, cx: &mut Cx, amount: TextInputRef, axis: SegmentedControlRef, index: usize) {
        if self.operation != index {
            self.amounts[self.operation] = amount.text();
            if let Some(control) = axis.borrow() {
                self.axes[self.operation] = control.selected;
            }
            self.operation = index;
            amount.set_text(cx, &self.amounts[index]);
            axis.set_selected(cx, self.axes[index]);
        }
        if index == 11 {
            self.inspector = MeshInspector::Material;
        } else {
            self.inspector = MeshInspector::Tool;
            self.last_model_tool = index;
        }
    }

    pub(super) fn pivot(&self) -> Option<[f64; 3]> {
        self.state.pivot()
    }

    /// The axis the handle shows on its own: X, Y or Z, or the selection normal. A typed axis
    /// during G, R or S wins over the tool's Axis setting. Scale's All keeps every handle.
    pub(super) fn constraint(&self, tool: ActiveTool, panel_axis: usize) -> Option<gpu::Constraint> {
        let (op, axis, modal) = match &self.slide {
            Some(slide) if slide.modal => {
                if slide.plane.is_some() {
                    return None;
                }
                (slide.tool, slide.axis, true)
            }
            _ => {
                let op = match tool {
                    ActiveTool::Select | ActiveTool::Move => 0,
                    ActiveTool::Rotate => 1,
                    ActiveTool::Scale => 2,
                    _ => return None,
                };
                if self.operation != op {
                    return None;
                }
                (op, panel_axis, false)
            }
        };
        let kind = [ActiveTool::Move, ActiveTool::Rotate, ActiveTool::Scale][op.min(2)];
        if axis < 3 {
            let direction = std::array::from_fn(|k| if k == axis { 1. } else { 0. });
            return Some(gpu::Constraint { axis, direction, kind, modal });
        }
        if op == 2 {
            return None;
        }
        let normal = self.state.mesh.selection_normal(&self.state.selection)?;
        Some(gpu::Constraint { axis: 3, direction: normal.to_array(), kind, modal })
    }

    pub(super) fn unplaced_name(&self) -> Option<&str> {
        self.instance.is_none().then_some(self.source.name.as_str())
    }

    fn pick(&self, mode: Mode, x: f64, y: f64) -> Option<Element> {
        pick_component(&self.state.mesh, &self.tess, self.camera, mode, x, y)
    }
    fn new(mesh: Mesh, source: Asset, instance: Option<String>) -> Result<Self, String> {
        let tess = mesh.tessellate().map_err(|e| e.to_string())?;
        let camera = Camera::for_mesh(&mesh);
        Ok(Self {
            state: State {
                mesh,
                selection: Selection::new(),
            },
            mode: Mode::Face,
            tess,
            camera,
            undo: vec![],
            redo: vec![],
            source,
            instance,
            library_edit: false,
            inspector: MeshInspector::Tool,
            last_model_tool: 0,
            operation: 0,
            amounts: std::array::from_fn(|index| {
                match index {
                    0 | 3 | 4 | 6 | 15 => "0.1",
                    1 => "15",
                    2 => "1",
                    13 => "0.5",
                    _ => "",
                }
                .to_owned()
            }),
            // Like Blender, extrusion follows the face normal unless an axis is chosen.
            axes: std::array::from_fn(|index| if index == 3 { 3 } else { 2 }),
            center_open: true,
            selection_open: true,
            amount_drag: None,
            box_select: None,
            parts: vec![],
            part: 0,
            dirty: false,
            slide: None,
            sketch: None,
        })
    }
    fn update_dirty(&mut self) {
        let original = self.parts.get(self.part).map(|(_, mesh)| mesh).or(self.source.mesh.as_ref());
        self.dirty = match original {
            Some(mesh) => *mesh != self.state.mesh,
            None if self.instance.is_some() || self.library_edit => collider_mesh(&self.source) != self.state.mesh,
            None => true,
        };
    }

    fn needs_apply(&self, name: &str) -> bool {
        self.dirty || (self.instance.is_none() && !self.library_edit) || name != self.source.name
    }

    fn remember(&mut self, before: State) {
        if self.undo.len() == 32 {
            self.undo.remove(0);
        }
        self.undo.push(before);
        self.redo.clear();
        self.update_dirty();
    }
    fn change(&mut self, tool: Tool, axis: usize, amount: f64) -> Result<(), String> {
        let mut next = self.state.clone();
        next.mesh
            .edit(&mut next.selection, tool, axis, amount)
            .map_err(|e| e.to_string())?;
        let tess = next.mesh.tessellate().map_err(|e| e.to_string())?;
        if next.mesh != self.state.mesh {
            let prev = std::mem::replace(&mut self.state, next);
            self.remember(prev);
            self.tess = tess;
            self.selection_mode();
        }
        Ok(())
    }
    /// Move the selected components by a local offset as one undoable edit.
    fn translate(&mut self, delta: [f64; 3]) -> Result<(), String> {
        if delta.iter().all(|v| v.abs() < 1e-12) {
            return Ok(());
        }
        let mut next = self.state.clone();
        for vertex in next.mesh.selected_vertices(&next.selection) {
            for k in 0..3 {
                next.mesh.vertices[vertex][k] += delta[k];
            }
        }
        let tess = next.mesh.tessellate().map_err(|e| e.to_string())?;
        let prev = std::mem::replace(&mut self.state, next);
        self.remember(prev);
        self.tess = tess;
        Ok(())
    }
    fn selection_mode(&mut self) {
        if let Some(e) = self.state.selection.first() {
            self.mode = match e {
                Element::Vertex(_) => Mode::Vertex,
                Element::Edge(..) => Mode::Edge,
                Element::Face(_) => Mode::Face,
            };
        }
    }
    fn history(&mut self, redo: bool) {
        let (from, to) = if redo {
            (&mut self.redo, &mut self.undo)
        } else {
            (&mut self.undo, &mut self.redo)
        };
        if let Some(old) = from.pop() {
            to.push(std::mem::replace(&mut self.state, old));
            self.tess = self.state.mesh.tessellate().expect("validated undo state");
            self.selection_mode();
            self.update_dirty();
        }
    }
}
const IMPORT: LiveId = live_id!(aisle_mesh_open);
const EXPORT: LiveId = live_id!(aisle_mesh_export);
pub(super) const SCENE_SAVE_AS: LiveId = live_id!(aisle_scene_save_as);
pub(super) const SCENE_OPEN_FILE: LiveId = live_id!(aisle_scene_open_file);
const NAMES: [&str; 4] = ["Cube", "Plane", "Cylinder", "Sphere"];
pub(super) fn collider_mesh(asset: &Asset) -> Mesh {
    let linear: [f64; 3] = match asset.physics.appearance.value.as_str() {
        "red" => [0.94, 0.1, 0.08],
        "green" => [0.1, 0.86, 0.12],
        "blue" => [0.1, 0.26, 0.94],
        "oak" => [0.38, 0.23, 0.12],
        _ => [0.48, 0.50, 0.52],
    };
    let color = asset
        .photo_srgb()
        .unwrap_or_else(|| linear.map(|v| (v.powf(1. / 2.2) * 255.).round() as u8));
    let mut mesh = Mesh::from_boxes(&asset.geometry.colliders);
    for face in &mut mesh.faces {
        face.color = color;
    }
    mesh
}
pub(super) fn prepare_asset(asset: &mut Asset, mut mesh: Mesh) -> [f64; 3] {
    let (lo, hi) = mesh.bounds();
    let origin = [(lo[0] + hi[0]) / 2., (lo[1] + hi[1]) / 2., lo[2]];
    for v in &mut mesh.vertices {
        for i in 0..3 {
            v[i] -= origin[i];
        }
    }
    asset.dimensions = std::array::from_fn(|i| {
        Some(Dimension {
            value: (hi[i] - lo[i]).max(0.00001),
            unit: Unit::M,
            provenance: Origin::Operator,
        })
    });
    asset.mesh = Some(mesh);
    origin
}
/// A point in a placed object's mesh coordinates, in room coordinates.
fn local_to_room(p: [f64; 3], (position, yaw): ([f64; 3], f64)) -> [f64; 3] {
    let (s, c) = yaw.to_radians().sin_cos();
    [position[0] + c * p[0] - s * p[1], position[1] + s * p[0] + c * p[1], position[2] + p[2]]
}

impl SceneEditorPane {
    /// The room position and heading of the placed object whose mesh is open.
    fn edited_pose(&self) -> Option<([f64; 3], f64)> {
        let id = self.model.as_ref()?.instance.as_deref()?;
        let o = self.editor.scene.instances.iter().find(|o| o.id == id)?;
        Some((o.position_m, o.yaw_deg))
    }

    pub(super) fn model_panels(&self, cx: &mut Cx, on: bool) {
        self.view.widget(cx, ids!(mesh_panel)).set_visible(cx, on);
        self.view
            .widget(cx, ids!(mesh_commit_bar))
            .set_visible(cx, on);
        self.view.widget(cx, ids!(inspector)).set_visible(cx, !on);
        self.view
            .widget(cx, ids!(library_bar))
            .set_visible(cx, !on && self.library_open);
        self.view
            .widget(cx, ids!(agent_bar))
            .set_visible(cx, false);
        self.view
            .widget(cx, ids!(ai_drawer_btn))
            .set_visible(cx, !on);
        self.highlight(cx, ids!(ai_drawer_btn), self.review_active());
        if on {
            for id in [
                ids!(reference_row) as &[LiveId],
                ids!(proposal_row),
                ids!(source_label),
            ] {
                self.view.widget(cx, id).set_visible(cx, false);
            }
        }
        // Snapping applies to object and component moves alike, so it stays in both headers.
        self.view.widget(cx, ids!(grid_lock)).set_visible(cx, true);
    }
    pub(super) fn show_mesh_data(&mut self, cx: &mut Cx) {
        if let Some(draft) = &mut self.model {
            draft.inspector = MeshInspector::Data;
            self.model_sync(cx);
        }
    }

    fn enter(&mut self, cx: &mut Cx, d: Draft) {
        self.view
            .text_input(cx, ids!(mesh_name))
            .set_text(cx, &d.source.name);
        self.view
            .drop_down(cx, ids!(mesh_parts))
            .set_labels(cx, d.parts.iter().map(|p| p.0.clone()).collect());
        self.view
            .drop_down(cx, ids!(mesh_parts))
            .set_selected_item(cx, 0);
        self.view
            .segmented_control(cx, ids!(mesh_axis))
            .set_selected(cx, d.axes[d.operation]);
        self.view
            .drop_down(cx, ids!(mesh_tools))
            .set_labels(cx, i18n::tr_list(&MESH_TOOLS));
        self.view
            .drop_down(cx, ids!(mesh_tools))
            .set_selected_item(cx, 0);
        self.view
            .text_input(cx, ids!(mesh_value))
            .set_text(cx, &d.amounts[d.operation]);
        let instance = d.instance.clone();
        let unplaced = instance.is_none() && !d.library_edit;
        if self.model.is_none() {
            self.workspace.object_tool = Some(self.workspace.tool);
        }
        self.workspace.tool = match d.operation {
            0 => ActiveTool::Move,
            1 => ActiveTool::Rotate,
            2 => ActiveTool::Scale,
            _ => ActiveTool::Select,
        };
        self.model = Some(d);
        self.drag = None;
        self.model_sync(cx);
        if let Some(id) = instance { self.reveal_edited_geometry(cx, id); }
        // A new mesh is not in the scene yet, and nothing in the outliner says so.
        if unplaced {
            self.note(cx, "New mesh · Apply mesh places it in the scene, Discard drops it");
        } else {
            self.show_shortcuts(cx);
        }
    }
    fn mesh_shelf_tools() -> [(&'static [LiveId], usize); 4] {
        [
            (ids!(tool_extrude), 3),
            (ids!(tool_inset), 4),
            (ids!(tool_bevel), 15),
            (ids!(tool_loop), 13),
        ]
    }

    pub(super) fn model_sync(&mut self, cx: &mut Cx) {
        self.model_panels(cx, true);
        self.workspace_sync(cx);
        let d = self.model.as_ref().unwrap();
        self.view
            .widget(cx, ids!(mesh_parts_row))
            .set_visible(cx, d.parts.len() > 1);
        // Blender-style statistics: selected of total vertices and faces, and the triangle count.
        let selected_vertices = d.state.mesh.selected_vertices(&d.state.selection).len();
        let selected_faces = d.state.selection.iter().filter(|e| matches!(e, Element::Face(_))).count();
        let stats = format!(
            "Vertices {selected_vertices}/{}   ·   Faces {selected_faces}/{}   ·   Triangles {}{}",
            d.state.mesh.vertices.len(),
            d.state.mesh.faces.len(),
            d.tess.triangles.len(),
            if d.dirty { "   ·   Unsaved mesh edits" } else { "" },
        );
        self.view.label(cx, ids!(header)).set_text(cx, &stats);
        let data = d.inspector == MeshInspector::Data;
        self.view
            .widget(cx, ids!(mesh_data_section))
            .set_visible(cx, data);
        // Like Blender's Median, the selection's position stays beside the tool that moves it.
        self.view
            .widget(cx, ids!(mesh_centre_section))
            .set_visible(cx, d.inspector != MeshInspector::Material);
        self.view
            .widget(cx, ids!(mesh_op_section))
            .set_visible(cx, !data);
        self.view
            .widget(cx, ids!(operation_picker))
            .set_visible(cx, d.inspector == MeshInspector::Tool);
        let name = self.text(cx, ids!(mesh_name));
        self.view
            .label(cx, ids!(mesh_identity_name))
            .set_text(cx, &name);
        if data {
            let (lo, hi) = d.state.mesh.bounds();
            self.view.label(cx, ids!(mesh_extent)).set_text(
                cx,
                &format!(
                    "{:.3} × {:.3} × {:.3} m",
                    hi[0] - lo[0],
                    hi[1] - lo[1],
                    hi[2] - lo[2]
                ),
            );
        }
        let target = if d.library_edit {
            "Library asset"
        } else if d.instance.is_some() {
            "Scene instance"
        } else {
            "New mesh"
        };
        let identity = if d.source.revision == 0 {
            target.to_owned()
        } else {
            format!("{target} · Revision {}", d.source.revision)
        };
        self.view.label(cx, ids!(mesh_target)).set_text(cx, &identity);
        let pivot = d.pivot();
        self.view
            .widget(cx, ids!(center_fields))
            .set_visible(cx, d.center_open);
        self.set_section_header(cx, ids!(center_fold), "Median", d.center_open);
        for (axis, id) in [ids!(center_x), ids!(center_y), ids!(center_z)]
            .into_iter()
            .enumerate()
        {
            let field = self.view.value_input(cx, id);
            field.set_value(cx, pivot.map_or(0., |p| p[axis]));
            field.set_read_only(cx, pivot.is_none());
        }
        // For a placed object the median also reads in room coordinates, where robots and cameras live.
        let pose = self.edited_pose();
        self.view.widget(cx, ids!(world_row)).set_visible(cx, pose.is_some());
        if let Some(pose) = pose {
            let world = pivot.map(|p| local_to_room(p, pose));
            for (axis, id) in [ids!(world_x), ids!(world_y), ids!(world_z)].into_iter().enumerate() {
                let field = self.view.value_input(cx, id);
                field.set_value(cx, world.map_or(0., |w| w[axis]));
                field.set_read_only(cx, world.is_none());
            }
        }
        self.sync_document_menu(cx);
        self.view
            .label(cx, ids!(viewpoint))
            .set_text(cx, "Mesh view");
        self.view
            .button(cx, ids!(top_view))
            .set_text(cx, "Top view");
        self.view
            .button(cx, ids!(undo))
            .set_enabled(cx, !d.undo.is_empty());
        self.view
            .button(cx, ids!(redo))
            .set_enabled(cx, !d.redo.is_empty());
        self.view.widget(cx, ids!(selection_details)).set_visible(cx, d.selection_open);
        let count = d.state.selection.len();
        let selection_title = if d.selection_open {
            "Selection".to_string()
        } else {
            format!("Selection  ({count})")
        };
        self.set_section_header(cx, ids!(selection_fold), &selection_title, d.selection_open);
        self.view.label(cx, ids!(mesh_selection)).set_text(
            cx, &format!("{count} selected · {:?} mode", d.mode),
        );
        let faces = d.state.mesh.faces.len();
        let face_unit = if faces == 1 { "face" } else { "faces" };
        self.view.label(cx, ids!(mesh_stats)).set_text(
            cx, &format!("{} vertices · {faces} {face_unit}", d.state.mesh.vertices.len()),
        );
        self.view.widget(cx, ids!(component_measure)).set_visible(cx, pivot.is_some());
        if let Some([x, y, z]) = pivot {
            let mesh = &d.state.mesh;
            let selection = &d.state.selection;
            let (title, value) = match d.mode {
                Mode::Face => ("Selected surface area", format!("{:.4} m²", mesh.selected_area_m2(&d.tess, selection))),
                Mode::Edge => ("Selected edge length", format!("{:.4} m", mesh.selected_length_m(selection))),
                Mode::Vertex => ("Local centre · X / Y / Z", format!("{x:.3} / {y:.3} / {z:.3} m")),
            };
            self.view.label(cx, ids!(measure_title)).set_text(cx, title);
            self.view.label(cx, ids!(measure_value)).set_text(cx, &value);
        }
        self.view
            .widget(cx, ids!(place_parts))
            .set_visible(cx, d.parts.len() > 1 && !d.dirty);
        self.view
            .widget(cx, ids!(sketch_row))
            .set_visible(cx, d.sketch.is_some());
        self.highlight(cx, ids!(sketch), d.sketch.is_some());
        self.view
            .button(cx, ids!(mesh_apply))
            .set_enabled(cx, d.sketch.is_none());
        self.view.button(cx, ids!(mesh_apply)).set_text(
            cx,
            if !d.needs_apply(&name) {
                "Done"
            } else if d.library_edit {
                "Save asset"
            } else {
                "Apply mesh"
            },
        );
        self.view.widget(cx, ids!(mesh_cancel)).set_visible(cx, d.needs_apply(&name) || d.sketch.is_some());
        let op = self.view.drop_down(cx, ids!(mesh_tools)).selected_item();
        for (button, operation) in Self::mesh_shelf_tools() {
            self.highlight(cx, button, op == operation);
        }
        if let Some(mut axes) = self.view.segmented_control(cx, ids!(mesh_axis)).borrow_mut() {
            let fourth = match op {
                2 => Some(i18n::tr("All")),
                16 => None,
                _ => Some(i18n::tr("Normal")),
            };
            if axes.options.get(3) != fourth.as_ref() {
                axes.options.truncate(3);
                if let Some(label) = fourth { axes.options.push(label); }
                if axes.selected >= axes.options.len() { axes.set_selected(cx, 2); }
                axes.redraw(cx);
            }
        }
        const APPLY_LABELS: [&str; MESH_TOOLS.len()] = [
            "Move selection",
            "Rotate selection",
            "Scale selection",
            "Extrude faces",
            "Inset faces",
            "Subdivide",
            "Duplicate faces",
            "Delete selection",
            "Merge vertices",
            "Fill boundary",
            "Flip normals",
            "Paint faces",
            "Dissolve edge",
            "Cut loop",
            "Split face",
            "Bevel vertices",
            "Mirror selection",
            "Bridge edges",
            "Join triangles",
        ];
        let operation = match (op, d.state.selection.len()) {
            (0..=2, 1) => {
                let verb = ["Move", "Rotate", "Scale"][op];
                let component = match d.mode { Mode::Vertex => "vertex", Mode::Edge => "edge", Mode::Face => "face" };
                format!("{verb} {component}")
            }
            _ => APPLY_LABELS.get(op).copied().unwrap_or("Apply tool").to_owned(),
        };
        self.view.button(cx, ids!(mesh_run)).set_text(cx, &operation);
        self.view
            .widget(cx, ids!(mesh_axis_row))
            .set_visible(cx, matches!(op, 0..=3 | 6 | 16));
        self.view
            .widget(cx, ids!(mesh_value_row))
            .set_visible(cx, op <= 4 || matches!(op, 6 | 13 | 15));
        self.view
            .widget(cx, ids!(mesh_color_row))
            .set_visible(cx, op == 11);
        self.view
            .widget(cx, ids!(color_palette))
            .set_visible(cx, op == 11);
        self.view.widget(cx, ids!(finish_panel)).set_visible(cx, op == 11);
        if op == 11 {
            let mut finishes = d.state.selection.iter().filter_map(|component| match *component {
                Element::Face(index) => Some(d.state.mesh.faces[index].finish),
                _ => None,
            });
            let selected = finishes.next();
            let first = selected.unwrap_or_default();
            let mixed = finishes.any(|finish| finish != first);
            self.view.label(cx, ids!(finish_title)).set_text(cx, if mixed { "Surface finish · mixed" } else { "Surface finish" });
            self.view.value_input(cx, ids!(finish_roughness)).set_value(cx, f64::from(first.roughness));
            self.view.value_input(cx, ids!(finish_metallic)).set_value(cx, f64::from(first.metallic));
            self.view.button(cx, ids!(apply_finish)).set_enabled(cx, selected.is_some());
        }
        self.view.widget(cx, ids!(material_heading)).set_visible(cx, d.inspector == MeshInspector::Material);
        self.highlight(cx, ids!(mesh_tool_tab), d.inspector == MeshInspector::Tool);
        self.highlight(cx, ids!(mesh_model_tab), data);
        self.highlight(
            cx,
            ids!(mesh_color_tab),
            d.inspector == MeshInspector::Material,
        );
        let (parameter, unit) = match op {
            0 | 6 => ("Offset", "m"),
            1 => ("Angle", "°"),
            2 => ("Scale", "×"),
            4 | 13 | 15 => ("Fraction", ""),
            _ => ("Distance", "m"),
        };
        self.view
            .button(cx, ids!(mesh_grip))
            .set_text(cx, parameter);
        self.view.label(cx, ids!(mesh_unit)).set_text(cx, unit);
        self.view
            .widget(cx, ids!(mesh_unit))
            .set_visible(cx, !unit.is_empty());
        let help = match op {
            0 => "G to move · X, Y or Z to constrain",
            1 => "R to rotate · X, Y or Z to constrain",
            2 => "S to scale · X, Y or Z to constrain",
            3 => "Extrude the selected face region along the chosen axis.",
            4 => "Inset each selected face by a fraction of its radius.",
            5 => "Split selected edges, or divide each selected face into quads.",
            6 => "Copy the selected faces and offset them along the chosen axis.",
            7 => "Remove selected components and their incident faces.",
            8 => "Weld selected vertices at their average position.",
            9 => "Select the vertices or edges around one open boundary.",
            10 => "Reverse the winding of selected faces.",
            11 => "Enter a six-digit RGB colour for the selected faces.",
            12 => "Select one shared edge to join its adjacent faces.",
            13 => "Select one edge of a quad strip. Fraction sets the cut position.",
            14 => "Select two non-adjacent vertices on one face.",
            15 => "Trim selected corners on a closed mesh. Use a fraction below 0.5.",
            16 => "Reflect the selection across its centre on X, Y or Z.",
            17 => "Connect two open boundary edges with a new quad.",
            _ => "Join adjacent coplanar triangles with matching materials. Alt J",
        };
        self.view.label(cx, ids!(mesh_help)).set_text(cx, help);
        self.draw_frame(cx);
    }
    pub(super) fn set_mesh_operation(&mut self, cx: &mut Cx, index: usize) {
        let Some(draft) = self.model.as_mut() else {
            return;
        };
        let amount = self.view.text_input(cx, ids!(mesh_value));
        let axis = self.view.segmented_control(cx, ids!(mesh_axis));
        draft.set_operation(cx, amount, axis, index);
        self.view
            .drop_down(cx, ids!(mesh_tools))
            .set_selected_item(cx, index);
    }

    pub(super) fn select_mesh_tool(&mut self, cx: &mut Cx, index: usize) {
        let Some(draft) = self.model.as_ref() else {
            return;
        };
        let mode = match index {
            3 | 4 | 6 | 10 | 11 | 18 => Mode::Face,
            12 | 13 | 17 => Mode::Edge,
            8 | 14 | 15 => Mode::Vertex,
            _ => draft.mode,
        };
        self.workspace.tool = match index {
            0 => ActiveTool::Move,
            1 => ActiveTool::Rotate,
            2 => ActiveTool::Scale,
            _ => ActiveTool::Select,
        };
        self.set_mesh_operation(cx, index);
        self.activate_mode(cx, mode);
    }

    fn activate_mode(&mut self, cx: &mut Cx, mode: Mode) {
        let d = self.model.as_mut().unwrap();
        if mode != d.mode {
            d.state.selection.clear();
            d.mode = mode;
        }
        self.model_sync(cx);
    }
    fn load_file(&mut self, cx: &mut Cx, path: &Path) -> Result<(), String> {
        if self.model.is_some() || self.review_active() {
            return Err("Apply or discard the current draft first".into());
        }
        let extension = path.extension().and_then(|value| value.to_str()).unwrap_or("").to_ascii_lowercase();
        if matches!(extension.as_str(), "jpg" | "jpeg" | "png") {
            return self.open_room_photo(cx, path);
        }
        let parts = import_mesh(path).map_err(|e| e.to_string())?;
        let (name, mesh) = parts.first().ok_or("File contains no meshes")?;
        // Files often repeat a name (every exported .glb holds "Mesh"): number it like Save As does.
        let mut draft = Draft::new(
            mesh.clone(),
            Asset {
                name: project().unique_asset_name(name),
                ..Default::default()
            },
            None,
        )?;
        draft.parts = parts;
        self.enter(cx, draft);
        Ok(())
    }
    pub(super) fn model_files(&mut self, cx: &mut Cx, event: &Event) -> Result<(), String> {
        if let Event::Actions(actions) = event {
            for a in actions {
                match a.downcast_ref::<FileDialogAction>() {
                    Some(FileDialogAction::FileSelected { id, paths }) if *id == IMPORT => {
                        if let Some(path) = paths.first() {
                            self.load_file(cx, path)?;
                        }
                    }
                    Some(FileDialogAction::SaveFileSelected { id, path }) if *id == EXPORT => {
                        if let Some(d) = &self.model {
                            export_mesh(path, &d.state.mesh).map_err(|e| e.to_string())?;
                            self.note(cx, &format!("Exported {}", path.display()));
                        }
                    }
                    Some(FileDialogAction::SaveFileSelected { id, path })
                        if *id == SCENE_SAVE_AS =>
                    {
                        self.save_scene_to_file(cx, path)?;
                    }
                    Some(FileDialogAction::FileSelected { id, paths })
                        if *id == SCENE_OPEN_FILE =>
                    {
                        if let Some(path) = paths.first() {
                            self.open_scene_from_file(cx, path)?;
                        }
                    }
                    _ => {}
                }
            }
        }
        let area = self.view.widget(cx, ids!(canvas)).area();
        match event.drag_hits(cx, area) {
            DragHit::Drag(e) if self.model.is_none() && !self.review_active() => {
                *e.response.lock().unwrap() = DragResponse::Copy;
            }
            DragHit::Drop(e) => {
                if let Some(DragItem::FilePath { path, .. }) = e.items.first() {
                    self.load_file(cx, Path::new(path))?;
                }
            }
            _ => {}
        }
        Ok(())
    }
    fn selected_draft(&self) -> Result<Draft, String> {
        let obj = self
            .editor
            .scene
            .instances
            .iter()
            .find(|o| Some(&o.id) == self.selected.as_ref())
            .ok_or("Select a scene object")?;
        let a = self
            .pinned
            .get(&obj.asset)
            .ok_or("The pinned asset is missing")?
            .clone();
        Self::asset_draft(a, Some(obj.id.clone()))
    }

    fn asset_draft(a: Asset, instance: Option<String>) -> Result<Draft, String> {
        let mesh = a.mesh.clone().unwrap_or_else(|| collider_mesh(&a));
        Draft::new(mesh, a, instance)
    }
    fn dimension_scale(&self, cx: &mut Cx) -> Result<[f64; 3], String> {
        let (lo, hi) = self
            .workspace
            .selected_bounds
            .ok_or("Select a mesh with geometry")?;
        let mut scale = [1.; 3];
        for (k, id) in [ids!(size_x), ids!(size_y), ids!(size_z)]
            .into_iter()
            .enumerate()
        {
            let extent = hi[k] - lo[k];
            let input = self.view.value_input(cx, id);
            let size = input.value();
            if size == extent {
                continue;
            }
            if size <= 0. || extent <= 1e-9 {
                return Err("Enter a positive size for an axis with thickness. Extrude flat geometry to add thickness.".into());
            }
            scale[k] = size / extent;
        }
        Ok(scale)
    }

    pub(super) fn resize_selected(&mut self, cx: &mut Cx, scale: [f64; 3]) -> Result<(), String> {
        if scale == [1.; 3] {
            self.draw_frame(cx);
            return Ok(());
        }
        let mut draft = self.selected_draft()?;
        scale_from_base(&mut draft.state.mesh, scale);
        draft.tess = draft.state.mesh.tessellate().map_err(|e| e.to_string())?;
        self.enter(cx, draft);
        self.apply_mesh(cx)
    }

    pub(super) fn rotate_selected_axis(
        &mut self,
        cx: &mut Cx,
        axis: usize,
        angle_deg: f64,
    ) -> Result<(), String> {
        if !angle_deg.is_finite() {
            return Err("The transformed pose must be finite".into());
        }
        if angle_deg.abs() < 1e-9 {
            self.draw_frame(cx);
            return Ok(());
        }
        let mut d = self.selected_draft()?;
        d.state.selection = d.state.mesh.all(Mode::Face);
        d.change(Tool::Rotate, axis.min(2), angle_deg)?;
        self.enter(cx, d);
        self.apply_mesh(cx)
    }

    pub(super) fn preview_object_rotation_axis(
        &self,
        cx: &mut Cx,
        position: [f64; 3],
        yaw: f64,
        asset_pin: &Revision,
        axis: usize,
        angle_deg: f64,
    ) {
        let Some(asset) = self.pinned.get(asset_pin) else { return };
        let mut mesh = asset.mesh.clone().unwrap_or_else(|| collider_mesh(asset));
        let mut selection = mesh.all(Mode::Face);
        if mesh.edit(&mut selection, Tool::Rotate, axis.min(2), angle_deg).is_ok() {
            if let Ok(tess) = mesh.tessellate() {
                let canvas = self.view.model_viewport(cx, ids!(canvas));
                if let Some(mut view) = canvas.borrow_mut() {
                    view.preview_selected(cx, position, yaw, [1.; 3]);
                    view.preview_object_mesh(cx, &mesh, &tess);
                };
            }
        }
    }

    /// Where a new object goes: on the floor at the centre of the view, inside the room and clear of
    /// the robot's registered start pose, which the simulator keeps free (`ROBOT_START_FOOTPRINT_M`).
    pub(super) fn new_object_position(&self, cx: &Cx, asset: &Asset) -> [f64; 3] {
        let area = self.view.widget(cx, ids!(canvas)).area().rect(cx);
        let desired = if area.size.x > 0. && area.size.y > 0. {
            let [x, y] = gpu::logical_point(area, area.center());
            self.camera().floor(x, y, 0.)
        } else {
            [0.; 2]
        };
        let (lo, hi) = asset.mesh.clone().unwrap_or_else(|| collider_mesh(asset)).bounds();
        let p = place_within_room_clear_of_robot(
            desired,
            lo,
            hi,
            self.editor.scene.room_m,
            self.editor.scene.registration.robot_xy_yaw,
        );
        [p[0], p[1], 0.]
    }

    fn apply_mesh(&mut self, cx: &mut Cx) -> Result<(), String> {
        let d = self.model.as_ref().unwrap();
        let mut asset = d.source.clone();
        asset.name = self.text(cx, ids!(mesh_name));
        let origin = prepare_asset(&mut asset, d.state.mesh.clone());
        let mut scene = self.editor.scene.clone();
        if let Some(id) = &d.instance {
            if !scene.instances.iter().any(|i| &i.id == id) {
                return Err("The edited instance is missing".into());
            }
        }
        // An older pinned revision can be edited independently of a newer library revision.
        if let Some(latest) = self
            .catalog
            .iter()
            .find(|a| a.id == asset.id && a.revision > asset.revision)
        {
            if latest.same_content(&d.source) {
                // Undo or Redo put this revision back under a newer number: the edit continues it.
                asset.revision = latest.revision;
            } else {
                asset.id.clear();
                asset.revision = 0;
                asset.name = project().unique_asset_name(&asset.name);
            }
        }
        let saved = project().save_asset(&asset).map_err(|e| e.to_string())?;
        let pin = Revision {
            id: saved.id.clone(),
            revision: saved.revision,
        };
        if d.library_edit {
            self.pinned.insert(pin, saved.clone());
            self.model = None;
            self.refresh(cx)?;
            if let Some(index) = self.catalog.iter().position(|a| a.id == saved.id) {
                self.view
                    .drop_down(cx, ids!(palette))
                    .set_selected_item(cx, index);
            }
            self.workspace.properties = workspace::Properties::Assets;
            self.sync(cx);
            self.note(
                cx,
                &format!("Saved {} · library revision {}", saved.name, saved.revision),
            );
            return Ok(());
        }
        if let Some(item) = scene
            .instances
            .iter_mut()
            .find(|i| Some(&i.id) == d.instance.as_ref())
        {
            let (s, c) = item.yaw_deg.to_radians().sin_cos();
            item.position_m[0] += c * origin[0] - s * origin[1];
            item.position_m[1] += s * origin[0] + c * origin[1];
            item.position_m[2] += origin[2];
            item.asset = pin.clone();
        } else {
            let position = self.new_object_position(cx, &saved);
            self.selected = Some(
                scene
                    .place(&saved, position)
                    .map_err(|e| e.to_string())?,
            );
        }
        self.pinned.insert(pin, saved);
        self.model = None;
        self.workspace.filter.clear();
        self.view.text_input(cx, ids!(tree_filter)).set_text(cx, "");
        self.commit(cx, scene);
        self.refresh(cx)?;
        self.sync(cx);
        self.note(
            cx,
            "Mesh applied to this instance. Save the scene revision to keep its placement.",
        );
        Ok(())
    }
    fn place_import(&mut self, cx: &mut Cx) -> Result<(), String> {
        let d = self.model.as_ref().unwrap();
        if d.parts.len() < 2 || d.dirty {
            return Err("Use Place all before editing a part".into());
        }
        let assets = d.parts.iter().map(|(name, mesh)| {
            let mut asset = Asset { name: name.clone(), ..Default::default() };
            let origin = prepare_asset(&mut asset, mesh.clone());
            (asset, origin)
        }).collect();
        self.place_mesh_parts(cx, assets, None)
    }

    pub(super) fn place_mesh_parts(&mut self, cx: &mut Cx, mut assets: Vec<(Asset, [f64; 3])>, room: Option<[f64; 2]>) -> Result<(), String> {
        let mut scene = self.editor.scene.clone();
        let store = project();
        if let Some(size) = room {
            scene.room_m = if scene.instances.is_empty() { size } else {
                std::array::from_fn(|k| scene.room_m[k].max(size[k]))
            };
        }
        for (asset, origin) in &mut assets {
            asset.geometry = asset.calculate_geometry().map_err(|e| e.to_string())?;
            if room.is_none() {
                let body = &asset.geometry.colliders[0];
                for k in 0..2 {
                    scene.room_m[k] = scene.room_m[k].max(2. * (origin[k].abs() + body.size_m[k] / 2.) + 0.1);
                }
            }
        }
        let count = assets.len();
        let mut assembly = None;
        let mut selected = None;
        let mut pins = Vec::with_capacity(count);
        let room_m = scene.room_m;
        for (asset, origin) in assets {
            let mut saved = store.import_mesh_asset(&asset).map_err(|e| e.to_string())?;
            // The library may have numbered the asset's name; the placed object keeps the part's own name.
            let library_name = std::mem::replace(&mut saved.name, asset.name.trim().to_owned());
            let id = scene.place(&saved, origin).map_err(|e| e.to_string())?;
            saved.name = library_name;
            let placed = scene.instances.last_mut().unwrap();
            placed.assembly = Some(assembly.get_or_insert_with(|| id.clone()).clone());
            if count > 2 {
                let size = saved.geometry.colliders.first().map_or([0.; 3], |body| body.size_m);
                placed.collection = Some(import_collection(size, origin, room_m).to_owned());
            }
            selected = Some(id);
            pins.push((Revision { id: saved.id.clone(), revision: saved.revision }, saved));
        }
        self.refresh(cx)?;
        self.pinned.extend(pins);
        self.model = None;
        self.selected = selected;
        self.scene_camera = None;
        self.commit(cx, scene);
        self.note(
            cx,
            &format!(
                "Placed {count} named parts at their file coordinates. Save the scene revision."
            ),
        );
        Ok(())
    }
    fn model_tool_inputs(&self, cx: &Cx) -> Result<(Tool, usize, f64), String> {
        let i = self.view.drop_down(cx, ids!(mesh_tools)).selected_item();
        let axis = self
            .view
            .segmented_control(cx, ids!(mesh_axis))
            .borrow()
            .map_or(2, |control| control.selected);
        let value = if i <= 4 || matches!(i, 6 | 13 | 15) {
            self.number(cx, ids!(mesh_value), "tool amount")?
        } else {
            0.
        };
        let tool = match i {
            0 => Tool::Move,
            1 => Tool::Rotate,
            2 => Tool::Scale,
            3 => Tool::Extrude,
            4 => Tool::Inset,
            5 => Tool::Subdivide,
            6 => Tool::Duplicate,
            7 => Tool::Delete,
            8 => Tool::Merge,
            9 => Tool::Fill,
            10 => Tool::Reverse,
            11 => {
                let v = self.text(cx, ids!(mesh_color));
                let v = v.trim_start_matches('#');
                if v.len() != 6 {
                    return Err("Enter six hex digits, for example #6297AC".into());
                }
                let c = u32::from_str_radix(v, 16).map_err(|_| "Enter a hex RGB colour")?;
                Tool::Paint([(c >> 16) as u8, (c >> 8) as u8, c as u8])
            }
            12 => Tool::Dissolve,
            13 => Tool::LoopCut,
            14 => Tool::Split,
            15 => Tool::Bevel,
            16 => Tool::Mirror,
            17 => Tool::Bridge,
            18 => Tool::TrisToQuads,
            _ => return Err("Unknown mesh operation".into()),
        };
        Ok((tool, axis, value))
    }

    fn run_model_tool(&mut self, cx: &mut Cx) -> Result<(), String> {
        let (tool, axis, value) = self.model_tool_inputs(cx)?;
        self.model.as_mut().unwrap().change(tool, axis, value)?;
        self.model_sync(cx);
        self.note(cx, "Tool applied");
        Ok(())
    }

    fn preview_model_tool(&self, cx: &mut Cx) -> Result<(), String> {
        let (tool, axis, value) = self.model_tool_inputs(cx)?;
        let draft = self.model.as_ref().unwrap();
        let mut next = draft.state.clone();
        next.mesh
            .edit(&mut next.selection, tool, axis, value)
            .map_err(|e| e.to_string())?;
        let tess = next.mesh.tessellate().map_err(|e| e.to_string())?;
        if let Some(mut view) = self.view.model_viewport(cx, ids!(canvas)).borrow_mut() {
            view.mesh_geometry(cx, &next.mesh, &tess, &next.selection, draft.mode);
            view.preview_pivot(cx, next.pivot());
        }
        Ok(())
    }

    fn focus_tool_amount(&self, cx: &mut Cx) {
        let field = self.view.text_input(cx, ids!(mesh_value));
        field.set_key_focus(cx);
        if let Some(mut input) = field.borrow_mut() {
            input.select_all(cx);
        };
    }

    pub(super) fn amount_pointer(&mut self, cx: &mut Cx, event: &Event) -> bool {
        let Some(draft) = self.model.as_ref() else { return false };
        let active = draft.amount_drag.is_some();
        if active && (matches!(event, Event::WindowLostFocus(_) | Event::Pause | Event::Background)
            || matches!(event, Event::KeyDown(k) if k.key_code == KeyCode::Escape)) {
            let drag = self.model.as_mut().unwrap().amount_drag.take().unwrap();
            self.view.text_input(cx, ids!(mesh_value)).set_text(cx, &drag.original);
            self.draw_frame(cx);
            self.note(cx, "Adjustment cancelled");
            return matches!(event, Event::KeyDown(_));
        }
        if !self.view.widget(cx, ids!(side)).visible() || draft.inspector != MeshInspector::Tool
            || !matches!(draft.operation, 0..=4 | 6 | 13 | 15) {
            return false;
        }
        let grip = self.view.widget(cx, ids!(mesh_grip)).area();
        let field = self.view.text_input(cx, ids!(mesh_value));
        if active && matches!(event, Event::KeyDown(_) | Event::KeyUp(_) | Event::TextInput(_)) {
            return true;
        }
        match event.hits(cx, grip) {
            Hit::FingerHoverIn(_) | Hit::FingerHoverOver(_) => {
                cx.set_cursor(MouseCursor::EwResize);
                false
            }
            Hit::FingerDown(e) if e.is_primary_hit() => {
                match self.number(cx, ids!(mesh_value), "tool amount") {
                    Ok(initial) => {
                        self.model.as_mut().unwrap().amount_drag = Some(AmountDrag {
                            start_x: e.abs.x, initial, original: field.text(), moved: false,
                        });
                        cx.set_key_focus(grip);
                    }
                    Err(error) => {
                        self.focus_tool_amount(cx);
                        self.note(cx, &error);
                    }
                }
                true
            }
            Hit::FingerMove(e) if active => {
                let draft = self.model.as_mut().unwrap();
                let drag = draft.amount_drag.as_mut().unwrap();
                let dx = e.abs.x - drag.start_x;
                if dx.abs() < 3. && !drag.moved { return true; }
                drag.moved = true;
                let step = if draft.operation == 1 { 1.0 } else { 0.01 };
                let fine = if e.modifiers.shift { 0.1 } else { 1.0 };
                let mut value = drag.initial + dx * step * fine;
                if e.modifiers.control {
                    let snap = step * 10. * fine;
                    value = (value / snap).round() * snap;
                }
                let text = if (value - drag.initial).abs() <= 1e-12 {
                    drag.original.clone()
                } else {
                    format!("{value:.12}").trim_end_matches('0').trim_end_matches('.').to_owned()
                };
                field.set_text(cx, &text);
                if !draft.state.selection.is_empty() {
                    if let Err(error) = self.preview_model_tool(cx) {
                        self.draw_frame(cx);
                        self.note(cx, &error);
                        return true;
                    }
                }
                self.note(cx, "Release to set amount   ·   Shift for fine steps   ·   Ctrl to snap   ·   Esc to cancel");
                true
            }
            Hit::FingerUp(e) if active => {
                let draft = self.model.as_mut().unwrap();
                let drag = draft.amount_drag.take().unwrap();
                if e.cancelled {
                    field.set_text(cx, &drag.original);
                    self.draw_frame(cx);
                    self.note(cx, "Adjustment cancelled");
                } else if !drag.moved {
                    self.focus_tool_amount(cx);
                } else if field.text() == drag.original || draft.state.selection.is_empty() {
                    self.draw_frame(cx);
                    self.show_shortcuts(cx);
                } else if let Err(error) = self.run_model_tool(cx) {
                    field.set_text(cx, &drag.original);
                    self.draw_frame(cx);
                    self.note(cx, &error);
                }
                true
            }
            _ => false,
        }
    }
    pub(super) fn switch_mode(&mut self, cx: &mut Cx) -> Result<(), String> {
        if let Some(d) = &self.model {
            if d.sketch.is_some() {
                return Err("Finish or discard the open face before leaving Edit Mode".into());
            }
            if d.needs_apply(&self.text(cx, ids!(mesh_name))) {
                self.apply_mesh(cx)?;
            } else {
                self.model = None;
                self.workspace.filter.clear();
                self.view.text_input(cx, ids!(tree_filter)).set_text(cx, "");
                self.sync(cx);
            }
        } else {
            self.enter(cx, self.selected_draft()?);
        }
        Ok(())
    }
    pub(super) fn model_actions(&mut self, cx: &mut Cx, a: &Actions) -> Result<bool, String> {
        if self.review_active() {
            return Ok(false);
        }
        if self.model.is_some() && self.view.text_input(cx, ids!(mesh_name)).changed(a).is_some() {
            self.model_sync(cx);
        }
        let click = |id: &[LiveId]| {
            self.view.button(cx, id).clicked(a)
                || self
                    .workspace
                    .command
                    .is_some_and(|c| Some(&c) == id.last())
        };
        if self.model.is_none() {
            if click(ids!(cutaway)) {
                self.cutaway_from_view();
                self.sync(cx);
                self.note(cx, "Cutaway view · Show all restores the complete room");
                return Ok(true);
            }
            if click(ids!(section_view)) {
                self.section = if self.section.is_some() {
                    None
                } else {
                    Some(self.number(cx, ids!(section_height), "section height in metres")?)
                };
                self.sync(cx);
                return Ok(true);
            }
            if click(ids!(focus_object)) {
                let id = self.selected.as_deref().ok_or("Select a scene object")?;
                self.scene_camera = Some(Camera::task_view(
                    &self.editor.scene,
                    &self.pinned,
                    Some(id),
                    None,
                ));
                self.sync(cx);
                return Ok(true);
            }
            let reveal = click(ids!(reveal_objects));
            if click(ids!(hide_object)) || reveal {
                if reveal {
                    self.hidden.clear();
                    self.cutaway_hidden.clear();
                } else if let Some(id) = &self.selected {
                    if !self.hidden.insert(id.clone()) {
                        self.hidden.remove(id);
                        self.cutaway_hidden.remove(id);
                    }
                }
                self.sync(cx);
                return Ok(true);
            }
            if click(ids!(fit_view)) {
                self.scene_camera = None;
                self.sync(cx);
                return Ok(true);
            }
            if click(ids!(grid_lock)) {
                self.grid = !self.grid;
                self.highlight(cx, ids!(grid_lock), self.grid);
                // The View menu names the state ("Turn off grid snapping"): rebuild it with the toggle.
                self.sync(cx);
                return Ok(true);
            }
            if click(ids!(photo_import)) {
                cx.open_select_file_dialog(FileDialog::new().set_id(IMPORT)
                    .set_title("Choose a room photograph".into())
                    .add_filter("Room photographs".into(), vec!["jpg".into(), "jpeg".into(), "png".into()]));
                return Ok(true);
            }
            if click(ids!(mesh_import)) {
                cx.open_select_file_dialog(
                    FileDialog::new()
                        .set_title("Import mesh".into())
                        .set_id(IMPORT)
                        .add_filter("3D geometry".into(), vec!["glb".into(), "obj".into()]),
                );
                return Ok(true);
            }
            if click(ids!(mesh_create)) {
                let i = self.view.drop_down(cx, ids!(primitive)).selected_item();
                self.enter(
                    cx,
                    Draft::new(
                        Mesh::primitive(i),
                        Asset {
                            name: project().unique_asset_name(NAMES[i]),
                            ..Default::default()
                        },
                        None,
                    )?,
                );
                return Ok(true);
            }
            // Placed objects store only a yaw. Tilt and scale are applied to the instance mesh, so their
            // fields return to 0° and 1× once applied, like Blender's Apply Rotation and Scale.
            let tilts = [ids!(tilt_x), ids!(tilt_y)].map(|id| self.view.value_input(cx, id));
            if let Some(axis) = tilts.iter().position(|input| input.ended(a).is_some()) {
                let angle = tilts[axis].value();
                tilts[axis].set_value(cx, 0.);
                if angle.abs() > 1e-9 {
                    let mut draft = self.selected_draft()?;
                    draft.state.selection = draft.state.mesh.all(Mode::Face);
                    draft.change(Tool::Rotate, axis, angle)?;
                    self.enter(cx, draft);
                    self.apply_mesh(cx)?;
                    self.note(cx, &format!("Tilted {angle}° about {} and applied to the mesh · Undo to restore", ["X", "Y"][axis]));
                }
                return Ok(true);
            }
            let scales = [ids!(scale_x), ids!(scale_y), ids!(scale_z)].map(|id| self.view.value_input(cx, id));
            let factors = scales.each_ref().map(|input| input.value());
            if scales.iter().any(|input| input.ended(a).is_some()) {
                for input in &scales {
                    input.set_value(cx, 1.);
                }
                if factors.iter().any(|f| !(*f > 1e-6)) {
                    self.draw_frame(cx);
                    return Err("Enter a positive scale factor".into());
                }
                self.resize_selected(cx, factors)?;
                return Ok(true);
            }
            if scales.iter().any(|input| input.changed(a).is_some()) {
                if let Some(o) = self.visible_scene().instances.iter().find(|o| Some(&o.id) == self.selected.as_ref()) {
                    self.preview_transform(cx, o.position_m, o.yaw_deg, factors.map(|f| f.max(0.01)));
                }
                return Ok(true);
            }
            let dimensions =
                [ids!(size_x), ids!(size_y), ids!(size_z)].map(|id| self.view.value_input(cx, id));
            let ended =
                dimensions.iter().any(|input| input.ended(a).is_some()) || click(ids!(apply_size));
            if ended || dimensions.iter().any(|input| input.changed(a).is_some()) {
                match self.dimension_scale(cx) {
                    Ok(scale) if ended => self.resize_selected(cx, scale)?,
                    Ok(scale) => {
                        if let Some(o) = self
                            .visible_scene()
                            .instances
                            .iter()
                            .find(|o| Some(&o.id) == self.selected.as_ref())
                        {
                            self.preview_transform(cx, o.position_m, o.yaw_deg, scale);
                        }
                    }
                    Err(e) if ended => {
                        self.sync(cx);
                        for input in &dimensions {
                            if input.ended(a).is_some() {
                                input.pulse_invalid(cx);
                            }
                        }
                        return Err(e);
                    }
                    Err(_) => self.draw_frame(cx),
                }
                return Ok(true);
            }
            if click(ids!(edit_library_asset)) {
                let i = self.view.drop_down(cx, ids!(palette)).selected_item();
                let asset = self.catalog.get(i).ok_or("Choose a library asset")?.clone();
                let mut draft = Self::asset_draft(asset, None)?;
                draft.library_edit = true;
                self.enter(cx, draft);
                return Ok(true);
            }
            if click(ids!(mesh_edit)) {
                self.enter(cx, self.selected_draft()?);
                return Ok(true);
            }
            return Ok(false);
        }
        let preview = self.view.button(cx, ids!(mesh_preview));
        if preview.pressed(a) {
            self.preview_model_tool(cx)?;
            return Ok(true);
        }
        if click(ids!(mesh_grip)) {
            self.focus_tool_amount(cx);
            return Ok(true);
        }
        if preview.clicked(a) || preview.released(a) {
            self.draw_frame(cx);
            return Ok(true);
        }
        // The transform handle follows the tool's axis, so redraw it when the axis changes.
        if let Some(axis) = self.view.segmented_control(cx, ids!(mesh_axis)).selected(a) {
            let d = self.model.as_mut().unwrap();
            d.axes[d.operation] = axis;
            self.draw_frame(cx);
            return Ok(true);
        }
        if click(ids!(selection_fold)) {
            let d = self.model.as_mut().unwrap();
            d.selection_open = !d.selection_open;
            self.model_sync(cx);
            return Ok(true);
        }
        if click(ids!(center_fold)) {
            let d = self.model.as_mut().unwrap();
            d.center_open = !d.center_open;
            self.model_sync(cx);
            return Ok(true);
        }
        for (axis, id) in [ids!(center_x), ids!(center_y), ids!(center_z)]
            .into_iter()
            .enumerate()
        {
            let field = self.view.value_input(cx, id);
            let ended = field.ended(a);
            if ended.is_none() && field.changed(a).is_none() {
                continue;
            }
            let draft = self.model.as_mut().unwrap();
            let Some(pivot) = draft.pivot() else {
                return Ok(true);
            };
            let delta = field.value() - pivot[axis];
            if ended.is_some() {
                let result = if delta.abs() > 1e-12 {
                    draft.change(Tool::Move, axis, delta)
                } else {
                    Ok(())
                };
                self.model_sync(cx);
                result?;
            } else {
                let mut next = draft.state.clone();
                next.mesh
                    .edit(&mut next.selection, Tool::Move, axis, delta)
                    .map_err(|e| e.to_string())?;
                let tess = next.mesh.tessellate().map_err(|e| e.to_string())?;
                if let Some(mut view) = self.view.model_viewport(cx, ids!(canvas)).borrow_mut() {
                    view.mesh_geometry(cx, &next.mesh, &tess, &next.selection, draft.mode);
                    view.preview_pivot(cx, next.pivot());
                }
            }
            return Ok(true);
        }
        for (axis, id) in [ids!(world_x), ids!(world_y), ids!(world_z)].into_iter().enumerate() {
            let field = self.view.value_input(cx, id);
            let ended = field.ended(a);
            if ended.is_none() && field.changed(a).is_none() {
                continue;
            }
            let Some(pose) = self.edited_pose() else { return Ok(true) };
            let draft = self.model.as_mut().unwrap();
            let Some(pivot) = draft.pivot() else { return Ok(true) };
            let mut room = [0.; 3];
            room[axis] = field.value() - local_to_room(pivot, pose)[axis];
            let (s, c) = pose.1.to_radians().sin_cos();
            let delta = [c * room[0] + s * room[1], c * room[1] - s * room[0], room[2]];
            if ended.is_some() {
                let result = draft.translate(delta);
                self.model_sync(cx);
                result?;
            } else {
                let mut next = draft.state.clone();
                for vertex in next.mesh.selected_vertices(&next.selection) {
                    for k in 0..3 {
                        next.mesh.vertices[vertex][k] += delta[k];
                    }
                }
                let tess = next.mesh.tessellate().map_err(|e| e.to_string())?;
                if let Some(mut view) = self.view.model_viewport(cx, ids!(canvas)).borrow_mut() {
                    view.mesh_geometry(cx, &next.mesh, &tess, &next.selection, draft.mode);
                    view.preview_pivot(cx, next.pivot());
                }
            }
            return Ok(true);
        }
        if click(ids!(box_select)) {
            self.arm_box(cx);
            return Ok(true);
        }
        for (button, operation) in Self::mesh_shelf_tools() {
            if click(button) {
                self.select_mesh_tool(cx, operation);
                return Ok(true);
            }
        }
        if click(ids!(mesh_model_tab)) {
            self.show_mesh_data(cx);
            return Ok(true);
        }
        if click(ids!(mesh_tool_tab)) {
            let op = self.model.as_ref().unwrap().last_model_tool;
            if self.view.drop_down(cx, ids!(mesh_tools)).selected_item() == 11 {
                self.select_mesh_tool(cx, op);
            } else {
                self.set_mesh_operation(cx, op);
                self.model_sync(cx);
            }
            return Ok(true);
        }
        if click(ids!(mesh_color_tab)) {
            self.select_mesh_tool(cx, 11);
            return Ok(true);
        }
        if click(ids!(apply_finish)) {
            let finish = SurfaceFinish {
                roughness: self.view.value_input(cx, ids!(finish_roughness)).value() as f32,
                metallic: self.view.value_input(cx, ids!(finish_metallic)).value() as f32,
            };
            self.model.as_mut().unwrap().change(Tool::SetFinish(finish), 0, 0.)?;
            self.model_sync(cx);
            self.note(cx, "Surface finish applied");
            return Ok(true);
        }
        for (id, hex) in [
            (ids!(material_gray) as &[LiveId], "#9BB2BB"),
            (ids!(material_blue), "#466FA0"),
            (ids!(material_gold), "#C8994B"),
        ] {
            if click(id) {
                self.view.text_input(cx, ids!(mesh_color)).set_text(cx, hex);
                return Ok(true);
            }
        }
        if click(ids!(place_parts)) {
            self.place_import(cx)?;
            return Ok(true);
        }
        if click(ids!(sketch)) {
            let op = self.model.as_ref().unwrap().last_model_tool;
            self.set_mesh_operation(cx, op);
            let d = self.model.as_mut().unwrap();
            d.sketch = if d.sketch.is_some() {
                None
            } else {
                Some(vec![])
            };
            d.slide = None;
            self.model_sync(cx);
            self.note(
                cx,
                "Click corners in order. Existing vertices snap. Finish face closes the polygon.",
            );
            return Ok(true);
        }
        if click(ids!(sketch_end)) {
            self.finish_sketch(cx)?;
            return Ok(true);
        }
        if click(ids!(mesh_apply)) {
            self.switch_mode(cx)?;
            return Ok(true);
        }
        if click(ids!(mesh_cancel)) {
            self.model = None;
            self.nav_drag = None;
            self.workspace.filter.clear();
            self.view.text_input(cx, ids!(tree_filter)).set_text(cx, "");
            self.sync(cx);
            self.note(cx, "Mesh draft discarded");
            return Ok(true);
        }
        if click(ids!(mesh_export)) {
            let name = self.text(cx, ids!(mesh_name));
            cx.open_save_file_dialog(
                FileDialog::new()
                    .set_id(EXPORT)
                    .set_title("Export mesh".into())
                    .set_filename(format!("{name}.glb")),
            );
            return Ok(true);
        }
        if click(ids!(mesh_run))
            || self
                .view
                .text_input(cx, ids!(mesh_value))
                .returned(a)
                .is_some()
        {
            self.run_model_tool(cx)?;
            return Ok(true);
        }
        for (id, mode) in [
            (ids!(vertices) as &[LiveId], Mode::Vertex),
            (ids!(edges), Mode::Edge),
            (ids!(faces), Mode::Face),
        ] {
            if click(id) {
                self.activate_mode(cx, mode);
                return Ok(true);
            }
        }
        let d = self.model.as_mut().unwrap();
        if let Some(i) = self.view.drop_down(cx, ids!(mesh_parts)).selected(a) {
            if d.dirty {
                self.view
                    .drop_down(cx, ids!(mesh_parts))
                    .set_selected_item(cx, d.part);
                return Err("Apply or discard your edits before switching parts".into());
            }
            if let Some((name, mesh)) = d.parts.get(i) {
                d.state = State {
                    mesh: mesh.clone(),
                    selection: Selection::new(),
                };
                d.tess = mesh.tessellate().map_err(|e| e.to_string())?;
                d.part = i;
                d.source.name = name.clone();
                d.camera = Camera::for_mesh(mesh);
                self.view.text_input(cx, ids!(mesh_name)).set_text(cx, name);
            }
        } else if click(ids!(undo)) || click(ids!(redo)) {
            d.history(click(ids!(redo)));
        } else if click(ids!(mesh_all)) {
            d.state.selection = d.state.mesh.all(d.mode);
        } else if click(ids!(mesh_clear)) {
            d.state.selection.clear();
        } else if self.workspace.command == Some(id!(mesh_linked)) {
            d.state.selection = d.state.mesh.select_linked(d.mode, &d.state.selection);
        } else if self.workspace.command == Some(id!(mesh_invert)) {
            d.state.selection = &d.state.mesh.all(d.mode) - &d.state.selection;
        } else if click(ids!(fit_view)) {
            d.camera = Camera::for_mesh(&d.state.mesh);
        } else if click(ids!(top_view)) {
            d.camera.planar();
        } else if let Some(index) = self.view.drop_down(cx, ids!(mesh_tools)).selected(a) {
            self.select_mesh_tool(cx, index);
            return Ok(true);
        } else {
            return Ok(true);
        }
        self.model_sync(cx);
        Ok(true)
    }
    fn apply_numeric_transform(
        &mut self,
        cx: &mut Cx,
        input: &NumericTransform,
    ) -> Result<(), String> {
        let (tool, axis, amount) = input.parameters()?;
        if let Some(d) = &mut self.model {
            d.change(tool, axis, amount)?;
            d.slide = None;
            self.model_sync(cx);
        } else if input.tool == ActiveTool::Move || (input.tool == ActiveTool::Rotate && axis == 2)
        {
            let mut scene = self.editor.scene.clone();
            let object = scene
                .instances
                .iter_mut()
                .find(|o| self.selected.as_ref() == Some(&o.id))
                .ok_or("Select an object")?;
            if input.tool == ActiveTool::Move {
                object.position_m[axis] += amount;
            } else {
                object.yaw_deg += amount;
            }
            if !object.yaw_deg.is_finite() || !object.position_m.iter().all(|n| n.is_finite()) {
                return Err("The transformed pose must be finite".into());
            }
            self.commit(cx, scene);
        } else if input.tool == ActiveTool::Scale {
            // Scale about the base centre like the handle and Dimensions, so a resting object stays on its support.
            ensure_scale(amount)?;
            self.resize_selected(cx, axis_scale(axis, amount))?;
        } else {
            self.rotate_selected_axis(cx, axis, amount)?;
        }
        self.note(cx, &format!("{} applied · Undo to restore", input.name()));
        Ok(())
    }

    fn preview_numeric_transform(&self, cx: &mut Cx, input: &NumericTransform) -> Result<(), String> {
        let (tool, axis, amount) = input.parameters()?;
        let canvas = self.view.model_viewport(cx, ids!(canvas));
        if let Some(d) = &self.model {
            let mut preview = d.state.clone();
            preview.mesh.edit(&mut preview.selection, tool, axis, amount).map_err(|e| e.to_string())?;
            let tess = preview.mesh.tessellate().map_err(|e| e.to_string())?;
            if let Some(mut view) = canvas.borrow_mut() {
                view.mesh_geometry(cx, &preview.mesh, &tess, &preview.selection, d.mode);
                view.preview_pivot(cx, preview.pivot());
            }
        } else {
            let obj = self.editor.scene.instances.iter().find(|i| Some(&i.id) == self.selected.as_ref())
                .ok_or("Select an object")?;
            let mut position = obj.position_m;
            let mut yaw = obj.yaw_deg;
            if input.tool == ActiveTool::Move {
                position[axis] += amount;
            } else if input.tool == ActiveTool::Rotate && axis == 2 {
                yaw += amount;
            } else {
                let asset = self.pinned.get(&obj.asset).ok_or("The pinned asset is missing")?;
                let mut mesh = asset.mesh.clone().unwrap_or_else(|| collider_mesh(asset));
                if input.tool == ActiveTool::Scale {
                    ensure_scale(amount)?;
                    scale_from_base(&mut mesh, axis_scale(axis, amount));
                } else {
                    let mut selection = mesh.all(Mode::Face);
                    mesh.edit(&mut selection, tool, axis, amount).map_err(|e| e.to_string())?;
                }
                let tess = mesh.tessellate().map_err(|e| e.to_string())?;
                if let Some(mut view) = canvas.borrow_mut() {
                    view.preview_selected(cx, position, yaw, [1.; 3]);
                    view.preview_object_mesh(cx, &mesh, &tess);
                };
                return Ok(());
            }
            if let Some(mut view) = canvas.borrow_mut() {
                view.preview_selected(cx, position, yaw, [1.; 3]);
            }
        }
        Ok(())
    }

    fn show_numeric_transform(&mut self, cx: &mut Cx, input: NumericTransform) {
        let prompt = input.prompt();
        self.view.label(cx, ids!(transform_value)).set_text(cx, &prompt);
        self.view.widget(cx, ids!(transform_readout)).set_visible(cx, true);
        if self.preview_numeric_transform(cx, &input).is_err() {
            self.draw_frame(cx);
        }
        self.numeric_transform = Some(input);
    }

    fn numeric_key(&mut self, cx: &mut Cx, key: KeyCode) -> bool {
        let Some(mut input) = self.numeric_transform.take() else {
            return false;
        };
        let mut constrain = None;
        match key {
            KeyCode::KeyX | KeyCode::KeyY | KeyCode::KeyZ => {
                let axis = match key {
                    KeyCode::KeyX => 0,
                    KeyCode::KeyY => 1,
                    _ => 2,
                };
                input.axis = Some(axis);
                constrain = Some(axis);
                if let Some(d) = &mut self.model {
                    if let Some(slide) = &mut d.slide {
                        slide.axis = axis;
                        slide.plane = None;
                    }
                    d.axes[d.operation] = axis;
                    self.view
                        .segmented_control(cx, ids!(mesh_axis))
                        .set_selected(cx, axis);
                }
            }
            KeyCode::Backspace => {
                input.value.pop();
            }
            KeyCode::ReturnKey | KeyCode::NumpadEnter
                if input.value.is_empty() && self.modal_transform_active() =>
            {
                self.view.widget(cx, ids!(transform_readout)).set_visible(cx, false);
                let moved = self.modal_transform_moved();
                self.end_modal_transform(cx, true);
                self.note(cx, if moved { "Transform applied · Undo to restore" } else { "Transform cancelled" });
                return true;
            }
            KeyCode::ReturnKey | KeyCode::NumpadEnter => {
                match self.apply_numeric_transform(cx, &input) {
                    Ok(()) => {
                        self.view.widget(cx, ids!(transform_readout)).set_visible(cx, false);
                        return true;
                    }
                    Err(message) => {
                        self.note(cx, &message);
                        self.numeric_transform = Some(input);
                        return true;
                    }
                }
            }
            KeyCode::Escape => {
                self.end_modal_transform(cx, false);
                if let Some(d) = &mut self.model {
                    d.slide = None;
                }
                self.draw_frame(cx);
                self.view.widget(cx, ids!(transform_readout)).set_visible(cx, false);
                self.note(cx, "Transform cancelled");
                return true;
            }
            code => {
                let ch = match code {
                    KeyCode::NumpadDecimal => Some('.'),
                    KeyCode::NumpadSubtract => Some('-'),
                    _ => code.to_char(false).or_else(|| {
                        let digits = [
                            KeyCode::Numpad0,
                            KeyCode::Numpad1,
                            KeyCode::Numpad2,
                            KeyCode::Numpad3,
                            KeyCode::Numpad4,
                            KeyCode::Numpad5,
                            KeyCode::Numpad6,
                            KeyCode::Numpad7,
                            KeyCode::Numpad8,
                            KeyCode::Numpad9,
                        ];
                        digits
                            .iter()
                            .position(|k| *k == code)
                            .map(|i| (b'0' + i as u8) as char)
                    }),
                };
                let Some(c) = ch.filter(|c| c.is_ascii_digit() || matches!(c, '.' | '-')) else {
                    self.numeric_transform = Some(input);
                    return true;
                };
                if input.value.len() < 24
                    && !(c == '.' && input.value.contains('.'))
                    && !(c == '-' && !input.value.is_empty())
                {
                    input.value.push(c);
                    // A typed value overrides the pointer, as in Blender.
                    self.end_modal_transform(cx, false);
                }
            }
        }
        self.show_numeric_transform(cx, input);
        if let Some(axis) = constrain {
            self.constrain_modal_transform(cx, axis);
        }
        true
    }

    fn arm_box(&mut self, cx: &mut Cx) {
        let Some(draft) = self.model.as_mut() else { return };
        if draft.sketch.is_some() || draft.slide.is_some() { return; }
        draft.box_select = Some(BoxSelect::Armed);
        cx.set_key_focus(self.view.widget(cx, ids!(canvas)).area());
        self.workspace_sync(cx);
        self.note(cx, "Drag a box · Shift adds · Ctrl subtracts · Esc cancels");
    }

    fn box_input(&mut self, cx: &mut Cx, hit: &Hit, area: Area) -> bool {
        if matches!(hit, Hit::KeyDown(k) if k.key_code == KeyCode::KeyB && !k.modifiers.control && !k.modifiers.logo)
            && self.model.is_some() && self.numeric_transform.is_none()
        {
            self.arm_box(cx);
            return true;
        }
        let Some(draft) = self.model.as_mut() else { return false };
        let Some(gesture) = draft.box_select else { return false };
        let rect = area.rect(cx);
        let point = |p: Vec2d| gpu::logical_point(rect, dvec2(
            p.x.clamp(rect.pos.x, rect.pos.x + rect.size.x),
            p.y.clamp(rect.pos.y, rect.pos.y + rect.size.y),
        ));
        let mut overlay = None;
        let mut finished = false;
        match (hit, gesture) {
            (Hit::FingerDown(e), _) if e.is_primary_hit() && !e.modifiers.alt => {
                let start = point(e.abs);
                draft.box_select = Some(BoxSelect::Drag { start, add: e.modifiers.shift, subtract: e.modifiers.control });
                overlay = Some([start, start]);
            }
            (Hit::FingerMove(e), BoxSelect::Drag {start, ..}) => overlay = Some([start, point(e.abs)]),
            (Hit::FingerUp(e), BoxSelect::Drag {..}) if e.cancelled => finished = true,
            (Hit::FingerUp(e), BoxSelect::Drag {start, add, subtract}) => {
                let chosen = dorobot_studio_core::survey::scene::viewport::box_select_components(
                    &draft.state.mesh, &draft.tess, draft.camera, draft.mode, [start, point(e.abs)],
                );
                if subtract {
                    draft.state.selection.retain(|component| !chosen.contains(component));
                } else if add {
                    draft.state.selection.extend(chosen);
                } else {
                    draft.state.selection = chosen;
                }
                finished = true;
            }
            (Hit::KeyDown(k), _) if k.key_code == KeyCode::Escape => finished = true,
            (Hit::KeyFocusLost(_), _) => finished = true,
            _ => return false,
        }
        if finished { draft.box_select = None; }
        if let Some(mut view) = self.view.model_viewport(cx, ids!(canvas)).borrow_mut() {
            view.set_marquee(cx, overlay);
        }
        if finished {
            self.model_sync(cx);
            self.show_shortcuts(cx);
        }
        true
    }

    pub(super) fn viewport_input(&mut self, cx: &mut Cx, hit: &Hit, area: Area) -> bool {
        if self.box_input(cx, hit, area) { return true; }
        let mut camera = self
            .model
            .as_ref()
            .map(|d| d.camera)
            .unwrap_or_else(|| self.camera());
        if matches!(hit, Hit::FingerDown(_) | Hit::KeyFocusLost(_)) {
            if self.numeric_transform.take().is_some() {
                self.view.widget(cx, ids!(transform_readout)).set_visible(cx, false);
                self.draw_frame(cx);
            }
            if matches!(hit, Hit::KeyFocusLost(_)) {
                if let Some(d) = &mut self.model {
                    if d.slide.as_ref().is_some_and(|s| !s.start[0].is_finite()) {
                        d.slide = None;
                    }
                }
            }
        }
        if let Hit::KeyDown(k) = hit {
            if k.key_code == KeyCode::KeyA && k.modifiers.shift && !k.modifiers.control
                && !k.modifiers.logo && !k.modifiers.alt && self.model.is_none()
                && self.numeric_transform.is_none() && !self.review_active()
            {
                self.open_add_search(cx);
                return true;
            }
            if k.key_code == KeyCode::KeyM
                && self.model.is_none()
                && self.numeric_transform.is_none()
                && !k.modifiers.logo
                && !k.modifiers.control
            {
                self.open_collection(cx);
                return true;
            }
            if self.numeric_transform.is_some() && (k.modifiers.logo || k.modifiers.control) && k.key_code == KeyCode::KeyZ {
                return self.numeric_key(cx, KeyCode::Escape);
            }
            if !k.modifiers.logo && !k.modifiers.control && self.numeric_key(cx, k.key_code) {
                return true;
            }
            match k.key_code {
                KeyCode::KeyG | KeyCode::KeyR | KeyCode::KeyS
                    if self.model.is_none() && !k.modifiers.logo && !k.modifiers.control =>
                {
                    self.workspace.tool = match k.key_code {
                        KeyCode::KeyG => ActiveTool::Move,
                        KeyCode::KeyR => ActiveTool::Rotate,
                        _ => ActiveTool::Scale,
                    };
                    self.workspace_sync(cx);
                    let mode = self.workspace.tool;
                    let input = NumericTransform {
                        tool: mode,
                        axis: (mode == ActiveTool::Rotate).then_some(2),
                        value: String::new(),
                    };
                    self.show_numeric_transform(cx, input);
                    self.begin_modal_transform();
                    return true;
                }
                KeyCode::Numpad5 if !k.modifiers.logo && !k.modifiers.control => {
                    self.toggle_projection(cx);
                    return true;
                }
                KeyCode::NumpadDivide | KeyCode::Slash
                    if self.model.is_none() && !k.modifiers.logo && !k.modifiers.control =>
                {
                    self.toggle_local_view(cx);
                    return true;
                }
                KeyCode::Numpad1 | KeyCode::Numpad3 | KeyCode::Numpad7 if !k.modifiers.logo => {
                    let (axis, positive) = match k.key_code {
                        KeyCode::Numpad1 => (1, false),
                        KeyCode::Numpad3 => (0, true),
                        _ => (2, true),
                    };
                    camera.align_axis(axis, positive ^ k.modifiers.control);
                    self.update_model_camera(cx, camera);
                    return true;
                }
                KeyCode::KeyF | KeyCode::NumpadDecimal
                    if !k.modifiers.logo && !k.modifiers.control =>
                {
                    self.frame_selection(cx);
                    return true;
                }
                KeyCode::Tab => {
                    if let Err(e) = self.switch_mode(cx) {
                        self.note(cx, &e);
                    }
                    return true;
                }
                KeyCode::KeyT => {
                    self.workspace.shelf_hidden = !self.workspace.shelf_hidden;
                    self.workspace_sync(cx);
                    return true;
                }
                KeyCode::KeyN => {
                    self.workspace.side_hidden = !self.workspace.side_hidden;
                    self.workspace_sync(cx);
                    return true;
                }
                _ => {}
            }
        }
        if let Hit::FingerDown(e) = hit {
            let rect = area.rect(cx);
            if e.is_primary_hit() && !e.modifiers.alt {
                if let Some((axis, positive)) =
                    gpu::compass_hit(camera, rect.size.x, e.abs - rect.pos)
                {
                    cx.set_key_focus(area);
                    camera.align_axis(axis, positive);
                    self.update_model_camera(cx, camera);
                    return true;
                }
            }
        }
        match hit {
            Hit::FingerDown(e)
                if e.modifiers.alt
                    || matches!(
                        e.device,
                        DigitDevice::Mouse {
                            button: MouseButton::MIDDLE
                        }
                    )
                    || matches!(self.workspace.tool, ActiveTool::Orbit | ActiveTool::Pan) =>
            {
                if let Some(p) = self.pixel(cx, e.abs) {
                    cx.set_key_focus(area);
                    self.nav_drag = Some((
                        p,
                        e.modifiers.shift || self.workspace.tool == ActiveTool::Pan,
                    ));
                }
                return true;
            }
            Hit::FingerMove(e) if self.nav_drag.is_some() => {
                let Some(p) = self.pixel(cx, e.abs) else {
                    return true;
                };
                let (last, pan) = self
                    .nav_drag
                    .replace((p, self.nav_drag.unwrap().1))
                    .unwrap();
                let (dx, dy) = (p[0] - last[0], p[1] - last[1]);
                if pan {
                    camera.pan(dx, dy);
                } else {
                    camera.orbit(dx, dy);
                }
            }
            Hit::FingerUp(_) if self.nav_drag.is_some() => {
                self.nav_drag = None;
                return true;
            }
            Hit::FingerScroll(e) => camera.zoom((-e.scroll.y / 32.).clamp(-3., 3.)),
            _ => {
                if self.model.is_none() {
                    return false;
                }
                if let Err(msg) = self.mesh_input(cx, hit, area) {
                    self.note(cx, &msg);
                }
                return true;
            }
        }
        self.update_model_camera(cx, camera);
        true
    }

    pub(super) fn toggle_projection(&mut self, cx: &mut Cx) {
        let camera = self
            .model
            .as_ref()
            .map(|d| d.camera)
            .unwrap_or_else(|| self.camera());
        self.update_model_camera(cx, camera.with_perspective(!camera.is_perspective()));
    }

    pub(super) fn update_model_camera(&mut self, cx: &mut Cx, camera: Camera) {
        self.update_viewport_context(cx, camera);
        if let Some(d) = &mut self.model {
            d.camera = camera;
        } else {
            self.top = camera.view_direction()[2] > 1. - 1e-8;
            self.scene_camera = Some(camera);
        }
        if let Some(mut v) = self.view.model_viewport(cx, ids!(canvas)).borrow_mut() {
            v.camera(cx, camera);
        }
    }
    fn finish_sketch(&mut self, cx: &mut Cx) -> Result<(), String> {
        let d = self.model.as_mut().unwrap();
        let points = d.sketch.as_ref().ok_or("Start a face first")?;
        let mut next = d.state.clone();
        let id = next.mesh.add_polygon(points).map_err(|e| e.to_string())?;
        let tess = next.mesh.tessellate().map_err(|e| e.to_string())?;
        next.selection = Selection::from([Element::Face(id)]);
        let old = std::mem::replace(&mut d.state, next);
        d.remember(old);
        d.mode = Mode::Face;
        d.tess = tess;
        d.sketch = None;
        self.model_sync(cx);
        self.note(cx, "Face created");
        Ok(())
    }
    /// Update the mesh for a slide started by a handle, a click-drag or a pointer-following G, R or S.
    pub(super) fn slide_to(&mut self, cx: &mut Cx, p: [f64; 2]) -> Result<(), String> {
        let d = self.model.as_mut().unwrap();
        if let Some(slide) = &d.slide {
            if !slide.start[0].is_finite() {
                return Ok(());
            }
            let mut next = slide.before.clone();
            let snap = |v: f64| if self.grid && slide.tool == 0 { (v / 0.1).round() * 0.1 } else { v };
            if let Some(normal) = slide.plane {
                let Some(pivot) = slide.before.pivot() else { return Ok(()) };
                let Some(delta) = d.camera.plane_delta(pivot, normal, slide.start, p) else { return Ok(()) };
                let delta = delta.map(snap);
                for vertex in next.mesh.selected_vertices(&next.selection) {
                    for k in 0..3 { next.mesh.vertices[vertex][k] += delta[k]; }
                }
            } else {
                let screen = p[0] - slide.start[0] - (p[1] - slide.start[1]);
                let amount = match slide.tool {
                    0 => {
                        let Some(pivot) = slide.before.pivot() else {
                            return Ok(());
                        };
                        // The Normal arrow measures the pointer along the same normal the move follows.
                        let direction = if slide.axis == 3 {
                            slide.before.mesh.selection_normal(&slide.before.selection).map(|n| n.to_array())
                        } else {
                            None
                        }
                        .unwrap_or_else(|| std::array::from_fn(|k| if k == slide.axis.min(2) { 1. } else { 0. }));
                        let (a, b) = d.camera.vector_handle(pivot, direction);
                        if (a[0] - b[0]).hypot(a[1] - b[1]) < 1. {
                            screen * 0.003
                        } else {
                            d.camera.direction_distance_at(pivot, direction, slide.start, p)
                        }
                    }
                    1 => screen * 0.6,
                    _ => (screen / 120.).exp(),
                };
                let amount = snap(amount);
                let tool = match slide.tool {
                    0 => Tool::Move,
                    1 => Tool::Rotate,
                    _ => Tool::Scale,
                };
                next.mesh
                    .edit(&mut next.selection, tool, slide.axis, amount)
                    .map_err(|e| e.to_string())?;
            }
            if let Ok(tess) = next.mesh.tessellate() {
                d.state = next;
                d.tess = tess;
                self.draw_frame(cx);
            }
        }
        Ok(())
    }

    /// Whether G, R or S in Edit Mode is following the pointer.
    pub(super) fn modal_slide_active(&self) -> bool {
        self.model.as_ref().is_some_and(|d| d.slide.as_ref().is_some_and(|slide| slide.modal))
    }

    /// Whether a pointer-following Edit Mode slide has changed the mesh yet.
    pub(super) fn modal_slide_moved(&self) -> bool {
        self.model.as_ref().is_some_and(|d| {
            d.slide.as_ref().is_some_and(|slide| slide.modal && d.state.mesh != slide.before.mesh)
        })
    }

    /// Confirm or cancel a pointer-following Edit Mode slide. Returns whether one was active.
    pub(super) fn end_modal_slide(&mut self, cx: &mut Cx, confirm: bool) -> bool {
        let Some(d) = self.model.as_mut() else { return false };
        let Some(slide) = d.slide.take_if(|slide| slide.modal) else { return false };
        if !confirm {
            d.state = slide.before;
            if let Ok(tess) = d.state.mesh.tessellate() {
                d.tess = tess;
            }
        } else if d.state.mesh != slide.before.mesh {
            d.remember(slide.before);
        }
        self.model_sync(cx);
        true
    }

    fn mesh_input(&mut self, cx: &mut Cx, hit: &Hit, area: Area) -> Result<(), String> {
        match hit {
            Hit::FingerDown(e) => {
                let Some([x, y]) = self.pixel(cx, e.abs) else {
                    return Ok(());
                };
                cx.set_key_focus(area);
                if self.model.as_ref().unwrap().sketch.is_some() {
                    let z = self.number(cx, ids!(sketch_z), "drawing plane height")?;
                    let d = self.model.as_mut().unwrap();
                    let hit = d.pick(Mode::Vertex, x, y);
                    let point = if let Some(Element::Vertex(i)) = hit {
                        (Some(i), d.state.mesh.vertices[i])
                    } else {
                        if d.camera.view_direction()[2].abs() < 1e-6 {
                            return Err(
                                "Orbit or use Top view to place a corner on the drawing plane"
                                    .into(),
                            );
                        }
                        let [a, b] = d
                            .camera
                            .plane_hit(x, y, z)
                            .ok_or("Choose a point on the visible drawing plane")?;
                        (None, [a, b, z])
                    };
                    let pts = d.sketch.as_mut().unwrap();
                    if pts.last() != Some(&point) {
                        pts.push(point);
                    }
                    self.draw_frame(cx);
                    return Ok(());
                }
                let constraint = self.gizmo_constraint(cx);
                let d = self.model.as_mut().unwrap();
                if let Some(drag) = &mut d.slide {
                    drag.start = [x, y];
                    return Ok(());
                }
                let transform = match self.workspace.tool {
                    ActiveTool::Move => Some(0),
                    ActiveTool::Rotate => Some(1),
                    ActiveTool::Scale => Some(2),
                    _ => None,
                };
                if !e.modifiers.shift {
                    if let Some(part) = d
                        .pivot()
                        .and_then(|p| gpu::gizmo_hit(d.camera, p, x, y, self.workspace.tool, true, 0., constraint))
                    {
                        let (axis, plane) = match part {
                            gpu::GizmoPart::Axis(k) => (k, None),
                            gpu::GizmoPart::Plane(k) => (k, Some(k)),
                            gpu::GizmoPart::Uniform => (3, None),
                        };
                        d.slide = Some(Slide {
                            before: d.state.clone(),
                            start: [x, y],
                            tool: transform.unwrap_or(0),
                            axis,
                            plane,
                            modal: false,
                        });
                        return Ok(());
                    }
                }
                let hit = d.pick(d.mode, x, y);
                if !e.modifiers.shift {
                    d.state.selection.clear();
                }
                if let Some(v) = hit {
                    if !d.state.selection.insert(v.clone()) && e.modifiers.shift {
                        d.state.selection.remove(&v);
                    }
                    if let Some(tool) = transform.filter(|_| !e.modifiers.shift) {
                        d.slide = Some(Slide {
                            start: [x, y],
                            before: d.state.clone(),
                            tool,
                            axis: if tool == 2 { 3 } else { 2 },
                            plane: (tool == 0).then(|| d.camera.grid_normal()),
                            modal: false,
                        });
                    }
                }
                self.model_sync(cx);
            }
            Hit::FingerMove(e) => {
                if let Some(p) = self.pixel(cx, e.abs) {
                    self.slide_to(cx, p)?;
                }
            }
            Hit::FingerUp(e) => {
                let d = self.model.as_mut().unwrap();
                if let Some(slide) = d.slide.take() {
                    if e.cancelled {
                        d.state = slide.before;
                        d.tess = d.state.mesh.tessellate().map_err(|e| e.to_string())?;
                    } else if d.state.mesh != slide.before.mesh {
                        d.remember(slide.before);
                    }
                    self.model_sync(cx);
                }
            }
            Hit::KeyDown(k) => {
                let d = self.model.as_mut().unwrap();
                match k.key_code {
                    KeyCode::Backspace if d.sketch.is_some() => {
                        d.sketch.as_mut().unwrap().pop();
                    }
                    _ if d.sketch.is_some()
                        && !matches!(k.key_code, KeyCode::ReturnKey | KeyCode::Escape) =>
                    {
                        return Ok(());
                    }
                    KeyCode::KeyZ if k.modifiers.logo || k.modifiers.control => {
                        d.history(k.modifiers.shift)
                    }
                    KeyCode::ReturnKey if d.sketch.is_some() => {
                        self.finish_sketch(cx)?;
                        return Ok(());
                    }
                    KeyCode::Escape if d.sketch.is_some() => {
                        d.sketch = None;
                    }
                    KeyCode::Escape => {
                        if let Some(slide) = d.slide.take() {
                            d.state = slide.before;
                            d.tess = d.state.mesh.tessellate().map_err(|e| e.to_string())?;
                        } else {
                            d.state.selection.clear();
                        }
                    }
                    KeyCode::KeyJ if k.modifiers.alt && d.mode == Mode::Face => {
                        self.set_mesh_operation(cx, 18);
                        self.run_model_tool(cx)?;
                        return Ok(());
                    }
                    KeyCode::KeyA => d.state.selection = d.state.mesh.all(d.mode),
                    KeyCode::KeyL if k.modifiers.control => {
                        d.state.selection = d.state.mesh.select_linked(d.mode, &d.state.selection);
                    }
                    KeyCode::KeyI if k.modifiers.control => {
                        d.state.selection = &d.state.mesh.all(d.mode) - &d.state.selection;
                    }
                    KeyCode::KeyX | KeyCode::KeyY | KeyCode::KeyZ if d.slide.is_some() => {
                        let axis = match k.key_code {
                            KeyCode::KeyX => 0,
                            KeyCode::KeyY => 1,
                            _ => 2,
                        };
                        if let Some(slide) = &mut d.slide { slide.axis = axis; slide.plane = None; }
                        self.view
                            .segmented_control(cx, ids!(mesh_axis))
                            .set_selected(cx, axis);
                    }
                    KeyCode::KeyG | KeyCode::KeyR | KeyCode::KeyS
                        if !d.state.selection.is_empty() =>
                    {
                        let tool = match k.key_code {
                            KeyCode::KeyG => 0,
                            KeyCode::KeyR => 1,
                            _ => 2,
                        };
                        let amount = self.view.text_input(cx, ids!(mesh_value));
                        let axis = self.view.segmented_control(cx, ids!(mesh_axis));
                        d.set_operation(cx, amount, axis, tool);
                        self.view
                            .drop_down(cx, ids!(mesh_tools))
                            .set_selected_item(cx, tool);
                        let axis = self
                            .view
                            .segmented_control(cx, ids!(mesh_axis))
                            .borrow()
                            .map_or(2, |control| control.selected);
                        let rot_axis = edit_rotation_axis(axis);
                        // Over the viewport the slide follows the pointer, as in Blender: a move starts
                        // free in the grid plane, a scale uniform and a rotation about the chosen axis.
                        let pointer = self.pointer;
                        d.slide = Some(Slide {
                            before: d.state.clone(),
                            start: pointer.unwrap_or([f64::NAN; 2]),
                            tool,
                            axis: if tool == 2 && pointer.is_some() {
                                3
                            } else if tool == 1 {
                                rot_axis
                            } else {
                                axis
                            },
                            plane: (tool == 0 && pointer.is_some()).then(|| d.camera.grid_normal()),
                            modal: pointer.is_some(),
                        });
                        let active = match tool {
                            1 => ActiveTool::Rotate,
                            2 => ActiveTool::Scale,
                            _ => ActiveTool::Move,
                        };
                        let input = NumericTransform {
                            tool: active,
                            axis: match active {
                                ActiveTool::Rotate => Some(rot_axis),
                                _ => None,
                            },
                            value: String::new(),
                        };
                        self.show_numeric_transform(cx, input);
                    }
                    KeyCode::Key1 | KeyCode::Key2 | KeyCode::Key3 => {
                        let mode = match k.key_code {
                            KeyCode::Key1 => Mode::Vertex,
                            KeyCode::Key2 => Mode::Edge,
                            _ => Mode::Face,
                        };
                        self.activate_mode(cx, mode);
                        return Ok(());
                    }
                    KeyCode::Backspace | KeyCode::Delete => d.change(Tool::Delete, 0, 0.)?,
                    KeyCode::KeyE | KeyCode::KeyI => {
                        let tool = if k.key_code == KeyCode::KeyE { 3 } else { 4 };
                        self.set_mesh_operation(cx, tool);
                        self.run_model_tool(cx)?;
                        return Ok(());
                    }
                    _ => return Ok(()),
                }
                self.model_sync(cx);
            }
            _ => {}
        }
        Ok(())
    }
}

/// Scale a placed object's mesh about the centre of its base, the point that rests on a support.
fn scale_from_base(mesh: &mut Mesh, scale: [f64; 3]) {
    let (lo, hi) = mesh.bounds();
    let anchor = [(lo[0] + hi[0]) * 0.5, (lo[1] + hi[1]) * 0.5, lo[2]];
    for vertex in &mut mesh.vertices {
        for k in 0..3 {
            vertex[k] = anchor[k] + (vertex[k] - anchor[k]) * scale[k];
        }
    }
}

fn axis_scale(axis: usize, amount: f64) -> [f64; 3] {
    let mut scale = [1.; 3];
    match scale.get_mut(axis) {
        Some(k) => *k = amount,
        None => scale = [amount; 3],
    }
    scale
}

fn ensure_scale(amount: f64) -> Result<(), String> {
    // A negative factor would turn the mesh inside out. Mirror flips it explicitly.
    if amount > 1e-9 { Ok(()) } else { Err("Enter a positive scale factor".into()) }
}

/// Rotation axis used consistently by Edit Mode pointer slide, numeric entry, and prompt.
fn edit_rotation_axis(selected: usize) -> usize {
    selected.min(2)
}

/// Choose a floor position `[x, y]` for an axis-aligned (`yaw = 0`) asset with local bounds `[lo, hi]`
/// that stays within the room walls AND clears the robot's registered start box at the final position.
fn place_within_room_clear_of_robot(
    desired: [f64; 2],
    lo: [f64; 3],
    hi: [f64; 3],
    room: [f64; 2],
    robot_xy_yaw: [f64; 3],
) -> [f64; 2] {
    let min_p = [-room[0] * 0.5 - lo[0], -room[1] * 0.5 - lo[1]];
    let max_p = [room[0] * 0.5 - hi[0], room[1] * 0.5 - hi[1]];
    let center_mid = [-(lo[0] + hi[0]) * 0.5, -(lo[1] + hi[1]) * 0.5];
    let clamp_walls = |q: [f64; 2]| -> [f64; 2] {
        std::array::from_fn(|k| {
            let v = if q[k].is_finite() { q[k] } else { 0. };
            if min_p[k] <= max_p[k] {
                v.clamp(min_p[k], max_p[k])
            } else {
                center_mid[k]
            }
        })
    };
    let in_walls = |q: [f64; 2]| -> bool {
        (0..2).all(|k| {
            if min_p[k] <= max_p[k] {
                q[k] >= min_p[k] - 1e-9 && q[k] <= max_p[k] + 1e-9
            } else {
                (q[k] - center_mid[k]).abs() <= 1e-9
            }
        })
    };

    let p0 = clamp_walls(desired);
    let mid = [(lo[0] + hi[0]) * 0.5, (lo[1] + hi[1]) * 0.5];
    let oh = [(hi[0] - lo[0]).abs() * 0.5, (hi[1] - lo[1]).abs() * 0.5];
    let [rx, ry, heading] = robot_xy_yaw;
    let (s, c) = heading.to_radians().sin_cos();

    // Exact 2D Separating Axis Theorem clearance between the yaw=0 object AABB and the
    // robot's oriented start box (`ROBOT_START_FOOTPRINT_M` + symmetric `margin`).
    let clearance = |q: [f64; 2], margin: f64| -> f64 {
        let rh = [
            ROBOT_START_FOOTPRINT_M[0] * 0.5 + margin,
            ROBOT_START_FOOTPRINT_M[1] * 0.5 + margin,
        ];
        let dx = (q[0] + mid[0]) - rx;
        let dy = (q[1] + mid[1]) - ry;
        let sep_wx = dx.abs() - (oh[0] + rh[0] * c.abs() + rh[1] * s.abs());
        let sep_wy = dy.abs() - (oh[1] + rh[0] * s.abs() + rh[1] * c.abs());
        let lx = c * dx + s * dy;
        let ly = -s * dx + c * dy;
        let sep_rx = lx.abs() - (oh[0] * c.abs() + oh[1] * s.abs() + rh[0]);
        let sep_ry = ly.abs() - (oh[0] * s.abs() + oh[1] * c.abs() + rh[1]);
        sep_wx.max(sep_wy).max(sep_rx).max(sep_ry)
    };

    if clearance(p0, 0.05) >= -1e-9 {
        return p0;
    }

    let front_score = |q: [f64; 2]| -> f64 {
        let dx = (q[0] + mid[0]) - rx;
        let dy = (q[1] + mid[1]) - ry;
        c * dx + s * dy
    };

    let build_candidates = |margin: f64| -> Vec<[f64; 2]> {
        let rh = [
            ROBOT_START_FOOTPRINT_M[0] * 0.5 + margin,
            ROBOT_START_FOOTPRINT_M[1] * 0.5 + margin,
        ];
        let wx_req = oh[0] + rh[0] * c.abs() + rh[1] * s.abs();
        let wy_req = oh[1] + rh[0] * s.abs() + rh[1] * c.abs();
        let rx_req = oh[0] * c.abs() + oh[1] * s.abs() + rh[0];
        let ry_req = oh[0] * s.abs() + oh[1] * c.abs() + rh[1];
        let dx0 = (p0[0] + mid[0]) - rx;
        let dy0 = (p0[1] + mid[1]) - ry;
        let lx0 = c * dx0 + s * dy0;
        let ly0 = -s * dx0 + c * dy0;

        let mut list = Vec::with_capacity(28);
        // Push out along world X/Y from both the clamped view centre and the robot centre.
        for base_y in [p0[1], clamp_walls([p0[0], ry - mid[1]])[1]] {
            list.push([rx + wx_req - mid[0], base_y]);
            list.push([rx - wx_req - mid[0], base_y]);
        }
        for base_x in [p0[0], clamp_walls([rx - mid[0], p0[1]])[0]] {
            list.push([base_x, ry + wy_req - mid[1]]);
            list.push([base_x, ry - wy_req - mid[1]]);
        }
        // Push out along the robot's local forward/lateral axes (both exact and wall-clamped).
        for (lx, ly) in [
            (rx_req, ly0),
            (-rx_req, ly0),
            (lx0, ry_req),
            (lx0, -ry_req),
            (rx_req, 0.),
            (-rx_req, 0.),
            (0., ry_req),
            (0., -ry_req),
        ] {
            let world = [rx + c * lx - s * ly - mid[0], ry + s * lx + c * ly - mid[1]];
            list.push(world);
            list.push(clamp_walls(world));
        }
        // Wall corners and edge projections (always inside walls).
        let x_lo = clamp_walls([min_p[0], p0[1]])[0];
        let x_hi = clamp_walls([max_p[0], p0[1]])[0];
        let y_lo = clamp_walls([p0[0], min_p[1]])[1];
        let y_hi = clamp_walls([p0[0], max_p[1]])[1];
        list.extend_from_slice(&[
            [x_lo, y_lo],
            [x_hi, y_lo],
            [x_lo, y_hi],
            [x_hi, y_hi],
            [x_lo, p0[1]],
            [x_hi, p0[1]],
            [p0[0], y_lo],
            [p0[0], y_hi],
        ]);
        list
    };

    // First look for a position strictly inside the walls AND clear of the robot start.
    for margin in [0.05, 0.005] {
        let mut best: Option<([f64; 2], f64, f64)> = None;
        for cand in build_candidates(margin) {
            if !in_walls(cand) || clearance(cand, margin) < -1e-9 {
                continue;
            }
            let dist = (cand[0] - p0[0]).hypot(cand[1] - p0[1]);
            let front = front_score(cand);
            let better = match best {
                None => true,
                Some((_, best_dist, best_front)) => {
                    dist + 1e-4 < best_dist || ((dist - best_dist).abs() <= 1e-4 && front > best_front)
                }
            };
            if better {
                best = Some((cand, dist, front));
            }
        }
        if let Some((pos, _, _)) = best {
            return pos;
        }
    }

    // If the object is too large relative to the room to avoid the robot start anywhere inside
    // the walls, never place it outside the walls — maximize clearance inside the room bounds.
    let mut fallback = p0;
    let mut best_clear = clearance(p0, 0.0);
    for cand in build_candidates(0.0).into_iter().map(clamp_walls) {
        let sep = clearance(cand, 0.0);
        if sep > best_clear + 1e-9 {
            best_clear = sep;
            fallback = cand;
        }
    }
    fallback
}

/// The plan footprint the simulator keeps clear at the robot's start pose (`tools/aisle_workbench/authored_scene.py`).
const ROBOT_START_FOOTPRINT_M: [f64; 2] = [0.58, 0.62];

/// The Outliner collection for one part of a multi-part room import: the room shell, furniture standing on
/// the floor, or objects resting on something else. Uses only geometry, so any room model groups the same way.
pub(super) fn import_collection(size: [f64; 3], position: [f64; 3], room: [f64; 2]) -> &'static str {
    let span = [size[0] / room[0].max(1e-6), size[1] / room[1].max(1e-6)];
    let thin = size[0].min(size[1]) <= 0.3;
    if (span[0] >= 0.8 && span[1] >= 0.8) || ((span[0] >= 0.8 || span[1] >= 0.8) && thin) {
        "Room"
    } else if position[2] < 0.05 {
        "Furniture"
    } else {
        "Objects"
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn assert_inside_room(pos: [f64; 2], lo: [f64; 3], hi: [f64; 3], room: [f64; 2]) {
        assert!(
            pos[0] + lo[0] >= -room[0] * 0.5 - 1e-6 && pos[0] + hi[0] <= room[0] * 0.5 + 1e-6,
            "X bounds [{}, {}] exceed room ±{}",
            pos[0] + lo[0],
            pos[0] + hi[0],
            room[0] * 0.5
        );
        assert!(
            pos[1] + lo[1] >= -room[1] * 0.5 - 1e-6 && pos[1] + hi[1] <= room[1] * 0.5 + 1e-6,
            "Y bounds [{}, {}] exceed room ±{}",
            pos[1] + lo[1],
            pos[1] + hi[1],
            room[1] * 0.5
        );
    }

    fn clear_of_robot_box(pos: [f64; 2], lo: [f64; 3], hi: [f64; 3], robot: [f64; 3]) -> bool {
        let mid = [(lo[0] + hi[0]) * 0.5, (lo[1] + hi[1]) * 0.5];
        let oh = [(hi[0] - lo[0]) * 0.5, (hi[1] - lo[1]) * 0.5];
        let rh = [ROBOT_START_FOOTPRINT_M[0] * 0.5, ROBOT_START_FOOTPRINT_M[1] * 0.5];
        let (s, c) = robot[2].to_radians().sin_cos();
        let dx = pos[0] + mid[0] - robot[0];
        let dy = pos[1] + mid[1] - robot[1];
        let sep_wx = dx.abs() - (oh[0] + rh[0] * c.abs() + rh[1] * s.abs());
        let sep_wy = dy.abs() - (oh[1] + rh[0] * s.abs() + rh[1] * c.abs());
        let lx = c * dx + s * dy;
        let ly = -s * dx + c * dy;
        let sep_rx = lx.abs() - (oh[0] * c.abs() + oh[1] * s.abs() + rh[0]);
        let sep_ry = ly.abs() - (oh[0] * s.abs() + oh[1] * c.abs() + rh[1]);
        sep_wx.max(sep_wy).max(sep_rx).max(sep_ry) > 0.0
    }

    #[test]
    fn place_at_centre_keeps_324cm_worktable_inside_3x5_room_and_clear_of_robot() {
        let room = [3.0, 5.0];
        let lo = [-0.54, -1.62, 0.0];
        let hi = [0.54, 1.62, 0.90];
        let robot = [0.0, 0.0, 0.0];
        let pos = place_within_room_clear_of_robot([0.0, 0.0], lo, hi, room, robot);
        assert_inside_room(pos, lo, hi, room);
        assert!(clear_of_robot_box(pos, lo, hi, robot), "pos {pos:?} overlaps robot start");
    }

    #[test]
    fn place_at_centre_respects_walls_with_rotated_robot_and_asymmetric_bounds() {
        let room = [4.0, 4.0];
        let lo = [-0.20, -0.80, 0.0];
        let hi = [0.60, 0.40, 0.85];
        let robot = [0.3, -0.2, 45.0];
        let pos = place_within_room_clear_of_robot([0.3, -0.2], lo, hi, room, robot);
        assert_inside_room(pos, lo, hi, room);
        assert!(clear_of_robot_box(pos, lo, hi, robot), "pos {pos:?} overlaps rotated robot start");
    }

    #[test]
    fn place_at_centre_never_pushes_oversized_object_through_walls() {
        let room = [3.0, 5.0];
        let lo = [-1.40, -2.40, 0.0];
        let hi = [1.40, 2.40, 0.90];
        let pos = place_within_room_clear_of_robot([0.0, 0.0], lo, hi, room, [0.0, 0.0, 0.0]);
        assert_inside_room(pos, lo, hi, room);
    }

    #[test]
    fn edit_mode_rotation_axis_matches_prompt_and_numeric_parameters() {
        for (selected, label) in [(0, "Rotate · X"), (1, "Rotate · Y"), (2, "Rotate · Z")] {
            let axis = edit_rotation_axis(selected);
            let input = NumericTransform {
                tool: ActiveTool::Rotate,
                axis: Some(axis),
                value: "30".into(),
            };
            assert!(input.prompt().starts_with(label), "prompt was {}", input.prompt());
            let (tool, parsed_axis, amount) = input.parameters().unwrap();
            assert!(matches!(tool, Tool::Rotate));
            assert_eq!(parsed_axis, selected);
            assert!((amount - 30.0).abs() < 1e-9);
        }
        assert_eq!(edit_rotation_axis(3), 2);
    }
}
