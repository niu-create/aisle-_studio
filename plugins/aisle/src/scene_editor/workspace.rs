//! The native modeling workspace. The Outliner and viewport share instance IDs.
use super::*;
use dorobot_studio_core::survey::mesh::Mode;

#[derive(Clone, Copy)]
enum AddMenuItem {
    Template(usize),
    Primitive(usize),
    Command(LiveId),
    BrowseAssets,
    FindAsset,
}

const ADD_MENU_ITEMS: [(&str, AddMenuItem); 16] = [
    (templates::LABELS[0], AddMenuItem::Template(0)),
    (templates::LABELS[1], AddMenuItem::Template(1)),
    (templates::LABELS[2], AddMenuItem::Template(2)),
    (templates::LABELS[3], AddMenuItem::Template(3)),
    ("Cube", AddMenuItem::Primitive(0)),
    ("Plane", AddMenuItem::Primitive(1)),
    ("Cylinder", AddMenuItem::Primitive(2)),
    ("UV sphere", AddMenuItem::Primitive(3)),
    ("Import mesh…", AddMenuItem::Command(live_id!(mesh_import))),
    ("Room from photo…", AddMenuItem::Command(live_id!(photo_import))),
    ("Tabletop from photo or RGB-D…", AddMenuItem::Command(live_id!(tabletop_photo))),
    ("Browse assets…", AddMenuItem::BrowseAssets),
    ("Find and place…    Shift A", AddMenuItem::FindAsset),
    ("Nano training room with red cube", AddMenuItem::Command(live_id!(nano_training_room))),
    ("Update tabletop object…", AddMenuItem::Command(live_id!(update_workcell))),
    ("Save workcell as…", AddMenuItem::Command(live_id!(save_workcell))),
];

#[derive(Clone, Copy, Default, Eq, PartialEq)]
pub(super) enum ActiveTool {
    #[default]
    Select,
    Move,
    Rotate,
    Scale,
    Orbit,
    Pan,
}
#[derive(Clone, Copy, Default, Eq, PartialEq)]
pub(super) enum Properties {
    #[default]
    Object,
    Assets,
    Scene,
}
#[derive(Clone, Copy, Eq, Hash, PartialEq)]
enum OutlinerGroup<'a> {
    Named(&'a str),
    Assembly(&'a str),
}
impl<'a> OutlinerGroup<'a> {
    fn of(o: &'a dorobot_studio_core::survey::scene::Instance) -> Option<Self> {
        o.collection
            .as_deref()
            .map(Self::Named)
            .or_else(|| o.assembly.as_deref().map(Self::Assembly))
    }
    fn key(self) -> String {
        match self {
            Self::Named(name) => format!("collection:{name}"),
            Self::Assembly(id) => format!("assembly:{id}"),
        }
    }
}
enum TreeItem {
    Group {
        key: String,
        label: String,
        closed: bool,
        all_hidden: bool,
    },
    Object(usize),
    MeshData(usize),
}
#[derive(Default)]
pub(super) struct Workspace {
    pub tool: ActiveTool,
    pub properties: Properties,
    flat_shading: bool,
    hide_shadows: bool,
    hide_floor_grid: bool,
    document_layout: Option<(u16, bool)>,
    header_wrapped: bool,
    /// The Object Mode tool to return to when Edit Mode closes.
    pub(super) object_tool: Option<ActiveTool>,
    preferred_side_width: Option<f64>,
    actual_side_width: Option<f64>,
    stacked_coordinates: bool,
    collection_for: Option<String>,
    pub selected_bounds: Option<([f64; 3], [f64; 3])>,
    pub tree_closed: bool,
    tree_options_open: bool,
    tree_visibility: usize,
    pick_column: bool,
    pose_closed: bool,
    placement_open: bool,
    size_closed: bool,
    pub shelf_hidden: bool,
    shelf_labels_visible: bool,
    add_search: bool,
    pub(super) local_view: Option<(String, Camera)>,
    pub side_hidden: bool,
    pub filter: String,
    asset_matches: Vec<usize>,
    asset_cards: Vec<(usize, WidgetRef)>,
    last_selected: Option<String>,
    drag_split: Option<(bool, f64, f64)>,
    nav_handle: Option<(LiveId, Vec2d, Camera)>,
    hover_hint: Option<&'static str>,
    actual_tree_height: Option<f64>,
    outliner_heights: [Option<f64>; 2],
    pub command: Option<LiveId>,
    rows: Vec<TreeItem>,
    folded: std::collections::HashSet<String>,
    expanded_objects: std::collections::HashSet<String>,
    editing_row: Option<String>,
}

impl SceneEditorPane {
    fn component_commands(mode: Mode) -> (&'static str, &'static [usize]) {
        match mode {
            Mode::Face => ("Face", &[3, 4, 18, 6, 10, 11]),
            Mode::Edge => ("Edge", &[13, 12, 17, 9]),
            Mode::Vertex => ("Vertex", &[15, 8, 14, 9]),
        }
    }
    fn tool_ids() -> [(&'static [LiveId], ActiveTool); 6] {
        [
            (ids!(tool_select), ActiveTool::Select),
            (ids!(tool_move), ActiveTool::Move),
            (ids!(tool_rotate), ActiveTool::Rotate),
            (ids!(tool_scale), ActiveTool::Scale),
            (ids!(tool_orbit), ActiveTool::Orbit),
            (ids!(tool_pan), ActiveTool::Pan),
        ]
    }
    pub(super) fn highlight(&self, cx: &mut Cx, id: &[LiveId], on: bool) {
        let mut widget = self.view.widget(cx, id);
        let active = if on { 1.0 } else { 0.0 };
        script_apply_eval!(cx,widget,{draw_bg +: {active: #(active)}});
    }
    pub(super) fn set_section_header(&self, cx: &mut Cx, id: &[LiveId], title: &str, open: bool) {
        self.view.button(cx, id).set_text(cx, title);
        let mut button = self.view.widget(cx, id);
        let expanded = if open { 1.0 } else { 0.0 };
        script_apply_eval!(cx, button, {draw_bg +:{expanded:#(expanded)}});
    }

    fn object_row_expanded(&self, id: &str) -> bool {
        self.workspace.editing_row.as_deref() == Some(id) || self.workspace.expanded_objects.contains(id)
    }

    pub(super) fn reveal_edited_geometry(&mut self, cx: &mut Cx, id: String) {
        self.workspace.editing_row = Some(id.clone());
        self.refresh_tree(cx);
        if let Some(index) = self.workspace.rows.iter().position(|row|
            matches!(row, TreeItem::MeshData(i) if self.visible_scene().instances[*i].id == id)
        ) {
            self.view.portal_list(cx, ids!(outliner)).keep_index_visible(cx, index);
        }
    }

    pub(super) fn workspace_sync(&mut self, cx: &mut Cx) {
        let editing = self.model.is_some();
        if !editing { self.workspace.editing_row = None; }
        let show_starter = self.visible_scene().instances.is_empty()
            && !self.starter_dismissed
            && !editing
            && self.room_photo.is_none()
            && !self.review_active();
        self.view
            .widget(cx, ids!(empty_starter))
            .set_visible(cx, show_starter);
        let boxing = self.model.as_ref().is_some_and(|d| d.box_select.is_some());
        self.view.widget(cx, ids!(box_select)).set_visible(cx, editing);
        self.highlight(cx, ids!(box_select), boxing);
        let files: &[&str] = if editing {
            &["File", "Export mesh…"]
        } else {
            &[
                "File",
                "Scene library…",
                "Open scene file…",
                "Save scene    Ctrl/Cmd S",
                "Save As…",
                "Import 3D model…",
                "Room from photo…",
            ]
        };
        self.view.drop_down(cx, ids!(file_menu)).set_labels(cx, i18n::tr_list(files));
        let pointer_hint = match (editing, self.workspace.tool) {
            (true, _) => "Select component",
            (false, ActiveTool::Select) => "Select / drag",
            (false, ActiveTool::Move) => "Move object",
            (false, ActiveTool::Scale) => "Drag resize handle",
            (false, ActiveTool::Rotate) => "Rotate object",
            (false, ActiveTool::Orbit) => "Orbit",
            (false, ActiveTool::Pan) => "Pan",
        };
        self.view.label(cx, ids!(pointer_hint)).set_text(cx, pointer_hint);
        self.view.label(cx, ids!(mode_hint)).set_text(cx, if editing { "Object mode" } else { "Edit mode" });
        self.view.widget(cx, ids!(component_hint)).set_visible(cx, editing);
        self.view
            .widget(cx, ids!(mesh_shelf))
            .set_visible(cx, editing);
        if let Some(mut viewport) = self.view.model_viewport(cx, ids!(canvas)).borrow_mut() {
            viewport.set_tool(cx, self.workspace.tool);
        }
        self.highlight(cx, ids!(solid_shading), !self.workspace.flat_shading);
        self.highlight(cx, ids!(flat_shading), self.workspace.flat_shading);
        self.view
            .widget(cx, ids!(update))
            .set_visible(cx, self.candidate.is_some());
        self.view
            .widget(cx, ids!(apply_size))
            .set_visible(cx, false);
        let title = if let Some(draft) = self.model.as_ref() {
            draft.inspector.title()
        } else {
            match self.workspace.properties {
                Properties::Object => "Properties",
                Properties::Assets => "Assets",
                Properties::Scene => "Room",
            }
        };
        self.view
            .label(cx, ids!(properties_title))
            .set_text(cx, title);
        self.view
            .widget(cx, ids!(mesh_tool_tab))
            .set_visible(cx, editing);
        self.view
            .widget(cx, ids!(mesh_model_tab))
            .set_visible(cx, editing);
        self.view
            .widget(cx, ids!(mesh_color_tab))
            .set_visible(cx, editing);
        for (button, body, open, title) in [
            (
                ids!(pose_fold) as &[LiveId],
                ids!(pose_fields) as &[LiveId],
                !self.workspace.pose_closed,
                "Transform",
            ),
            (
                ids!(size_fold),
                ids!(size_fields),
                !self.workspace.size_closed,
                "Geometry",
            ),
            (
                ids!(placement_fold),
                ids!(placement_fields),
                self.workspace.placement_open,
                "Placement",
            ),
        ] {
            self.view.widget(cx, body).set_visible(cx, open);
            self.set_section_header(cx, button, title, open);
        }
        self.update_viewport_context(
            cx,
            self.model
                .as_ref()
                .map(|d| d.camera)
                .unwrap_or_else(|| self.camera()),
        );
        let has_selection = self
            .visible_scene()
            .instances
            .iter()
            .any(|object| self.selected.as_ref() == Some(&object.id));
        let can_group = has_selection && !editing && !self.review_active();
        let group_open = can_group
            && self.workspace.collection_for.is_some()
            && self.workspace.collection_for == self.selected;
        if !group_open {
            self.workspace.collection_for = None;
        }
        self.view
            .widget(cx, ids!(collection_bar))
            .set_visible(cx, group_open);
        self.view
            .button(cx, ids!(move_collection))
            .set_enabled(cx, can_group);
        let isolated = self.workspace.local_view.is_some();
        self.view
            .widget(cx, ids!(local_view))
            .set_visible(cx, isolated && !editing);
        let local = self.view.button(cx, ids!(local_view));
        local.set_text(cx, if isolated { "Room view" } else { "Local view" });
        local.set_enabled(
            cx,
            !self.review_active()
                && (isolated
                    || self
                        .selected
                        .as_ref()
                        .is_some_and(|id| !self.hidden.contains(id))),
        );
        self.highlight(cx, ids!(local_view), isolated);
        let mode = self.view.drop_down(cx, ids!(mode_switch));
        mode.set_selected_item(cx, usize::from(editing));
        mode.set_disabled(cx, self.review_active() || (!editing && !has_selection));
        for id in [
            ids!(mesh_create) as &[LiveId],
            ids!(mesh_import),
            ids!(props_object),
            ids!(props_asset),
            ids!(props_room),
            ids!(save),
        ] {
            self.view.widget(cx, id).set_visible(cx, !editing);
        }
        self.view
            .widget(cx, ids!(component_bar))
            .set_visible(cx, editing);
        self.view
            .widget(cx, ids!(tool_shelf))
            .set_visible(cx, !self.workspace.shelf_hidden);

        self.view
            .widget(cx, ids!(side))
            .set_visible(cx, !self.workspace.side_hidden);
        for (id, tool) in Self::tool_ids() {
            self.highlight(cx, id, !boxing && tool == self.workspace.tool);
        }
        for (id, tab, pane) in [
            (
                ids!(props_object) as &[LiveId],
                Properties::Object,
                ids!(transform_panel) as &[LiveId],
            ),
            (ids!(props_asset), Properties::Assets, ids!(assets_panel)),
            (ids!(props_room), Properties::Scene, ids!(room_panel)),
        ] {
            self.highlight(cx, id, self.workspace.properties == tab);
            self.view
                .widget(cx, pane)
                .set_visible(cx, !editing && self.workspace.properties == tab);
        }
        self.view.widget(cx, ids!(object_actions)).set_visible(
            cx,
            !editing && self.workspace.properties == Properties::Object && self.selected.is_some(),
        );
        let browsing = !editing && self.workspace.properties == Properties::Assets;
        self.view.widget(cx, ids!(mesh_creation)).set_visible(cx, false);
        self.view
            .widget(cx, ids!(asset_drawer))
            .set_visible(cx, browsing);
        if !browsing {
            self.workspace.asset_cards.clear();
        }
        self.sync_palette(cx);
        if let Some(d) = &self.model {
            let (title, operations) = Self::component_commands(d.mode);
            let labels: Vec<String> = std::iter::once(title.to_owned()).chain(operations.iter().map(|&i| {
                if i == 18 { "Tris to Quads    Alt J".to_owned() }
                else { modeling::MESH_TOOLS[i].to_owned() }
            })).collect();
            self.view.drop_down(cx, ids!(component_menu)).set_labels(cx, i18n::tr_list(&labels));
            for (id, m) in [
                (ids!(vertices) as &[LiveId], Mode::Vertex),
                (ids!(edges), Mode::Edge),
                (ids!(faces), Mode::Face),
            ] {
                self.highlight(cx, id, d.mode == m);
            }
        }
        self.view
            .widget(cx, ids!(side_grip))
            .set_visible(cx, !self.workspace.side_hidden);
        self.view
            .widget(cx, ids!(mesh_action_bar))
            .set_visible(cx, editing);
        self.view
            .widget(cx, ids!(mesh_menu))
            .set_visible(cx, editing);
        self.view.widget(cx, ids!(component_menu)).set_visible(cx, editing);
        self.view
            .widget(cx, ids!(object_menu))
            .set_visible(cx, !editing);
        let add_menu = self.view.drop_down(cx, ids!(add_menu));
        add_menu.set_visible(cx, !editing);
        let add_labels = std::iter::once(i18n::tr("Add"))
            .chain(ADD_MENU_ITEMS.iter().map(|(label, _)| i18n::tr(label)))
            .collect::<Vec<_>>();
        if !add_menu.has_labels(&add_labels) {
            add_menu.set_labels(cx, add_labels);
        }
        let mut view_commands = vec![
            "View",
            "Frame selected    F",
            "Frame all",
            "Top view",
            "Toggle toolbar    T",
            "Toggle sidebar    N",
        ];
        if !editing {
            view_commands.push("Cutaway room from view");
        }
        view_commands.extend([
            "Front",
            "Right",
            "Back",
            "Left",
            "Bottom",
            "Perspective / Orthographic    Num 5",
        ]);
        if !editing {
            view_commands.push(if self.workspace.hide_shadows {
                "Show cast shadows"
            } else {
                "Hide cast shadows"
            });
            view_commands.push(if self.workspace.hide_floor_grid {
                "Show floor grid"
            } else {
                "Hide floor grid"
            });
        }
        view_commands.extend(["Studio lighting", "Flat material color"]);
        if !editing {
            view_commands.extend([
                if isolated { "Return to room view    /" } else { "Isolate selected object    /" },
                if self.grid { "Turn off grid snapping" } else { "Snap to 10 cm grid" },
                "Toggle wireframe overlay",
            ]);
        }
        self.view
            .drop_down(cx, ids!(view_menu))
            .set_labels(cx, i18n::tr_list(&view_commands));
        let labels: &[&str] = if editing {
            &["Select", "All components    A", "Clear selection", "Select linked    Ctrl L", "Invert selection    Ctrl I", "Box select    B"]
        } else {
            &[
                "Select",
                "Next object",
                "Previous object",
                "Hide selected",
                "Show all",
            ]
        };
        self.view
            .drop_down(cx, ids!(select_menu))
            .set_labels(cx, i18n::tr_list(labels));
        self.view
            .widget(cx, ids!(wire_overlay))
            .set_visible(cx, !editing);
        self.refresh_tree(cx);
    }
    pub(super) fn update_viewport_context(&self, cx: &mut Cx, camera: Camera) {
        let selected = self
            .visible_scene()
            .instances
            .iter()
            .find(|o| Some(&o.id) == self.selected.as_ref())
            .map(|o| o.name.as_str());
        let fallback = i18n::tr("Scene Collection");
        let object = self
            .model
            .as_ref()
            .and_then(modeling::Draft::unplaced_name)
            .or(selected)
            .unwrap_or(fallback.as_str());
        let projection = i18n::tr(if camera.is_perspective() {
            "Perspective"
        } else {
            "Orthographic"
        });
        let local = if self.model.is_some() || self.workspace.local_view.is_some() {
            format!(" · {}", i18n::tr("Local"))
        } else {
            String::new()
        };
        let orient = i18n::tr(camera.orientation_name());
        let text = format!("{orient} {projection}{local}\n{object}");
        self.view
            .label(cx, ids!(viewport_context))
            .set_text(cx, &text);
    }

    pub(super) fn preview_transform(
        &self,
        cx: &mut Cx,
        mut position: [f64; 3],
        yaw: f64,
        scale: [f64; 3],
    ) {
        if let Some((lo, hi)) = self.workspace.selected_bounds {
            let anchor = [(lo[0] + hi[0]) * 0.5, (lo[1] + hi[1]) * 0.5, lo[2]];
            let offset: [f64; 3] = std::array::from_fn(|k| anchor[k] * (1. - scale[k]));
            let (s, c) = yaw.to_radians().sin_cos();
            position[0] += c * offset[0] - s * offset[1];
            position[1] += s * offset[0] + c * offset[1];
            position[2] += offset[2];
        }
        let constraint = self.gizmo_constraint(cx);
        if let Some(mut viewport) = self.view.model_viewport(cx, ids!(canvas)).borrow_mut() {
            viewport.preview_selected(cx, position, yaw, scale);
            viewport.set_constraint(cx, constraint);
        }
    }
    fn refresh_tree(&mut self, cx: &mut Cx) {
        let filter = self.workspace.filter.trim().to_lowercase();
        let scene = self.visible_scene();
        let hidden = scene.instances.iter().filter(|object| self.hidden.contains(&object.id)).count();
        let can_reveal = self.model.is_none() && self.workspace.local_view.is_none() && !self.review_active();
        let reveal = self.view.button(cx, ids!(reveal_objects));
        let hidden_summary = if can_reveal {
            format!("Show {hidden} hidden")
        } else {
            format!("{hidden} hidden")
        };
        reveal.set_text(cx, &hidden_summary);
        self.view.widget(cx, ids!(reveal_objects)).set_visible(cx, hidden > 0);
        reveal.set_enabled(cx, hidden > 0 && can_reveal);
        self.view.widget(cx, ids!(tree_options_panel)).set_visible(cx, self.workspace.tree_options_open);
        self.highlight(cx, ids!(outliner_options), self.workspace.tree_options_open || self.workspace.tree_visibility != 0);
        self.highlight(cx, ids!(pick_column), self.workspace.pick_column);
        let included = |o: &dorobot_studio_core::survey::scene::Instance| match self.workspace.tree_visibility {
            1 => !self.hidden.contains(&o.id),
            2 => self.hidden.contains(&o.id),
            _ => true,
        };
        let mut rows = Vec::new();
        let mut groups = HashMap::new();
        for (i, object) in scene.instances.iter().enumerate() {
            if let Some(group) = OutlinerGroup::of(object).filter(|_| included(object)) {
                groups.entry(group).or_insert_with(Vec::new).push(i);
            }
        }
        let mut count = 0;
        for (i, o) in scene.instances.iter().enumerate() {
            if !included(o) { continue; }
            let collection_match = o
                .collection
                .as_ref()
                .is_some_and(|name| name.to_lowercase().contains(&filter));
            if !filter.is_empty() && !collection_match {
                if o.name.to_lowercase().contains(&filter) {
                    rows.push(TreeItem::Object(i));
                    count += 1;
                }
            } else if let Some(group) = OutlinerGroup::of(o) {
                if let Some(parts) = groups.remove(&group) {
                    count += parts.len();
                    let title = match group {
                        OutlinerGroup::Named(name) => name,
                        OutlinerGroup::Assembly(_)
                            if scene
                                .instances
                                .iter()
                                .filter(|i| i.assembly.is_some())
                                .all(|i| i.assembly == o.assembly) =>
                        {
                            scene.name.split('·').next().unwrap_or(&scene.name).trim()
                        }
                        OutlinerGroup::Assembly(_) => &o.name,
                    };
                    let key = group.key();
                    let folded = self.workspace.folded.contains(&key);
                    let all_hidden = scene.instances.iter().filter(|object| OutlinerGroup::of(object) == Some(group))
                        .all(|object| self.hidden.contains(&object.id));
                    rows.push(TreeItem::Group {
                        key,
                        label: format!("{title}   ·   {}", parts.len()),
                        closed: folded,
                        all_hidden,
                    });
                    if !folded {
                        rows.extend(parts.into_iter().map(TreeItem::Object));
                    }
                }
            } else {
                count += 1;
                rows.push(TreeItem::Object(i));
            }
        }
        let mut tree = Vec::with_capacity(rows.len());
        for row in rows {
            if let TreeItem::Object(i) = row {
                let instance = &scene.instances[i];
                tree.push(row);
                if self.object_row_expanded(&instance.id)
                    && self
                        .pinned
                        .get(&instance.asset)
                        .is_some_and(|asset| asset.mesh.is_some() || !asset.geometry.colliders.is_empty())
                {
                    tree.push(TreeItem::MeshData(i));
                }
            } else {
                tree.push(row);
            }
        }
        self.workspace.rows = tree;
        if self.workspace.last_selected != self.selected {
            self.workspace.last_selected = self.selected.clone();
            if let Some(index)=self.workspace.rows.iter().position(|r|matches!(r,TreeItem::Object(i) if Some(&self.visible_scene().instances[*i].id)==self.selected.as_ref())){
                self.view.portal_list(cx,ids!(outliner)).keep_index_visible(cx,index);
            }
        }
        self.set_section_header(cx, ids!(tree_fold), "Scene Collection", !self.workspace.tree_closed);
        self.view.label(cx, ids!(tree_count)).set_text(cx, &count.to_string());
        self.view.redraw(cx);
    }
    pub(super) fn filter_assets(&mut self, cx: &mut Cx) {
        let query = self.text(cx, ids!(asset_filter)).to_lowercase();
        self.workspace.asset_matches = self
            .catalog
            .iter()
            .enumerate()
            .filter(|(_, asset)| {
                query.is_empty()
                    || asset.name.to_lowercase().contains(&query)
                    || asset.category.to_lowercase().contains(&query)
            })
            .map(|(i, _)| i)
            .collect();
        let count = self.workspace.asset_matches.len();
        self.view.label(cx, ids!(asset_count)).set_text(
            cx,
            &format!("{count} {}", if count == 1 { "asset" } else { "assets" }),
        );
        self.view
            .widget(cx, ids!(asset_empty))
            .set_visible(cx, count == 0);
        self.view.portal_list(cx, ids!(asset_grid)).set_first_id(0);
        self.view.redraw(cx);
    }

    fn sync_palette(&self, cx: &mut Cx) {
        let asset = self
            .catalog
            .get(self.view.drop_down(cx, ids!(palette)).selected_item());
        let detail = asset
            .map(|a| {
                let geometry = a
                    .mesh
                    .as_ref()
                    .map(|m| format!("{} faces", m.faces.len()))
                    .unwrap_or_else(|| match a.geometry.colliders.len() {
                        1 => "1 collision shape".to_owned(),
                        n => format!("{n} collision shapes"),
                    });
                format!("Revision {} · {geometry}", a.revision)
            })
            .unwrap_or_default();
        self.view
            .label(cx, ids!(selected_asset_info))
            .set_text(cx, &detail);
        self.view
            .button(cx, ids!(edit_library_asset))
            .set_enabled(cx, asset.is_some() && !self.review_active());
        self.view.button(cx, ids!(place_cursor)).set_enabled(cx, asset.is_some() && !self.review_active());
        if self.workspace.properties == Properties::Assets && self.model.is_none() {
            self.view.widget(cx, ids!(palette_tile)).set_visible(cx, asset.is_some());
            if let (Some(asset), Some(mut preview)) = (asset, self.view.model_viewport(cx, ids!(asset_detail_preview)).borrow_mut()) {
                preview.show_asset(cx, asset);
            }
        }
    }

    pub(super) fn arm_asset_placement(&mut self, cx: &mut Cx, index: usize) {
        let Some(name) = self.catalog.get(index).map(|asset| asset.name.clone()) else { return; };
        self.view.drop_down(cx, ids!(palette)).set_selected_item(cx, index);
        self.sync_palette(cx);
        self.asset_placement = Some(AssetPlacement::Cursor);
        cx.set_key_focus(self.view.widget(cx, ids!(canvas)).area());
        self.note(cx, &format!("Click a floor or tabletop to place {name} · Esc cancels"));
    }

    fn draw_asset_grid(&mut self, cx: &mut Cx2d, list: &mut PortalList) {
        let active = self.view.drop_down(cx, ids!(palette)).selected_item();
        self.workspace.asset_cards.clear();
        let count = self.workspace.asset_matches.len();
        list.set_item_range(cx, 0, count.div_ceil(4));
        while let Some(k) = list.next_visible_item(cx) {
            if k >= count.div_ceil(4) {
                continue;
            }
            let row = list.item(cx, k, id!(AssetRow));
            for (col, id) in [ids!(a), ids!(b), ids!(c), ids!(d)].into_iter().enumerate() {
                let cell = row.widget(cx, id).widget(cx, ids!(card));
                let Some(&i) = self.workspace.asset_matches.get(k * 4 + col) else {
                    cell.set_visible(cx, false);
                    continue;
                };
                cell.set_visible(cx, true);
                let asset = &self.catalog[i];
                let mut title = cell.button(cx, ids!(title));
                title.set_text(cx, &asset.name);
                let selected = if active == i { 1.0 } else { 0.0 };
                script_apply_eval!(cx,title,{draw_bg +:{active:#(selected)}});
                let widget = cell.widget(cx, ids!(preview));
                if let Some(mut preview) = widget.borrow_mut::<gpu::ModelViewport>() {
                    preview.show_asset(cx, asset);
                }
                self.workspace.asset_cards.push((i, cell));
            }
            row.draw_all(cx, &mut Scope::empty());
        }
    }

    pub(super) fn browser_pointer(&mut self, cx: &mut Cx, event: &Event) -> bool {
        if self.model.is_some()
            || self.review_active()
            || self.workspace.properties != Properties::Assets
        {
            return false;
        }
        let grid = self.view.widget(cx, ids!(asset_grid)).area().rect(cx);
        for (i, cell) in &self.workspace.asset_cards {
            let area = cell.area();
            if let Hit::FingerDown(e) = event.hits(cx, area) {
                if e.is_primary_hit() && grid.contains(e.abs) {
                    self.asset_placement = Some(AssetPlacement::Drag(cell.clone()));
                    self.view
                        .drop_down(cx, ids!(palette))
                        .set_selected_item(cx, *i);
                    self.sync_palette(cx);
                    self.note(cx, "Drag onto a tabletop or the room floor");
                    self.view.redraw(cx);
                    return true;
                }
            }
        }
        false
    }

    fn resize_properties(&mut self, cx: &mut Cx, width: f64) {
        self.workspace.actual_side_width = Some(width);
        let mut sidebar = self.view.widget(cx, ids!(side));
        script_apply_eval!(cx,sidebar,{width:#(width)});
        let stacked = width < 306.;
        if self.workspace.stacked_coordinates == stacked {
            return;
        }
        self.workspace.stacked_coordinates = stacked;
        for id in [
            ids!(position_axes) as &[LiveId],
            ids!(rotation_axes),
            ids!(scale_axes),
            ids!(dimensions_axes),
            ids!(centre_axes),
            ids!(centre_world_axes),
        ] {
            if let Some(mut axes) = self.view.view(cx, id).borrow_mut() {
                axes.layout.flow = if stacked { Flow::Down } else { Flow::right() };
                axes.redraw(cx);
            }
        }
    }

    pub(super) fn draw_outliner(
        &mut self,
        cx: &mut Cx2d,
        scope: &mut Scope,
        walk: Walk,
    ) -> DrawStep {
        let area = cx.peek_walk_turtle(walk).size;
        let total_width = area.x;
        let editing = self.model.is_some();
        // Properties keeps the height its sections need; the Outliner takes the rest, so the
        // panel below it has no unused space and more of the scene tree stays in view.
        let properties_reserve = if editing { 480. } else { 340. };
        // A small project needs room for its properties. Filtering a large project
        // should leave the split in place while the user types.
        let content_height = ((self.visible_scene().instances.len() + 1) as f64 * 20.).max(54.);
        let default_height = (area.y - 90. - properties_reserve).max((area.y - 90.) * 0.25).min(content_height);
        let preferred = self.workspace.outliner_heights[usize::from(editing)].unwrap_or(default_height);
        let limit = (area.y * 0.70).max(54.);
        // The default split shows whole rows, so the last visible object is never cut in half.
        // A height the user dragged is kept exactly.
        let tree_height = if self.workspace.outliner_heights[usize::from(editing)].is_some() {
            preferred.round().clamp(54., limit)
        } else {
            ((preferred.clamp(54., limit) / 20.).floor() * 20.).max(40.)
        };
        if self.workspace.actual_tree_height != Some(tree_height) {
            let mut outliner = self.view.widget(cx, ids!(outliner));
            script_apply_eval!(cx, outliner, {height:#(tree_height)});
            self.workspace.actual_tree_height = Some(tree_height);
        }
        let compact = total_width < 1120.;
        let narrow = total_width < 950.;
        let desired = self.workspace.preferred_side_width.unwrap_or_else(|| {
            if editing {
                (total_width * 0.27).round().clamp(255., 360.)
            } else {
                (total_width * 0.25).round().clamp(255., 340.)
            }
        });
        let fitted = desired.clamp(255., (total_width * 0.55).max(255.));
        if self.workspace.actual_side_width != Some(fitted) {
            self.resize_properties(cx, fitted);
        }
        let side_width = if self.workspace.side_hidden { 0. } else { fitted };
        let viewport_width = total_width - side_width;
        // One header row carries the project, mode, viewport menus and view options, as in the
        // design target. Narrower windows shorten the document name and search label first,
        // then drop the view options, which stay available from the View menu.
        let pending = editing && self.view.widget(cx, ids!(mesh_cancel)).visible();
        let options = viewport_width > 585. && total_width >= if editing { 1180. } else { 1120. };
        self.view.widget(cx, ids!(viewport_options)).set_visible(cx, options);
        let width = if narrow && pending {
            (total_width - 760.).round().clamp(80., 150.) as u16
        } else if narrow {
            (total_width - 640.).round().clamp(90., 150.) as u16
        } else if compact {
            if pending { 140 } else { 170 }
        } else if editing {
            if pending { 180 } else { 240 }
        } else {
            240
        };
        let abbreviated_search = total_width < if pending { 1320. } else { 1180. };
        let _ = viewport_width;
        if self.workspace.document_layout != Some((width, abbreviated_search)) {
            self.workspace.document_layout = Some((width, abbreviated_search));
            let mut document = self.view.widget(cx, ids!(doc_name));
            let width = f64::from(width);
            script_apply_eval!(cx,document,{width:#(width)});
            self.view.button(cx, ids!(find_tool)).set_text(
                cx,
                if abbreviated_search {
                    "F3"
                } else {
                    "Find tool  ·  F3"
                },
            );
        }
        let grid = self.view.widget(cx, ids!(asset_grid)).widget_uid();
        while let Some(step) = self.view.draw_walk(cx, scope, walk).step() {
            if let Some(mut list) = step.borrow_mut::<PortalList>() {
                if list.widget_uid() == grid {
                    self.draw_asset_grid(cx, &mut list);
                    continue;
                }
                let count = if self.workspace.tree_closed {
                    0
                } else {
                    self.workspace.rows.len()
                };
                list.set_item_range(cx, 0, count);
                while let Some(k) = list.next_visible_item(cx) {
                    if k >= count {
                        continue;
                    }
                    let index = match &self.workspace.rows[k] {
                        TreeItem::Group {
                            label,
                            closed,
                            all_hidden,
                            ..
                        } => {
                            let row = list.item(cx, k, id!(Assembly));
                            row.widget(cx, ids!(group_toggle)).set_visible(cx, *closed);
                            row.widget(cx, ids!(group_collapse)).set_visible(cx, !closed);
                            row.button(cx, ids!(collection)).set_text(cx, label);
                            row.widget(cx, ids!(group_eye)).set_visible(cx, !all_hidden);
                            row.widget(cx, ids!(group_hidden))
                                .set_visible(cx, *all_hidden);
                            row.draw_all(cx, &mut Scope::empty());
                            continue;
                        }
                        TreeItem::MeshData(index) => {
                            let instance = &self.visible_scene().instances[*index];
                            let row = list.item(cx, k, id!(DataRow));
                            if let Some(asset) = self.pinned.get(&instance.asset) {
                                let fallback;
                                let name = if asset.name == instance.name {
                                    fallback = i18n::tr(if asset.mesh.is_some() { "Mesh data" } else { "Collider geometry" });
                                    fallback.as_str()
                                } else { &asset.name };
                                row.button(cx, ids!(data_name)).set_text(cx, &format!("{name} · v{}", asset.revision));
                            }
                            row.draw_all(cx, &mut Scope::empty());
                            continue;
                        }
                        TreeItem::Object(index) => *index,
                    };
                    let o = &self.visible_scene().instances[index];
                    let grouped =
                        self.workspace.filter.trim().is_empty() && OutlinerGroup::of(o).is_some();
                    let hidden = self.hidden.contains(&o.id);
                    let template = match (Some(&o.id) == self.selected.as_ref(), grouped, hidden) {
                        (true, true, _) => id!(GroupedSelected),
                        (true, false, _) => id!(Selected),
                        (false, true, true) => id!(GroupedMuted),
                        (false, false, true) => id!(Muted),
                        (false, true, false) => id!(Grouped),
                        (false, false, false) => id!(Normal),
                    };
                    let row = list.item(cx, k, template);
                    let asset = self.pinned.get(&o.asset);
                    let mesh = asset.is_some_and(|a| a.mesh.is_some());
                    let data = mesh || asset.is_some_and(|a| !a.geometry.colliders.is_empty());
                    let open = self.object_row_expanded(&o.id);
                    row.widget(cx, ids!(branch)).set_visible(cx, data && !open);
                    row.widget(cx, ids!(branch_open)).set_visible(cx, data && open);
                    row.widget(cx, ids!(branch_space)).set_visible(cx, !data);
                    row.widget(cx, ids!(type_icon)).set_visible(cx, mesh);
                    row.widget(cx, ids!(solid_icon)).set_visible(cx, !mesh);
                    row.button(cx, ids!(object)).set_text(cx, &o.name);
                    row.widget(cx, ids!(allow_pick)).set_visible(cx, self.workspace.pick_column && !o.viewport_click_through);
                    row.widget(cx, ids!(skip_pick)).set_visible(cx, o.viewport_click_through);
                    let editable = self.model.is_none() && !self.review_active();
                    row.button(cx, ids!(allow_pick)).set_enabled(cx, editable);
                    row.button(cx, ids!(skip_pick)).set_enabled(cx, editable);
                    row.widget(cx, ids!(eye)).set_visible(cx, !hidden);
                    row.widget(cx, ids!(eye_closed)).set_visible(cx, hidden);
                    row.draw_all(cx, &mut Scope::empty());
                }
            }
        }
        // When the project, menu and view groups no longer fit on one line, the header wraps
        // the later groups onto a second line instead of clipping them. The groups' widths are
        // only known once drawn, so a change takes effect on the next frame.
        let group_width = |id: &[LiveId]| {
            let w = self.view.widget(cx, id);
            if w.visible() { w.area().rect(cx).size.x } else { 0. }
        };
        let leading = self
            .view
            .view(cx, ids!(modeling_header))
            .borrow()
            .map_or(7., |header| header.layout.padding.left);
        let needed = leading + 12. + 3. * 4. + group_width(ids!(project_group))
            + group_width(ids!(command_strip)) + group_width(ids!(view_group));
        let wrap = needed > total_width + 0.5;
        if self.workspace.header_wrapped != wrap {
            self.workspace.header_wrapped = wrap;
            if let Some(mut header) = self.view.view(cx, ids!(modeling_header)).borrow_mut() {
                if let Flow::Right { wrap: flow_wrap, .. } = &mut header.layout.flow {
                    *flow_wrap = wrap;
                }
                header.walk.height = if wrap { Size::fit() } else { Size::Fixed(34.) };
                header.layout.padding.top = if wrap { 3. } else { 0. };
                header.layout.padding.bottom = if wrap { 3. } else { 0. };
            }
            self.view.widget(cx, ids!(header_fill)).set_visible(cx, !wrap);
            self.view.redraw(cx);
        }
        DrawStep::done()
    }
    pub(super) fn open_collection(&mut self, cx: &mut Cx) {
        if self.model.is_some() || self.review_active() {
            return;
        }
        let Some(object) = self
            .editor
            .scene
            .instances
            .iter()
            .find(|o| self.selected.as_ref() == Some(&o.id))
        else {
            return;
        };
        let mut options = vec![
            i18n::tr("New collection…"),
            i18n::tr("Original hierarchy"),
        ];
        let groups: std::collections::BTreeSet<_> = self
            .editor
            .scene
            .instances
            .iter()
            .filter_map(|o| o.collection.clone())
            .collect();
        options.extend(groups);
        let current = object
            .collection
            .as_ref()
            .and_then(|name| options[2..].iter().position(|n| n == name))
            .map_or(0, |i| i + 2);
        self.workspace.collection_for = Some(object.id.clone());
        self.view
            .label(cx, ids!(collection_target))
            .set_text(cx, &format!("Move {}", object.name));
        let choices = self.view.drop_down(cx, ids!(collection_choices));
        choices.set_labels(cx, options);
        choices.set_selected_item(cx, current);
        self.view
            .text_input(cx, ids!(collection_name))
            .set_text(cx, "");
        self.view
            .widget(cx, ids!(collection_name))
            .set_visible(cx, current == 0);
        self.workspace.side_hidden = false;
        self.workspace_sync(cx);
    }

    fn scene_search_tools() -> [(&'static str, LiveId); 17] {
        [
            ("Save scene", id!(save)),
            ("Save scene as", id!(open_save_as)),
            ("Open scene file", id!(open_scene_file)),
            ("Open scene library", id!(show_library)),
            ("AI room edit", id!(toggle_ai_drawer)),
            ("Import 3D model", id!(mesh_import)),
            ("Build room from photo", id!(photo_import)),
            ("Move to collection", id!(move_collection)),
            ("Select object", id!(tool_select)),
            ("Move object", id!(tool_move)),
            ("Rotate object", id!(tool_rotate)),
            ("Scale object", id!(tool_scale)),
            ("Edit selected mesh", id!(mesh_edit)),
            ("Frame selection", id!(tool_frame)),
            ("Local view", id!(local_view)),
            ("Frame all", id!(fit_view)),
            ("Top view", id!(top_view)),
        ]
    }

    pub(super) fn open_add_search(&mut self, cx: &mut Cx) {
        if self.model.is_some() || self.review_active() { return; }
        self.workspace.add_search = true;
        let mut commands = vec!["# Mesh primitives".to_owned()];
        commands.extend(["Cube", "Plane", "Cylinder", "UV sphere"].map(str::to_owned));
        commands.push("# Asset library".to_owned());
        commands.extend(self.catalog.iter().map(|a| format!("Place {}", a.name)));
        let palette = self.view.command_palette(cx, ids!(tool_search));
        palette.set_commands(cx, commands);
        palette.open(cx);
    }

    pub(super) fn open_tool_search(&mut self, cx: &mut Cx) {
        if self.review_active() {
            return;
        }
        self.workspace.add_search = false;
        let palette = self.view.command_palette(cx, ids!(tool_search));
        let mut commands = Vec::new();
        if self.model.is_some() {
            commands.push("# Mesh tools".to_owned());
            commands.push("Box select".to_owned());
            commands.push("Export mesh".to_owned());
            commands.extend(modeling::MESH_TOOLS.iter().map(|s| (*s).to_owned()));
        } else {
            commands.push("# Scene tools".to_owned());
            commands.extend(
                Self::scene_search_tools()
                    .iter()
                    .filter(|(_, id)| *id != id!(mesh_edit) || self.selected.is_some())
                    .map(|(name, _)| (*name).to_owned()),
            );
        }
        palette.set_commands(cx, commands);
        palette.open(cx);
    }

    pub(super) fn menu_command(&mut self, cx: &mut Cx, actions: &Actions) -> Option<LiveId> {
        if self.review_active() {
            return None;
        }
        let palette = self.view.command_palette(cx, ids!(tool_search));
        if self.view.button(cx, ids!(find_tool)).clicked(actions) {
            self.open_tool_search(cx);
            return None;
        }
        if palette.dismissed(actions) {
            self.workspace.add_search = false;
            cx.set_key_focus(self.view.widget(cx, ids!(canvas)).area());
        }
        if let Some((index, name)) = palette.ran(actions) {
            cx.set_key_focus(self.view.widget(cx, ids!(canvas)).area());
            if std::mem::take(&mut self.workspace.add_search) {
                if index < 4 {
                    self.view.drop_down(cx, ids!(primitive)).set_selected_item(cx, index);
                    return Some(id!(mesh_create));
                }
                self.arm_asset_placement(cx, index - 4);
                return None;
            }
            if self.model.is_some() {
                if name == "Export mesh" {
                    return Some(id!(mesh_export));
                }
                if name == "Box select" {
                    return Some(id!(box_select));
                }
                if let Some(index) = modeling::MESH_TOOLS.iter().position(|tool| *tool == name) {
                    self.select_mesh_tool(cx, index);
                }
                return None;
            }
            return Self::scene_search_tools()
                .into_iter()
                .find_map(|(label, id)| (label == name).then_some(id));
        }
        for menu in [
            id!(file_menu),
            id!(view_menu),
            id!(select_menu),
            id!(add_menu),
            id!(object_menu),
            id!(mesh_menu),
            id!(component_menu),
        ] {
            let dropdown = self.view.drop_down(cx, &[menu]);
            let Some(i) = dropdown.selected(actions) else {
                continue;
            };
            dropdown.set_selected_item(cx, 0);
            if i == 0 {
                return None;
            }
            if menu == id!(file_menu) {
                return if self.model.is_some() {
                    (i == 1).then_some(id!(mesh_export))
                } else {
                    [
                        id!(show_library),
                        id!(open_scene_file),
                        id!(save),
                        id!(open_save_as),
                        id!(mesh_import),
                        id!(photo_import),
                    ]
                    .get(i - 1)
                    .copied()
                };
            }
            if menu == id!(view_menu) {
                let first_axis = if self.model.is_some() { 6 } else { 7 };
                let display_start = if self.model.is_some() { first_axis + 6 } else { first_axis + 8 };
                if i >= display_start {
                    return [id!(solid_shading), id!(flat_shading), id!(local_view), id!(grid_lock), id!(wire_overlay)]
                        .get(i - display_start).copied();
                }
                if i == first_axis + 7 && self.model.is_none() {
                    self.workspace.hide_floor_grid = !self.workspace.hide_floor_grid;
                    if let Some(mut viewport) =
                        self.view.model_viewport(cx, ids!(canvas)).borrow_mut()
                    {
                        viewport.set_floor_grid(cx, !self.workspace.hide_floor_grid);
                    }
                    self.workspace_sync(cx);
                    return None;
                }
                if i == first_axis + 6 && self.model.is_none() {
                    self.workspace.hide_shadows = !self.workspace.hide_shadows;
                    if let Some(mut viewport) =
                        self.view.model_viewport(cx, ids!(canvas)).borrow_mut()
                    {
                        viewport.set_shadows(cx, !self.workspace.hide_shadows);
                    }
                    self.workspace_sync(cx);
                    return None;
                }
                if i == first_axis + 5 {
                    self.toggle_projection(cx);
                    return None;
                }
                if let Some(&(axis, positive)) = i.checked_sub(first_axis).and_then(|index| {
                    [(1, false), (0, true), (1, true), (0, false), (2, false)].get(index)
                }) {
                    let mut camera = self
                        .model
                        .as_ref()
                        .map(|d| d.camera)
                        .unwrap_or_else(|| self.camera());
                    camera.align_axis(axis, positive);
                    self.update_model_camera(cx, camera);
                    return None;
                }
                match i {
                    1 => return Some(id!(tool_frame)),
                    2 => return Some(id!(fit_view)),
                    3 => return Some(id!(top_view)),
                    6 if self.model.is_none() => return Some(id!(cutaway)),
                    4 => self.workspace.shelf_hidden = !self.workspace.shelf_hidden,
                    5 => self.workspace.side_hidden = !self.workspace.side_hidden,
                    _ => {}
                }
                self.workspace_sync(cx);
            } else if menu == id!(add_menu) {
                let (_, item) = ADD_MENU_ITEMS.get(i - 1)?;
                return match *item {
                    AddMenuItem::Template(index) => {
                        self.workspace.side_hidden = false;
                        self.workspace.properties = Properties::Assets;
                        self.view
                            .drop_down(cx, ids!(template_kind))
                            .set_selected_item(cx, index);
                        self.set_template_defaults(cx, index);
                        self.workspace_sync(cx);
                        self.view
                            .view(cx, ids!(inspector))
                            .set_scroll_pos(cx, dvec2(0., 0.));
                        None
                    }
                    AddMenuItem::Primitive(index) => {
                        self.view
                            .drop_down(cx, ids!(primitive))
                            .set_selected_item(cx, index);
                        Some(id!(mesh_create))
                    }
                    AddMenuItem::Command(command) => Some(command),
                    AddMenuItem::BrowseAssets => {
                        self.workspace.side_hidden = false;
                        Some(id!(props_asset))
                    }
                    AddMenuItem::FindAsset => {
                        self.open_add_search(cx);
                        None
                    }
                };
            } else if menu == id!(object_menu) {
                return [
                    id!(mesh_edit),
                    id!(duplicate),
                    id!(remove),
                    id!(move_collection),
                ]
                .get(i - 1)
                .copied();
            } else if menu == id!(mesh_menu) || menu == id!(component_menu) {
                let draft = self.model.as_ref()?;
                let commands: &[usize] = if menu == id!(mesh_menu) { &[5, 16, 7] }
                    else { Self::component_commands(draft.mode).1 };
                let tool = *commands.get(i - 1)?;
                let ready = !draft.state.selection.is_empty() && tool != 11;
                self.select_mesh_tool(cx, tool);
                if !ready { return None; }
                return Some(id!(mesh_run));
            } else if self.model.is_some() {
                return [id!(mesh_all), id!(mesh_clear), id!(mesh_linked), id!(mesh_invert), id!(box_select)].get(i - 1).copied();
            } else {
                if i == 3 {
                    return Some(id!(hide_object));
                }
                if i == 4 {
                    return Some(id!(reveal_objects));
                }
                let objects = &self.editor.scene.instances;
                if !objects.is_empty() {
                    let index = objects
                        .iter()
                        .position(|o| Some(&o.id) == self.selected.as_ref())
                        .unwrap_or(0);
                    let next = if i == 1 {
                        (index + 1) % objects.len()
                    } else {
                        (index + objects.len() - 1) % objects.len()
                    };
                    self.selected = Some(objects[next].id.clone());
                    self.sync(cx);
                }
            }
        }
        None
    }
    pub(super) fn workspace_pointer(&mut self, cx: &mut Cx, event: &Event) -> bool {
        if let Event::MouseMove(e) = event {
            let tools = [
                (ids!(tool_select) as &[LiveId], "Select  ·  click an object or drag its body"),
                (ids!(box_select), "Box select  ·  B  ·  drag across visible components"),
                (ids!(vertices), "Select vertices  ·  1"),
                (ids!(edges), "Select edges  ·  2"),
                (ids!(faces), "Select faces  ·  3"),
                (ids!(props_object), "Object properties"),
                (ids!(props_asset), "Browse and place assets"),
                (ids!(props_room), "Scene dimensions and room registration · drag markers in 3D"),
                (ids!(focus_editor), "Toggle fullscreen viewport · Shift+Space"),
                (ids!(registration_mode), "Robot start and fixed cameras · drag markers in 3D"),
                (ids!(mesh_tool_tab), "Active tool settings"),
                (ids!(mesh_model_tab), "Mesh data and selection centre"),
                (ids!(mesh_color_tab), "Face materials"),
                (ids!(shelf_labels), "Widen or narrow the tool shelf"),
                (
                    ids!(mesh_preview),
                    "Hold to preview · release to restore the mesh",
                ),
                (ids!(tool_move), "Move · drag an arrow or plane handle · G"),
                (ids!(tool_rotate), "Rotate  ·  R"),
                (ids!(tool_scale), "Scale  ·  S"),
                (
                    ids!(tool_extrude),
                    "Extrude faces along an axis or their normal",
                ),
                (ids!(tool_inset), "Inset the selected faces"),
                (ids!(tool_bevel), "Bevel selected vertices"),
                (
                    ids!(tool_loop),
                    "Cut the quad strip through the selected edge",
                ),
                (
                    ids!(solid_shading),
                    "Studio lighting · form and cast shadows",
                ),
                (ids!(flat_shading), "Flat shading · authored face colors"),
                (
                    ids!(local_view),
                    "Local view · isolate selection or restore room · Num /",
                ),
                (ids!(nav_zoom), "Zoom · drag up or down"),
                (ids!(save), "Save scene · Ctrl/Cmd S"),
                (ids!(grid_lock), "Snap object and component moves to 10 cm increments"),
                (ids!(wire_overlay), "Show or hide mesh edges over solid geometry"),
                (ids!(undo), "Undo the last edit · Ctrl/Cmd Z"),
                (ids!(tilt_x), "Placed objects stay upright. A tilt is part of the mesh: R X, Local transform or Edit mesh"),
                (ids!(tilt_y), "Placed objects stay upright. A tilt is part of the mesh: R Y, Local transform or Edit mesh"),
                (ids!(redo), "Redo the last edit · Ctrl/Cmd Shift Z"),
                (ids!(duplicate), "Duplicate the selected object"),
                (ids!(remove), "Delete the selected object"),
                (ids!(tool_orbit), "Orbit · drag to turn the view"),
                (ids!(tool_pan), "Pan · drag to move the view"),
                (ids!(tool_frame), "Frame selection  ·  F"),
                (
                    ids!(sketch),
                    "Draw a face on a Z plane · Enter to finish · Esc to cancel",
                ),
            ];
            let tool_hint = tools.iter().find_map(|(id, text)| {
                let w = self.view.widget(cx, id);
                (w.visible() && w.area().clipped_rect(cx).contains(e.abs)).then_some(*text)
            });
            let pixel = self.pixel(cx, e.abs).filter(|_| tool_hint.is_none() && self.drag.is_none()
                && self.numeric_transform.is_none() && !self.review_active()
                && !self.model.as_ref().is_some_and(|draft| draft.box_select.is_some() || draft.sketch.is_some()));
            let hot = self.view.model_viewport(cx, ids!(canvas)).borrow_mut()
                .and_then(|mut v| v.hover_handle(cx, pixel));
            let hint = tool_hint.or_else(|| hot.map(|part| part.hint(self.workspace.tool)));
            if self.workspace.hover_hint != hint {
                self.workspace.hover_hint = hint;
                self.view.widget(cx, ids!(status_text)).set_visible(cx, hint.is_none());
                self.view.widget(cx, ids!(tool_hint)).set_visible(cx, hint.is_some());
                if let Some(text) = hint { self.view.label(cx, ids!(tool_hint)).set_text(cx, text); }
            }
        }
        if !self.review_active() {
            let frame = self.view.widget(cx, ids!(canvas)).area();
            let rect = frame.rect(cx);
            for id in [id!(tool_pan), id!(tool_orbit), id!(nav_zoom)] {
                let area = self.view.widget(cx, &[id]).area();
                match event.hits(cx, area) {
                    Hit::FingerDown(e) if e.is_primary_hit() => {
                        let camera = self
                            .model
                            .as_ref()
                            .map(|d| d.camera)
                            .unwrap_or_else(|| self.camera());
                        self.workspace.nav_handle = Some((id, e.abs, camera));
                        cx.set_key_focus(frame);
                        return true;
                    }
                    Hit::FingerMove(e) => {
                        let Some((handle, start, mut camera)) = self.workspace.nav_handle else {
                            continue;
                        };
                        if id != handle {
                            continue;
                        }
                        let p = gpu::logical_point(rect, e.abs);
                        let q = gpu::logical_point(rect, start);
                        let dx = p[0] - q[0];
                        let dy = p[1] - q[1];
                        if id == id!(nav_zoom) {
                            camera.zoom(-dy / 22.);
                        } else if id == id!(tool_pan) {
                            camera.pan(dx, dy);
                        } else {
                            camera.orbit(dx, dy);
                        }
                        self.update_model_camera(cx, camera);
                        return true;
                    }
                    Hit::FingerUp(e)
                        if self
                            .workspace
                            .nav_handle
                            .is_some_and(|(handle, _, _)| handle == id) =>
                    {
                        let (_, start, mut camera) = self.workspace.nav_handle.take().unwrap();
                        if e.cancelled {
                            self.update_model_camera(cx, camera);
                        } else if (e.abs - start).length() < 3. {
                            if id == id!(nav_zoom) {
                                camera.zoom(1.);
                                self.update_model_camera(cx, camera);
                            } else {
                                self.workspace.tool = if id == id!(tool_pan) {
                                    ActiveTool::Pan
                                } else {
                                    ActiveTool::Orbit
                                };
                                self.workspace_sync(cx);
                            }
                        }
                        return true;
                    }
                    _ => {}
                }
            }
        }
        for (vertical, id) in [
            (false, ids!(side_grip) as &[LiveId]),
            (true, ids!(tree_grip)),
        ] {
            let grip = self.view.widget(cx, id).area();
            match event.hits(cx, grip) {
                Hit::FingerHoverIn(_) | Hit::FingerHoverOver(_) => cx.set_cursor(if vertical {
                    MouseCursor::RowResize
                } else {
                    MouseCursor::ColResize
                }),
                Hit::FingerDown(e) => {
                    let pane = self
                        .view
                        .widget(cx, if vertical { ids!(outliner) } else { ids!(side) })
                        .area()
                        .rect(cx);
                    self.workspace.drag_split = Some((
                        vertical,
                        if vertical { e.abs.y } else { e.abs.x },
                        if vertical { pane.size.y } else { pane.size.x },
                    ));
                    return true;
                }
                Hit::FingerMove(e) => {
                    let Some((axis, start, original)) = self.workspace.drag_split else {
                        continue;
                    };
                    if axis != vertical {
                        continue;
                    }
                    if vertical {
                        let h = (original + e.abs.y - start)
                            .clamp(72., (self.view.area().rect(cx).size.y * 0.70).max(72.));
                        self.workspace.outliner_heights[usize::from(self.model.is_some())] =
                            Some(h);
                    } else {
                        let width = (original + start - e.abs.x)
                            .clamp(255., (self.view.area().rect(cx).size.x * 0.55).max(255.));
                        self.workspace.preferred_side_width = Some(width);
                        self.resize_properties(cx, width);
                    }
                    self.view.redraw(cx);
                    return true;
                }
                Hit::FingerUp(_) if self.workspace.drag_split.is_some() => {
                    self.workspace.drag_split = None;
                    return true;
                }
                _ => {}
            }
        }
        false
    }
    pub(super) fn viewport_hidden(
        &self,
    ) -> std::borrow::Cow<'_, std::collections::HashSet<String>> {
        match &self.workspace.local_view {
            Some((id, _)) => std::borrow::Cow::Owned(
                self.visible_scene()
                    .instances
                    .iter()
                    .filter(|o| &o.id != id || self.hidden.contains(&o.id))
                    .map(|o| o.id.clone())
                    .collect(),
            ),
            None => std::borrow::Cow::Borrowed(&self.hidden),
        }
    }

    pub(super) fn restore_room_view(&mut self) {
        if let Some((_, camera)) = self.workspace.local_view.take() {
            self.scene_camera = Some(camera);
            self.top = camera.view_direction()[2] > 1. - 1e-8;
        }
    }

    pub(super) fn toggle_local_view(&mut self, cx: &mut Cx) {
        if self.model.is_some() || self.review_active() {
            return;
        }
        if self.workspace.local_view.is_some() {
            self.restore_room_view();
        } else {
            let Some(id) = self
                .selected
                .as_ref()
                .filter(|id| !self.hidden.contains(*id))
            else {
                self.note(cx, "Select a visible object to enter Local View");
                return;
            };
            self.workspace.local_view = Some((id.clone(), self.camera()));
            self.frame_selection(cx);
        }
        self.workspace_sync(cx);
        self.draw_frame(cx);
        cx.set_key_focus(self.view.widget(cx, ids!(canvas)).area());
    }
    pub(super) fn frame_selection(&mut self, cx: &mut Cx) {
        if let Some(d) = &mut self.model {
            let selected = d.state.mesh.selected_vertices(&d.state.selection);
            if selected.is_empty() {
                d.camera.frame_points(d.state.mesh.vertices.iter().copied());
            } else {
                d.camera
                    .frame_points(selected.into_iter().map(|i| d.state.mesh.vertices[i]));
            }
        } else if let Some(obj) = self
            .visible_scene()
            .instances
            .iter()
            .find(|o| Some(&o.id) == self.selected.as_ref())
        {
            let mut camera = self.camera();
            if let Some(asset) = self.pinned.get(&obj.asset) {
                let (s, c) = obj.yaw_deg.to_radians().sin_cos();
                let [x, y, z] = obj.position_m;
                let world = |[u, v, w]: [f64; 3]| [x + c * u - s * v, y + s * u + c * v, z + w];
                if let Some(mesh) = &asset.mesh {
                    camera.frame_points(mesh.vertices.iter().copied().map(world));
                } else {
                    let shape = dorobot_studio_core::survey::mesh::Mesh::from_boxes(
                        &asset.geometry.colliders,
                    );
                    camera.frame_points(shape.vertices.into_iter().map(world));
                }
                self.scene_camera = Some(camera);
            }
        }
        self.draw_frame(cx);
    }
    pub(super) fn workspace_actions(&mut self, cx: &mut Cx, a: &Actions) -> Result<bool, String> {
        let click = |id: &[LiveId]| {
            self.view.button(cx, id).clicked(a)
                || self
                    .workspace
                    .command
                    .is_some_and(|c| Some(&c) == id.last())
        };
        if click(ids!(local_view)) {
            self.toggle_local_view(cx);
            return Ok(true);
        }
        if click(ids!(place_cursor)) && self.model.is_none() && !self.review_active() {
            let index = self.view.drop_down(cx, ids!(palette)).selected_item();
            self.arm_asset_placement(cx, index);
            return Ok(true);
        }
        if self.view.button(cx, ids!(shelf_labels)).clicked(a) {
            let show = !self.workspace.shelf_labels_visible;
            self.workspace.shelf_labels_visible = show;
            let width = if show { 120.0 } else { 40.0 };
            let mut shelf = self.view.widget(cx, ids!(tool_shelf));
            script_apply_eval!(cx,shelf,{width:#(width)});
            if let Some(mut readout) = self.view.view(cx, ids!(view_readout)).borrow_mut() {
                readout.layout.padding.left = width + 8.;
            }
            for (id, name) in [
                (ids!(tool_select) as &[LiveId], "Select"),
                (ids!(box_select), "Box select"),
                (ids!(tool_move), "Move"),
                (ids!(tool_rotate), "Rotate"),
                (ids!(tool_scale), "Scale"),
                (ids!(tool_extrude), "Extrude"),
                (ids!(tool_inset), "Inset"),
                (ids!(tool_bevel), "Bevel"),
                (ids!(sketch), "Draw face"),
                (ids!(tool_loop), "Loop cut"),
            ] {
                let mut tool = self.view.widget(cx, id);
                if show {
                    script_apply_eval!(cx,tool,{use mod.prelude.widgets.* flow:Right spacing:7 padding:Inset{left:7 right:3} align:Align{x:0. y:0.5} draw_text +:{text_style.font_size:9.5}});
                } else {
                    script_apply_eval!(cx,tool,{use mod.prelude.widgets.* flow:Right spacing:0 padding:0 align:Align{x:0.5 y:0.5} draw_text +:{text_style.font_size:8}});
                }
                self.view.button(cx, id).set_text(cx, if show { name } else { "" });
            }
            self.view
                .button(cx, ids!(shelf_labels))
                .set_text(cx, if show { "«   Compact" } else { "»" });
            self.view.redraw(cx);
            return Ok(true);
        }
        if click(ids!(move_collection)) {
            self.open_collection(cx);
            return Ok(true);
        }
        if let Some(id) = self.workspace.collection_for.clone() {
            let field = self.view.text_input(cx, ids!(collection_name));
            let choices = self.view.drop_down(cx, ids!(collection_choices));
            if let Some(index) = choices.selected(a) {
                self.view
                    .widget(cx, ids!(collection_name))
                    .set_visible(cx, index == 0);
                self.view.redraw(cx);
                return Ok(true);
            }
            if click(ids!(collection_cancel)) || field.escaped(a) {
                self.workspace.collection_for = None;
                self.workspace_sync(cx);
                return Ok(true);
            }
            if click(ids!(collection_apply)) || field.returned(a).is_some() {
                let name = match choices.selected_item() {
                    0 => Some(field.text().trim().to_owned()),
                    1 => None,
                    _ => Some(choices.selected_label()),
                };
                let mut scene = self.editor.scene.clone();
                scene
                    .move_to_collection(&id, name.as_deref())
                    .map_err(|e| e.to_string())?;
                self.workspace.collection_for = None;
                if let Some(name) = &name {
                    self.workspace
                        .folded
                        .remove(&OutlinerGroup::Named(name).key());
                }
                self.commit(cx, scene);
                self.note(
                    cx,
                    &name.map_or_else(
                        || "Returned to the original hierarchy".to_owned(),
                        |name| format!("Moved to collection · {name}"),
                    ),
                );
                return Ok(true);
            }
        }
        if click(ids!(close_browser)) {
            self.workspace.properties = Properties::Object;
            self.workspace_sync(cx);
            return Ok(true);
        }
        if self
            .view
            .text_input(cx, ids!(asset_filter))
            .changed(a)
            .is_some()
        {
            self.filter_assets(cx);
            return Ok(true);
        }
        if self.view.drop_down(cx, ids!(palette)).selected(a).is_some() {
            self.sync_palette(cx);
            self.view.redraw(cx);
            return Ok(true);
        }
        if click(ids!(pose_fold))
            || click(ids!(placement_fold))
            || click(ids!(size_fold))
        {
            if click(ids!(pose_fold)) {
                self.workspace.pose_closed = !self.workspace.pose_closed;
            }
            if click(ids!(size_fold)) {
                self.workspace.size_closed = !self.workspace.size_closed;
            }
            if click(ids!(placement_fold)) {
                self.workspace.placement_open = !self.workspace.placement_open;
            }
            self.workspace_sync(cx);
            return Ok(true);
        }
        if click(ids!(outliner_options)) {
            self.workspace.tree_options_open = !self.workspace.tree_options_open;
            self.refresh_tree(cx);
            return Ok(true);
        }
        if click(ids!(pick_column)) {
            self.workspace.pick_column = !self.workspace.pick_column;
            self.refresh_tree(cx);
            return Ok(true);
        }
        if let Some(index) = self.view.drop_down(cx, ids!(tree_visibility)).selected(a) {
            self.workspace.tree_visibility = index;
            self.workspace.tree_closed = false;
            self.view.portal_list(cx, ids!(outliner)).set_first_id(0);
            self.refresh_tree(cx);
            return Ok(true);
        }
        if click(ids!(tree_fold)) {
            self.workspace.tree_closed = !self.workspace.tree_closed;
            self.refresh_tree(cx);
            return Ok(true);
        }
        if self
            .view
            .text_input(cx, ids!(tree_filter))
            .changed(a)
            .is_some()
        {
            self.workspace.filter = self.text(cx, ids!(tree_filter));
            self.workspace.tree_closed = false;
            self.view.portal_list(cx, ids!(outliner)).set_first_id(0);
            self.refresh_tree(cx);
            return Ok(true);
        }
        let list = self.view.portal_list(cx, ids!(outliner));
        for (k, row) in list.items_with_actions(a) {
            if let Some(TreeItem::Group {
                key, all_hidden, ..
            }) = self.workspace.rows.get(k)
            {
                if row.button(cx, ids!(group_toggle)).clicked(a)
                    || row.button(cx, ids!(group_collapse)).clicked(a)
                    || row.button(cx, ids!(collection)).clicked(a)
                {
                    if !self.workspace.folded.insert(key.clone()) {
                        self.workspace.folded.remove(key);
                    }
                    self.refresh_tree(cx);
                    return Ok(true);
                }
                if row.button(cx, ids!(group_eye)).clicked(a)
                    || row.button(cx, ids!(group_hidden)).clicked(a)
                {
                    if self.model.is_some() {
                        return Err(
                            "Finish editing the mesh to change collection visibility".into()
                        );
                    }
                    let ids: Vec<_> = self
                        .visible_scene()
                        .instances
                        .iter()
                        .filter(|o| OutlinerGroup::of(o).is_some_and(|g| g.key() == *key))
                        .map(|o| o.id.clone())
                        .collect();
                    for id in ids {
                        if *all_hidden {
                            self.hidden.remove(&id);
                            self.cutaway_hidden.remove(&id);
                        } else {
                            self.hidden.insert(id);
                        }
                    }
                    self.sync(cx);
                    return Ok(true);
                }
                continue;
            }
            if row.button(cx, ids!(branch)).clicked(a) || row.button(cx, ids!(branch_open)).clicked(a) {
                if let Some(TreeItem::Object(i)) = self.workspace.rows.get(k) {
                    let id = self.visible_scene().instances[*i].id.clone();
                    if self.object_row_expanded(&id) {
                        if self.workspace.editing_row.as_ref() == Some(&id) {
                            self.workspace.editing_row = None;
                        }
                        self.workspace.expanded_objects.remove(&id);
                    } else {
                        self.workspace.expanded_objects.insert(id);
                    }
                    self.refresh_tree(cx);
                    self.view.redraw(cx);
                    return Ok(true);
                }
            }
            if row.button(cx, ids!(data_name)).clicked(a) && !self.review_active()
            {
                if let Some(TreeItem::MeshData(i)) = self.workspace.rows.get(k) {
                    let id = self.visible_scene().instances[*i].id.clone();
                    if self.model.is_none() {
                        self.selected = Some(id);
                        self.switch_mode(cx)?;
                    } else if self.model.as_ref().is_some_and(|draft| draft.edits_instance(&id)) {
                        self.show_mesh_data(cx);
                    }
                    return Ok(true);
                }
            }
            let eye =
                row.button(cx, ids!(eye)).clicked(a) || row.button(cx, ids!(eye_closed)).clicked(a);
            let pick = row.button(cx, ids!(allow_pick)).clicked(a)
                || row.button(cx, ids!(skip_pick)).clicked(a);
            if !eye && !pick && !row.button(cx, ids!(object)).clicked(a) {
                continue;
            }
            let Some(TreeItem::Object(i)) = self.workspace.rows.get(k) else {
                continue;
            };
            if pick {
                if self.model.is_some() || self.review_active() {
                    return Ok(true);
                }
                let mut scene = self.editor.scene.clone();
                let object = &mut scene.instances[*i];
                object.viewport_click_through = !object.viewport_click_through;
                let state = if object.viewport_click_through { "ignores viewport clicks" } else { "accepts viewport clicks" };
                let message = format!("{} {state}", object.name);
                self.commit(cx, scene);
                self.note(cx, &message);
                return Ok(true);
            }
            let id = self.visible_scene().instances[*i].id.clone();
            if self.model.is_some() {
                return Err("Finish editing this mesh to change the scene selection".into());
            }
            if eye {
                if !self.hidden.insert(id.clone()) {
                    self.hidden.remove(&id);
                    self.cutaway_hidden.remove(&id);
                }
            } else {
                self.selected = Some(id);
                self.workspace.properties = Properties::Object;
            }
            self.sync(cx);
            return Ok(true);
        }
        for (id, tab) in [
            (ids!(props_object) as &[LiveId], Properties::Object),
            (ids!(props_asset), Properties::Assets),
            (ids!(props_room), Properties::Scene),
        ] {
            if click(id) {
                self.workspace.properties = tab;
                self.workspace_sync(cx);
                self.draw_frame(cx);
                return Ok(true);
            }
        }
        if self.review_active() {
            return Ok(false);
        }
        if click(ids!(solid_shading)) || click(ids!(flat_shading)) {
            self.workspace.flat_shading = click(ids!(flat_shading));
            if let Some(mut viewport) = self.view.model_viewport(cx, ids!(canvas)).borrow_mut() {
                viewport.set_flat(cx, self.workspace.flat_shading);
            }
            self.workspace_sync(cx);
            return Ok(true);
        }
        if click(ids!(wire_overlay)) {
            if let Some(mut viewport) = self.view.model_viewport(cx, ids!(canvas)).borrow_mut() {
                let enabled = viewport.toggle_wire(cx);
                self.highlight(cx, ids!(wire_overlay), enabled);
            }
            return Ok(true);
        }
        if let Some(index) = self.view.drop_down(cx, ids!(mode_switch)).selected(a) {
            if index != usize::from(self.model.is_some()) {
                if let Err(error) = self.switch_mode(cx) {
                    self.workspace_sync(cx);
                    return Err(error);
                }
            }
            return Ok(true);
        }
        if click(ids!(tool_frame)) {
            self.frame_selection(cx);
            return Ok(true);
        }
        for (id, tool) in Self::tool_ids() {
            if click(id) {
                if self.model.is_some() {
                    let index = match tool {
                        ActiveTool::Move => Some(0),
                        ActiveTool::Rotate => Some(1),
                        ActiveTool::Scale => Some(2),
                        _ => None,
                    };
                    if let Some(index) = index {
                        self.select_mesh_tool(cx, index);
                        return Ok(true);
                    }
                }
                self.workspace.tool = tool;
                let text = match tool {
                    ActiveTool::Select => "Select · click an object or mesh component",
                    ActiveTool::Move => "Move · drag the selection or an axis handle",
                    ActiveTool::Rotate => "Rotate · drag horizontally to rotate",
                    ActiveTool::Scale => "Scale · drag horizontally to scale",
                    ActiveTool::Orbit => "Orbit · drag to turn the view",
                    ActiveTool::Pan => "Pan · drag to move the view",
                };
                self.workspace_sync(cx);
                self.note(cx, text);
                return Ok(true);
            }
        }
        Ok(false)
    }
}
