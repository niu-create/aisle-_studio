//! Lifted `SceneStore` and `SurveyStore` (ADR 0003 Phase 2, D4.1–D4.4).
//!
//! Operates purely on `dorobot-studio-core::survey` domain types and disk revisions with zero
//! Makepad `&mut Cx` coupling. Every mutation increments a monotonic `state_rev: u64` for
//! optimistic CAS concurrency and emits `UiInvalidation` so the 3D Makepad viewport redraws on the
//! next frame via `SignalToUI`.

use crate::survey::{
    asset::{Asset, Dimension, Origin, PhysicalAsset, Shape, Unit},
    mesh::{import_mesh, Mesh, Mode, Tool as MeshTool},
    scene::{
        agent_edit::{changed_ids, EditSource},
        validation::Support,
        viewport::{self, Camera, Viewport},
        Instance, Revision, RuleProperty, Scene, SceneEditor, SceneRule, StartArea,
    },
    Survey,
};
use dorobot_agent_bridge::{
    AgentCommand, AgentControllable, AgentError, ApplyMode, CommandResult, SafetyTier, ToolSpec,
    UiInvalidation,
};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::collections::{BTreeMap, HashMap};
use std::fs;
use std::path::{Path, PathBuf};

/// Lightweight 3D viewport overlay flags shared between UI toggles and `scene.set_viewport_overlays`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct ViewportOverlays {
    pub axes: bool,
    pub colliders: bool,
    pub camera_fov: bool,
}

impl Default for ViewportOverlays {
    fn default() -> Self {
        Self {
            axes: true,
            colliders: false,
            camera_fov: false,
        }
    }
}

/// A staged preview transaction held before `resolve_tx(commit = true | false)`.
#[derive(Clone, Debug)]
pub struct StagedSceneTx {
    pub tx_id: String,
    pub base_rev: u64,
    pub summary: String,
    pub candidate: Scene,
    pub affected_ids: Vec<String>,
    pub edit_source: EditSource,
}

/// Snapshot exported to `SceneEditorPane` whenever `SceneStore` mutates.
#[derive(Clone, Debug)]
pub struct SceneUiExport {
    pub scene: Scene,
    pub pinned: HashMap<Revision, Asset>,
    pub catalog: Vec<Asset>,
    pub selected_id: Option<String>,
    pub candidate: Option<Scene>,
    pub overlays: ViewportOverlays,
    pub state_rev: u64,
}

/// What the Scene page has open and selected, in a few values. Unlike [`SceneUiExport`] it
/// copies neither the scene nor its assets, so it can be read on every frame.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SelectionBrief {
    pub scene_name: String,
    pub object_count: usize,
    pub selected: Option<SelectedObject>,
}

/// The selected object as the operator sees it in the properties panel.
#[derive(Clone, Debug, PartialEq)]
pub struct SelectedObject {
    pub name: String,
    pub position_m: [f64; 3],
    pub yaw_deg: f64,
    /// `None` when the asset the object uses is not loaded.
    pub asset_name: Option<String>,
}

/// UI-decoupled lifted store for the `Scene` stage (ADR 0003 D4.1).
pub struct SceneStore {
    aisle_root: PathBuf,
    survey: Survey,
    editor: SceneEditor,
    pinned: HashMap<Revision, Asset>,
    catalog: Vec<Asset>,
    selected_id: Option<String>,
    overlays: ViewportOverlays,
    staged: BTreeMap<String, StagedSceneTx>,
    robot_reach_m: f64,
    state_rev: u64,
}

impl SceneStore {
    pub fn new(aisle_root: PathBuf) -> Self {
        let survey = Survey::new(aisle_root.join("survey"));
        let catalog = survey.assets().unwrap_or_default();
        let mut pinned = HashMap::new();
        for asset in &catalog {
            pinned.insert(
                Revision {
                    id: asset.id.clone(),
                    revision: asset.revision,
                },
                asset.clone(),
            );
        }
        Self {
            aisle_root,
            survey,
            editor: SceneEditor::default(),
            pinned,
            catalog,
            selected_id: None,
            overlays: ViewportOverlays::default(),
            staged: BTreeMap::new(),
            robot_reach_m: 0.95,
            state_rev: 1,
        }
    }

    pub fn set_robot_reach_m(&mut self, reach_m: f64) {
        if reach_m.is_finite() && reach_m > 0.1 {
            self.robot_reach_m = reach_m;
        }
    }

    pub fn survey(&self) -> &Survey {
        &self.survey
    }

    pub fn scene(&self) -> &Scene {
        &self.editor.scene
    }

    pub fn pinned(&self) -> &HashMap<Revision, Asset> {
        &self.pinned
    }

    pub fn overlays(&self) -> ViewportOverlays {
        self.overlays
    }

    /// Synchronize a manual edit performed directly in Makepad `SceneEditorPane` into `SceneStore`,
    /// bumping `state_rev` so any in-flight stale agent command fails fast with `ConflictStaleRevision`.
    /// Guarded by `expected_base_rev`: returns `None` without modifying state if a concurrent socket
    /// mutation already advanced `state_rev`, signaling the caller to pull from `SceneStore` instead.
    pub fn sync_from_ui(
        &mut self,
        expected_base_rev: Option<u64>,
        scene: Scene,
        pinned: HashMap<Revision, Asset>,
        catalog: Vec<Asset>,
        selected_id: Option<String>,
    ) -> Option<u64> {
        if let Some(base) = expected_base_rev {
            if self.state_rev != base {
                return None;
            }
        }
        let changed = self.editor.scene != scene || self.selected_id != selected_id;
        if changed {
            if self.editor.scene.id != scene.id {
                self.editor.open(scene);
            } else {
                self.editor.change(scene);
            }
            self.pinned.extend(pinned);
            self.catalog = catalog;
            self.selected_id = selected_id;
            self.staged.clear();
            self.state_rev += 1;
        }
        Some(self.state_rev)
    }

    /// Export current canonical scene state for the Makepad `SceneEditorPane` to display.
    pub fn selection_brief(&self) -> SelectionBrief {
        let scene = &self.editor.scene;
        let selected = self
            .selected_id
            .as_ref()
            .and_then(|id| scene.instances.iter().find(|i| &i.id == id))
            .map(|inst| SelectedObject {
                name: inst.name.clone(),
                position_m: inst.position_m,
                yaw_deg: inst.yaw_deg,
                asset_name: self.pinned.get(&inst.asset).map(|a| a.name.clone()),
            });
        SelectionBrief { scene_name: scene.name.clone(), object_count: scene.instances.len(), selected }
    }

    pub fn export_for_ui(&self) -> SceneUiExport {
        let candidate = self
            .staged
            .values()
            .next_back()
            .map(|tx| tx.candidate.clone());
        SceneUiExport {
            scene: self.editor.scene.clone(),
            pinned: self.pinned.clone(),
            catalog: self.catalog.clone(),
            selected_id: self.selected_id.clone(),
            candidate,
            overlays: self.overlays,
            state_rev: self.state_rev,
        }
    }

    /// Open a saved scene revision (or default empty scene) directly into `SceneStore`.
    pub fn open_scene_revision(&mut self, pin: &Revision) -> Result<u64, AgentError> {
        let scene = self
            .survey
            .scene_revision(pin)
            .map_err(|e| AgentError::InvalidArgs(e.to_string()))?;
        let pinned = self
            .survey
            .pinned_assets(&scene)
            .map_err(|e| AgentError::InvalidArgs(e.to_string()))?;
        self.pinned.extend(pinned);
        self.reload_catalog();
        self.editor.open(scene);
        self.selected_id = self.editor.scene.instances.first().map(|i| i.id.clone());
        self.staged.clear();
        self.state_rev += 1;
        Ok(self.state_rev)
    }

    /// Reload saved asset catalog from disk without resetting the working scene.
    pub fn reload_catalog(&mut self) {
        if let Ok(assets) = self.survey.assets() {
            for asset in &assets {
                self.pinned.insert(
                    Revision {
                        id: asset.id.clone(),
                        revision: asset.revision,
                    },
                    asset.clone(),
                );
            }
            self.catalog = assets;
        }
    }

    fn ensure_pinned(&mut self, rev: &Revision) -> Result<Asset, AgentError> {
        if let Some(a) = self.pinned.get(rev) {
            return Ok(a.clone());
        }
        let asset = self
            .survey
            .asset_revision(rev)
            .map_err(|e| AgentError::InvalidArgs(format!("missing asset revision: {e}")))?;
        self.pinned.insert(rev.clone(), asset.clone());
        Ok(asset)
    }

    fn resolve_asset(&self, selector: &str) -> Result<Asset, AgentError> {
        let needle = selector.trim();
        if needle.is_empty() {
            return Err(AgentError::InvalidArgs("asset selector is empty".into()));
        }
        if let Some(a) = self.catalog.iter().find(|a| a.id == needle) {
            return Ok(a.clone());
        }
        let matches: Vec<_> = self
            .catalog
            .iter()
            .filter(|a| a.name.eq_ignore_ascii_case(needle))
            .collect();
        match matches.as_slice() {
            [only] => Ok((*only).clone()),
            [] => Err(AgentError::InvalidArgs(format!(
                "no asset found matching `{needle}`"
            ))),
            many => Err(AgentError::InvalidArgs(format!(
                "ambiguous asset name `{needle}`; matching IDs: {}",
                many.iter()
                    .map(|a| a.id.as_str())
                    .collect::<Vec<_>>()
                    .join(", ")
            ))),
        }
    }

    fn resolve_instance_idx(scene: &Scene, selector: &str) -> Result<usize, AgentError> {
        let needle = selector.trim();
        if needle.is_empty() {
            return Err(AgentError::InvalidArgs("instance selector is empty".into()));
        }
        if let Some(idx) = scene.instances.iter().position(|i| i.id == needle) {
            return Ok(idx);
        }
        let exact: Vec<usize> = scene
            .instances
            .iter()
            .enumerate()
            .filter(|(_, i)| i.name.eq_ignore_ascii_case(needle))
            .map(|(idx, _)| idx)
            .collect();
        match exact.as_slice() {
            [idx] => Ok(*idx),
            [] => Err(AgentError::InvalidArgs(format!(
                "no scene object matching `{needle}`"
            ))),
            many => {
                let ids: Vec<_> = many
                    .iter()
                    .map(|&idx| format!("{} ({})", scene.instances[idx].name, scene.instances[idx].id))
                    .collect();
                Err(AgentError::InvalidArgs(format!(
                    "ambiguous object `{needle}`; disambiguate with one of: {}",
                    ids.join(", ")
                )))
            }
        }
    }

    fn world_aabb(inst: &Instance, asset: Option<&Asset>) -> Option<([f64; 3], [f64; 3])> {
        let asset = asset?;
        if asset.geometry.colliders.is_empty() {
            return None;
        }
        let (sin, cos) = inst.yaw_deg.to_radians().sin_cos();
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        for c in &asset.geometry.colliders {
            let cx = inst.position_m[0] + cos * c.center_m[0] - sin * c.center_m[1];
            let cy = inst.position_m[1] + sin * c.center_m[0] + cos * c.center_m[1];
            let cz = inst.position_m[2] + c.center_m[2];
            let hx = 0.5 * (cos.abs() * c.size_m[0] + sin.abs() * c.size_m[1]);
            let hy = 0.5 * (sin.abs() * c.size_m[0] + cos.abs() * c.size_m[1]);
            let hz = 0.5 * c.size_m[2];
            lo[0] = lo[0].min(cx - hx);
            lo[1] = lo[1].min(cy - hy);
            lo[2] = lo[2].min(cz - hz);
            hi[0] = hi[0].max(cx + hx);
            hi[1] = hi[1].max(cy + hy);
            hi[2] = hi[2].max(cz + hz);
        }
        Some((lo, hi))
    }

    fn validation_issues_json(scene: &Scene, pinned: &HashMap<Revision, Asset>) -> Vec<Value> {
        scene
            .issues(pinned)
            .into_iter()
            .map(|issue| {
                let name = scene
                    .instances
                    .iter()
                    .find(|i| i.id == issue.instance)
                    .map(|i| i.name.clone())
                    .unwrap_or_default();
                json!({
                    "instance_id": issue.instance,
                    "instance_name": name,
                    "message": issue.message,
                })
            })
            .collect()
    }

    fn build_snapshot(&self) -> Value {
        let scene = &self.editor.scene;
        let [rx, ry, _] = scene.registration.robot_xy_yaw;
        let instances: Vec<Value> = scene
            .instances
            .iter()
            .map(|inst| {
                let asset = self.pinned.get(&inst.asset);
                let aabb = Self::world_aabb(inst, asset).map(|(lo, hi)| json!({"min": lo, "max": hi}));
                let dist_robot = (inst.position_m[0] - rx).hypot(inst.position_m[1] - ry);
                let physics = asset.map(|a| {
                    json!({
                        "material": a.physics.material.value,
                        "appearance": a.physics.appearance.value,
                        "mass_kg": a.physics.mass_kg.value,
                        "friction": a.physics.friction.value,
                        "restitution": a.physics.restitution.value,
                        "movable": a.physics.movable.value,
                        "graspable": a.physics.graspable.value,
                        "shape": a.physics.shape,
                    })
                });
                let surfaces: Vec<Value> = asset
                    .map(|a| {
                        a.geometry
                            .surfaces
                            .iter()
                            .map(|s| {
                                json!({
                                    "name": s.name,
                                    "center_m": s.center_m,
                                    "size_m": s.size_m,
                                })
                            })
                            .collect()
                    })
                    .unwrap_or_default();
                json!({
                    "id": inst.id,
                    "name": inst.name,
                    "asset": inst.asset,
                    "position_m": inst.position_m,
                    "rotation_deg": [0.0, 0.0, inst.yaw_deg],
                    "yaw_deg": inst.yaw_deg,
                    "aabb_world_m": aabb,
                    "physics": physics,
                    "collider_count": asset.map_or(0, |a| a.geometry.colliders.len()),
                    "surfaces": surfaces,
                    "support": inst.support,
                    "collection": inst.collection,
                    "start_area": inst.start_area,
                    "distance_from_robot_m": (dist_robot * 1000.0).round() / 1000.0,
                    "within_robot_reach": dist_robot <= self.robot_reach_m,
                })
            })
            .collect();
        let catalog: Vec<Value> = self
            .catalog
            .iter()
            .map(|a| {
                json!({
                    "id": a.id,
                    "revision": a.revision,
                    "name": a.name,
                    "category": a.category,
                    "shape": a.physics.shape,
                    "appearance": a.physics.appearance.value,
                    "movable": a.physics.movable.value,
                    "graspable": a.physics.graspable.value,
                    "surfaces": a.geometry.surfaces.iter().map(|s| s.name.clone()).collect::<Vec<_>>(),
                })
            })
            .collect();
        let issues = Self::validation_issues_json(scene, &self.pinned);
        let staged: Vec<Value> = self
            .staged
            .values()
            .map(|tx| {
                json!({
                    "tx_id": tx.tx_id,
                    "summary": tx.summary,
                    "affected_ids": tx.affected_ids,
                })
            })
            .collect();
        json!({
            "state_rev": self.state_rev,
            "scene_id": scene.id,
            "revision": scene.revision,
            "name": scene.name,
            "room_m": scene.room_m,
            "registration": scene.registration,
            "robot_reach_m": self.robot_reach_m,
            "selected_id": self.selected_id,
            "instances": instances,
            "instance_count": scene.instances.len(),
            "catalog": catalog,
            "rules": scene.rules,
            "viewport_overlays": self.overlays,
            "staged_previews": staged,
            "validation_issues": issues,
            "issue_count": issues.len(),
        })
    }

    fn op_create_asset(&mut self, args: &Value) -> Result<Value, AgentError> {
        let name = args
            .get("name")
            .and_then(Value::as_str)
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .ok_or_else(|| AgentError::InvalidArgs("missing non-empty `name`".into()))?;
        let dims = parse_vec3(args.get("dimensions_m"), [0.5, 0.5, 0.5])?;
        if dims.iter().any(|&v| !v.is_finite() || v <= 0.0) {
            return Err(AgentError::InvalidArgs(
                "`dimensions_m` values must be positive finite metres".into(),
            ));
        }
        let shape = match args
            .get("shape")
            .and_then(Value::as_str)
            .unwrap_or("box")
            .to_ascii_lowercase()
            .as_str()
        {
            "four_leg_table" | "table" => Shape::FourLegTable,
            _ => Shape::Box,
        };
        let phys_v = args.get("physics").unwrap_or(&Value::Null);
        let mut physics = PhysicalAsset::default();
        physics.shape = shape;
        if let Some(m) = phys_v.get("material").and_then(Value::as_str) {
            physics.material.edit(m.to_owned());
        }
        let appearance = args
            .get("appearance")
            .and_then(Value::as_str)
            .or_else(|| phys_v.get("appearance").and_then(Value::as_str));
        if let Some(app) = appearance {
            physics.appearance.edit(app.to_owned());
        }
        if let Some(f) = phys_v.get("friction").and_then(Value::as_f64) {
            physics.friction.edit(f);
        }
        if let Some(r) = phys_v.get("restitution").and_then(Value::as_f64) {
            physics.restitution.edit(r);
        }
        if let Some(m) = phys_v.get("movable").and_then(Value::as_bool) {
            physics.movable.edit(m);
        }
        if let Some(g) = phys_v.get("graspable").and_then(Value::as_bool) {
            physics.graspable.edit(g);
            if g {
                physics.movable.edit(true);
            }
        }
        if let Some(mass) = phys_v.get("mass_kg").and_then(Value::as_f64) {
            physics.mass_kg.edit(Some(mass));
        } else if physics.movable.value {
            physics.mass_kg.edit(Some(0.25));
        }
        if let Some(sname) = args
            .get("surface_name")
            .and_then(Value::as_str)
            .or_else(|| {
                args.get("surfaces")
                    .and_then(Value::as_array)
                    .and_then(|arr| arr.first())
                    .and_then(Value::as_str)
            })
        {
            physics.surface_name.edit(sname.to_owned());
        }

        let category = args
            .get("category")
            .and_then(Value::as_str)
            .unwrap_or(if shape == Shape::FourLegTable {
                "Furniture"
            } else if physics.graspable.value {
                "Manipulable"
            } else {
                "Object"
            })
            .to_owned();

        let draft = Asset {
            name: name.to_owned(),
            category,
            dimensions: dims.map(|value| {
                Some(Dimension {
                    value,
                    unit: Unit::M,
                    provenance: Origin::Operator,
                })
            }),
            physics,
            ..Default::default()
        };
        let saved = self
            .survey
            .save_asset(&draft)
            .map_err(|e| AgentError::InvalidArgs(format!("save_asset failed: {e}")))?;
        let pin = Revision {
            id: saved.id.clone(),
            revision: saved.revision,
        };
        self.pinned.insert(pin.clone(), saved.clone());
        self.reload_catalog();
        self.state_rev += 1;
        Ok(json!({
            "asset": {
                "id": saved.id,
                "revision": saved.revision,
                "name": saved.name,
                "shape": saved.physics.shape,
                "surfaces": saved.geometry.surfaces.iter().map(|s| s.name.clone()).collect::<Vec<_>>(),
                "collider_count": saved.geometry.colliders.len(),
            },
            "state_rev": self.state_rev,
        }))
    }

    fn op_import_mesh(&mut self, args: &Value) -> Result<Value, AgentError> {
        let path_str = args
            .get("path")
            .and_then(Value::as_str)
            .ok_or_else(|| AgentError::InvalidArgs("missing `path`".into()))?;
        let path = Path::new(path_str);
        let parts = import_mesh(path)
            .map_err(|e| AgentError::InvalidArgs(format!("mesh import failed: {e}")))?;
        let (part_name, mesh) = parts
            .into_iter()
            .next()
            .ok_or_else(|| AgentError::InvalidArgs("imported mesh file contained no geometry".into()))?;
        let name = args
            .get("name")
            .and_then(Value::as_str)
            .filter(|s| !s.trim().is_empty())
            .map(str::to_owned)
            .unwrap_or(part_name);
        let mut physics = PhysicalAsset::default();
        if let Some(p) = args.get("physics") {
            if let Some(m) = p.get("movable").and_then(Value::as_bool) {
                physics.movable.edit(m);
            }
            if let Some(g) = p.get("graspable").and_then(Value::as_bool) {
                physics.graspable.edit(g);
            }
            if let Some(f) = p.get("friction").and_then(Value::as_f64) {
                physics.friction.edit(f);
            }
            if let Some(mass) = p.get("mass_kg").and_then(Value::as_f64) {
                physics.mass_kg.edit(Some(mass));
            }
        }
        let draft = Asset {
            name,
            category: "Imported mesh".into(),
            physics,
            mesh: Some(mesh),
            ..Default::default()
        };
        let saved = self
            .survey
            .import_mesh_asset(&draft)
            .map_err(|e| AgentError::InvalidArgs(format!("import_mesh_asset failed: {e}")))?;
        let pin = Revision {
            id: saved.id.clone(),
            revision: saved.revision,
        };
        self.pinned.insert(pin, saved.clone());
        self.reload_catalog();
        self.state_rev += 1;
        Ok(json!({
            "asset_id": saved.id,
            "revision": saved.revision,
            "name": saved.name,
            "collider_count": saved.geometry.colliders.len(),
            "state_rev": self.state_rev,
        }))
    }

    fn op_patch(&mut self, cmd: &AgentCommand) -> Result<Value, AgentError> {
        let ops = cmd
            .args
            .get("ops")
            .and_then(Value::as_array)
            .ok_or_else(|| AgentError::InvalidArgs("missing `ops` array".into()))?;
        if ops.is_empty() {
            return Err(AgentError::InvalidArgs("`ops` must contain at least one operation".into()));
        }
        let before = self.editor.scene.clone();
        let mut next = before.clone();
        let mut created_ids: Vec<String> = Vec::new();
        let mut op_notes: Vec<String> = Vec::new();

        for op_v in ops {
            let kind = op_v
                .get("op")
                .or_else(|| op_v.get("action"))
                .and_then(Value::as_str)
                .ok_or_else(|| AgentError::InvalidArgs("each op requires `op` string".into()))?;
            match kind {
                "add" => {
                    let asset_sel = op_v
                        .get("asset")
                        .or_else(|| op_v.get("asset_id"))
                        .and_then(Value::as_str)
                        .ok_or_else(|| AgentError::InvalidArgs("`add` requires `asset`".into()))?;
                    let asset = self.resolve_asset(asset_sel)?;
                    let pos = parse_vec3(op_v.get("position_m").or_else(|| op_v.get("xyz_m")), [0.0, 0.0, 0.0])?;
                    let id = next
                        .place(&asset, pos)
                        .map_err(|e| AgentError::InvalidArgs(e.to_string()))?;
                    let inst = next.instances.last_mut().unwrap();
                    if let Some(yaw) = op_v.get("yaw_deg").and_then(Value::as_f64) {
                        inst.yaw_deg = yaw;
                    }
                    if let Some(name) = op_v.get("name").and_then(Value::as_str).filter(|s| !s.trim().is_empty()) {
                        inst.name = name.trim().to_owned();
                    }
                    if let Some(col) = op_v.get("collection").and_then(Value::as_str) {
                        inst.collection = Some(col.trim().to_owned());
                    }
                    self.pinned.insert(
                        Revision {
                            id: asset.id.clone(),
                            revision: asset.revision,
                        },
                        asset,
                    );
                    created_ids.push(id.clone());
                    op_notes.push(format!("add {}", inst.name));
                }
                "translate" => {
                    let sel = op_v
                        .get("target")
                        .or_else(|| op_v.get("instance"))
                        .and_then(Value::as_str)
                        .ok_or_else(|| AgentError::InvalidArgs("`translate` requires `target`".into()))?;
                    let idx = Self::resolve_instance_idx(&next, sel)?;
                    let delta = parse_vec3(op_v.get("delta_m").or_else(|| op_v.get("xyz_m")), [0.0, 0.0, 0.0])?;
                    for (p, d) in next.instances[idx].position_m.iter_mut().zip(delta) {
                        *p += d;
                    }
                    op_notes.push(format!("translate {}", next.instances[idx].name));
                }
                "rotate" => {
                    let sel = op_v
                        .get("target")
                        .or_else(|| op_v.get("instance"))
                        .and_then(Value::as_str)
                        .ok_or_else(|| AgentError::InvalidArgs("`rotate` requires `target`".into()))?;
                    let idx = Self::resolve_instance_idx(&next, sel)?;
                    let dyaw = op_v
                        .get("yaw_deg")
                        .or_else(|| op_v.get("delta_deg"))
                        .and_then(Value::as_f64)
                        .ok_or_else(|| AgentError::InvalidArgs("`rotate` requires `yaw_deg`".into()))?;
                    next.instances[idx].yaw_deg += dyaw;
                    op_notes.push(format!("rotate {}", next.instances[idx].name));
                }
                "pose" => {
                    let sel = op_v
                        .get("target")
                        .or_else(|| op_v.get("instance"))
                        .and_then(Value::as_str)
                        .ok_or_else(|| AgentError::InvalidArgs("`pose` requires `target`".into()))?;
                    let idx = Self::resolve_instance_idx(&next, sel)?;
                    if let Some(pos_v) = op_v.get("position_m").or_else(|| op_v.get("xyz_m")) {
                        next.instances[idx].position_m = parse_vec3(Some(pos_v), next.instances[idx].position_m)?;
                    }
                    if let Some(yaw) = op_v.get("yaw_deg").and_then(Value::as_f64) {
                        next.instances[idx].yaw_deg = yaw;
                    }
                    op_notes.push(format!("pose {}", next.instances[idx].name));
                }
                "relative" => {
                    let sel = op_v
                        .get("target")
                        .or_else(|| op_v.get("instance"))
                        .and_then(Value::as_str)
                        .ok_or_else(|| AgentError::InvalidArgs("`relative` requires `target`".into()))?;
                    let anchor_sel = op_v
                        .get("anchor")
                        .and_then(Value::as_str)
                        .ok_or_else(|| AgentError::InvalidArgs("`relative` requires `anchor`".into()))?;
                    let idx = Self::resolve_instance_idx(&next, sel)?;
                    let anchor_idx = Self::resolve_instance_idx(&next, anchor_sel)?;
                    let offset = parse_vec3(op_v.get("offset_m").or_else(|| op_v.get("xyz_m")), [0.0, 0.0, 0.0])?;
                    let base = next.instances[anchor_idx].position_m;
                    next.instances[idx].position_m = [base[0] + offset[0], base[1] + offset[1], base[2] + offset[2]];
                    op_notes.push(format!("relative {}", next.instances[idx].name));
                }
                "snap" => {
                    let sel = op_v
                        .get("target")
                        .or_else(|| op_v.get("instance"))
                        .and_then(Value::as_str)
                        .ok_or_else(|| AgentError::InvalidArgs("`snap` requires `target`".into()))?;
                    let idx = Self::resolve_instance_idx(&next, sel)?;
                    let target_id = next.instances[idx].id.clone();
                    let support = if let Some(anchor_sel) = op_v.get("anchor").and_then(Value::as_str) {
                        let anchor_idx = Self::resolve_instance_idx(&next, anchor_sel)?;
                        let surface = op_v
                            .get("surface")
                            .and_then(Value::as_str)
                            .unwrap_or("tabletop")
                            .to_owned();
                        Some(Support {
                            instance: next.instances[anchor_idx].id.clone(),
                            surface,
                        })
                    } else {
                        None
                    };
                    next.snap_to(&target_id, support, &self.pinned)
                        .map_err(|e| AgentError::InvalidArgs(e.to_string()))?;
                    op_notes.push(format!("snap {}", next.instances[idx].name));
                }
                "remove" => {
                    let sel = op_v
                        .get("target")
                        .or_else(|| op_v.get("instance"))
                        .and_then(Value::as_str)
                        .ok_or_else(|| AgentError::InvalidArgs("`remove` requires `target`".into()))?;
                    let idx = Self::resolve_instance_idx(&next, sel)?;
                    let removed = next.instances.remove(idx);
                    next.rules.retain(|r| r.instance.as_ref() != Some(&removed.id));
                    op_notes.push(format!("remove {}", removed.name));
                }
                "rename" => {
                    let sel = op_v
                        .get("target")
                        .or_else(|| op_v.get("instance"))
                        .and_then(Value::as_str)
                        .ok_or_else(|| AgentError::InvalidArgs("`rename` requires `target`".into()))?;
                    let new_name = op_v
                        .get("name")
                        .and_then(Value::as_str)
                        .map(str::trim)
                        .filter(|s| !s.is_empty())
                        .ok_or_else(|| AgentError::InvalidArgs("`rename` requires non-empty `name`".into()))?;
                    let idx = Self::resolve_instance_idx(&next, sel)?;
                    next.instances[idx].name = new_name.to_owned();
                    op_notes.push(format!("rename -> {new_name}"));
                }
                "set_collection" => {
                    let sel = op_v
                        .get("target")
                        .or_else(|| op_v.get("instance"))
                        .and_then(Value::as_str)
                        .ok_or_else(|| AgentError::InvalidArgs("`set_collection` requires `target`".into()))?;
                    let idx = Self::resolve_instance_idx(&next, sel)?;
                    let id = next.instances[idx].id.clone();
                    let col = op_v.get("collection").and_then(Value::as_str);
                    next.move_to_collection(&id, col)
                        .map_err(|e| AgentError::InvalidArgs(e.to_string()))?;
                    op_notes.push(format!("set_collection {}", next.instances[idx].name));
                }
                "scale_asset" => {
                    let sel = op_v
                        .get("target")
                        .or_else(|| op_v.get("instance"))
                        .and_then(Value::as_str)
                        .ok_or_else(|| AgentError::InvalidArgs("`scale_asset` requires `target`".into()))?;
                    let idx = Self::resolve_instance_idx(&next, sel)?;
                    let factor = parse_vec3(op_v.get("scale"), [1.0, 1.0, 1.0])?;
                    let mut asset = self.ensure_pinned(&next.instances[idx].asset)?;
                    for (axis, dim) in asset.dimensions.iter_mut().enumerate() {
                        if let Some(d) = dim {
                            d.value *= factor[axis];
                        }
                    }
                    if let Some(mesh) = &mut asset.mesh {
                        for v in &mut mesh.vertices {
                            v[0] *= factor[0];
                            v[1] *= factor[1];
                            v[2] *= factor[2];
                        }
                    }
                    let saved = self
                        .survey
                        .save_asset(&asset)
                        .map_err(|e| AgentError::InvalidArgs(e.to_string()))?;
                    let new_pin = Revision {
                        id: saved.id.clone(),
                        revision: saved.revision,
                    };
                    self.pinned.insert(new_pin.clone(), saved);
                    next.instances[idx].asset = new_pin;
                    self.reload_catalog();
                    op_notes.push(format!("scale_asset {}", next.instances[idx].name));
                }
                "set_asset_physics" => {
                    let sel = op_v
                        .get("target")
                        .or_else(|| op_v.get("instance"))
                        .and_then(Value::as_str)
                        .ok_or_else(|| AgentError::InvalidArgs("`set_asset_physics` requires `target`".into()))?;
                    let idx = Self::resolve_instance_idx(&next, sel)?;
                    let mut asset = self.ensure_pinned(&next.instances[idx].asset)?;
                    if let Some(mass) = op_v.get("mass_kg").and_then(Value::as_f64) {
                        asset.physics.mass_kg.edit(Some(mass));
                    }
                    if let Some(f) = op_v.get("friction").and_then(Value::as_f64) {
                        asset.physics.friction.edit(f);
                    }
                    if let Some(r) = op_v.get("restitution").and_then(Value::as_f64) {
                        asset.physics.restitution.edit(r);
                    }
                    if let Some(m) = op_v.get("movable").and_then(Value::as_bool) {
                        asset.physics.movable.edit(m);
                    }
                    if let Some(g) = op_v.get("graspable").and_then(Value::as_bool) {
                        asset.physics.graspable.edit(g);
                    }
                    let saved = self
                        .survey
                        .save_asset(&asset)
                        .map_err(|e| AgentError::InvalidArgs(e.to_string()))?;
                    let new_pin = Revision {
                        id: saved.id.clone(),
                        revision: saved.revision,
                    };
                    self.pinned.insert(new_pin.clone(), saved);
                    next.instances[idx].asset = new_pin;
                    self.reload_catalog();
                    op_notes.push(format!("set_asset_physics {}", next.instances[idx].name));
                }
                "edit_mesh" => {
                    let sel = op_v
                        .get("target")
                        .or_else(|| op_v.get("instance"))
                        .and_then(Value::as_str)
                        .ok_or_else(|| AgentError::InvalidArgs("`edit_mesh` requires `target`".into()))?;
                    let idx = Self::resolve_instance_idx(&next, sel)?;
                    let mut asset = self.ensure_pinned(&next.instances[idx].asset)?;
                    let mut mesh = asset
                        .mesh
                        .clone()
                        .unwrap_or_else(|| Mesh::from_boxes(&asset.geometry.colliders));
                    let tool = match op_v.get("tool").and_then(Value::as_str).unwrap_or("scale") {
                        "move" => MeshTool::Move,
                        "rotate" => MeshTool::Rotate,
                        "extrude" => MeshTool::Extrude,
                        "inset" => MeshTool::Inset,
                        "bevel" => MeshTool::Bevel,
                        _ => MeshTool::Scale,
                    };
                    let axis = op_v.get("axis").and_then(Value::as_u64).unwrap_or(2) as usize;
                    let amount = op_v.get("amount").and_then(Value::as_f64).unwrap_or(1.0);
                    let mut selection = mesh.all(Mode::Face);
                    mesh.edit(&mut selection, tool, axis.min(3), amount)
                        .map_err(|e| AgentError::InvalidArgs(e.to_string()))?;
                    asset.mesh = Some(mesh);
                    let saved = self
                        .survey
                        .save_asset(&asset)
                        .map_err(|e| AgentError::InvalidArgs(e.to_string()))?;
                    let new_pin = Revision {
                        id: saved.id.clone(),
                        revision: saved.revision,
                    };
                    self.pinned.insert(new_pin.clone(), saved);
                    next.instances[idx].asset = new_pin;
                    self.reload_catalog();
                    op_notes.push(format!("edit_mesh {}", next.instances[idx].name));
                }
                other => {
                    return Err(AgentError::InvalidArgs(format!(
                        "unsupported scene.patch op `{other}`"
                    )));
                }
            }
        }

        let affected = changed_ids(&before, &next);
        let instruction = cmd
            .args
            .get("instruction")
            .and_then(Value::as_str)
            .map(str::to_owned)
            .unwrap_or_else(|| op_notes.join(", "));
        let edit_source = EditSource {
            provider: cmd.provenance.runtime.display_name().to_owned(),
            model: Some(cmd.provenance.model.clone()),
            instruction: instruction.clone(),
            request_sha256: (!cmd.provenance.prompt_sha256.is_empty())
                .then(|| cmd.provenance.prompt_sha256.clone()),
            reply_sha256: None,
            bindings: Vec::new(),
            proposed_operations: Vec::new(),
            affected: affected.clone(),
            operator_adjusted: Vec::new(),
        };
        next.edit_history.push(edit_source.clone());

        let issues = Self::validation_issues_json(&next, &self.pinned);
        let mode = match cmd.args.get("apply_mode").and_then(Value::as_str) {
            Some("preview") | Some("preview_only") => ApplyMode::PreviewOnly,
            Some("auto") | Some("auto_commit") => ApplyMode::AutoCommitWithUndo,
            _ => cmd.mode,
        };

        if mode == ApplyMode::PreviewOnly {
            self.staged.insert(
                cmd.tx_id.clone(),
                StagedSceneTx {
                    tx_id: cmd.tx_id.clone(),
                    base_rev: self.state_rev,
                    summary: instruction,
                    candidate: next,
                    affected_ids: affected.clone(),
                    edit_source,
                },
            );
            Ok(json!({
                "status": "preview_staged",
                "tx_id": cmd.tx_id,
                "created_ids": created_ids,
                "affected_ids": affected,
                "validation_issues": issues,
                "issue_count": issues.len(),
                "state_rev": self.state_rev,
            }))
        } else {
            self.editor.change(next);
            if let Some(last_id) = created_ids.last() {
                self.selected_id = Some(last_id.clone());
            }
            self.staged.clear();
            self.state_rev += 1;
            Ok(json!({
                "status": "committed",
                "tx_id": cmd.tx_id,
                "created_ids": created_ids,
                "affected_ids": affected,
                "validation_issues": issues,
                "issue_count": issues.len(),
                "state_rev": self.state_rev,
            }))
        }
    }

    fn op_render_view(&self, args: &Value) -> Result<Value, AgentError> {
        let view = args
            .get("view")
            .and_then(Value::as_str)
            .unwrap_or("top");
        let camera = match view {
            "top" => Camera::new(self.editor.scene.room_m, true),
            "iso" | "perspective" => Camera::architectural(self.editor.scene.room_m, 2.4),
            "robot_head" => {
                let mut c = Camera::new(self.editor.scene.room_m, false);
                c.orbit(0.4, -0.35);
                c
            }
            cam_name => {
                if self.editor.scene.registration.fixed_cameras.contains_key(cam_name) {
                    Camera::architectural(self.editor.scene.room_m, 2.2)
                } else {
                    Camera::new(self.editor.scene.room_m, false)
                }
            }
        };
        let frame = Viewport::render(
            &self.editor.scene,
            &self.pinned,
            camera,
            self.selected_id.as_deref(),
        );
        let dir = self.aisle_root.join("agent-renders");
        fs::create_dir_all(&dir)
            .map_err(|e| AgentError::Protocol(format!("create render dir: {e}")))?;
        let safe_view: String = view
            .chars()
            .map(|c| if c.is_ascii_alphanumeric() || c == '_' || c == '-' { c } else { '_' })
            .collect();
        let path = dir.join(format!("scene-{safe_view}-r{}.png", self.state_rev));
        frame
            .image
            .save(&path)
            .map_err(|e| AgentError::Protocol(format!("write render PNG: {e}")))?;
        let bytes_len = fs::metadata(&path).map(|m| m.len()).unwrap_or(0);
        let overlays = args
            .get("overlays")
            .cloned()
            .unwrap_or_else(|| json!([]));
        Ok(json!({
            "path": path.to_string_lossy(),
            "view": view,
            "width": viewport::WIDTH,
            "height": viewport::HEIGHT,
            "bytes_len": bytes_len,
            "overlays": overlays,
            "state_rev": self.state_rev,
        }))
    }
}

impl AgentControllable for SceneStore {
    fn snapshot(&self) -> Value {
        self.build_snapshot()
    }

    fn state_rev(&self) -> u64 {
        self.state_rev
    }

    fn tool_specs(&self) -> Vec<ToolSpec> {
        vec![
            spec_ro("scene.get_state", "scene", "Return full metric scene state, instances, world AABBs, physics, catalog, registration, overlays, validation_issues, and state_rev.", json!({"type":"object","properties":{}})),
            spec_ro("scene.validate", "scene", "Run collision, support, room-bounds, and robot reach validation on the active scene.", json!({"type":"object","properties":{}})),
            spec_ro("scene.render_view", "scene", "Render a PNG viewport snapshot (`top`, `iso`, `robot_head`, or fixed camera name) for multimodal visual inspection.", json!({"type":"object","properties":{"view":{"type":"string"},"overlays":{"type":"array","items":{"type":"string"}}}})),
            spec_mut("scene.create_asset", "scene", "Create and persist a parametric Box or FourLegTable asset revision in the survey library.", json!({"type":"object","properties":{"name":{"type":"string"},"shape":{"type":"string"},"dimensions_m":{"type":"array"},"physics":{"type":"object"},"surface_name":{"type":"string"},"appearance":{"type":"string"},"expected_state_rev":{"type":"integer"}},"required":["name","expected_state_rev"]})),
            spec_mut("scene.import_mesh", "scene", "Import a local OBJ/STL/GLB mesh into the survey asset library.", json!({"type":"object","properties":{"path":{"type":"string"},"name":{"type":"string"},"physics":{"type":"object"},"expected_state_rev":{"type":"integer"}},"required":["path","expected_state_rev"]})),
            spec_mut("scene.patch", "scene", "Apply typed scene mutations (add, translate, rotate, pose, relative, snap, remove, rename, set_collection, scale_asset, set_asset_physics, edit_mesh) with automatic validation.", json!({"type":"object","properties":{"ops":{"type":"array"},"instruction":{"type":"string"},"apply_mode":{"type":"string"},"expected_state_rev":{"type":"integer"}},"required":["ops","expected_state_rev"]})),
            spec_mut("scene.resolve_preview", "scene", "Commit or discard a staged scene preview transaction by tx_id.", json!({"type":"object","properties":{"tx_id":{"type":"string"},"commit":{"type":"boolean"},"expected_state_rev":{"type":"integer"}},"required":["tx_id","commit","expected_state_rev"]})),
            spec_mut("scene.set_viewport_overlays", "scene", "Toggle XYZ Axes, Colliders, and Camera FOV 3D viewport overlays.", json!({"type":"object","properties":{"axes":{"type":"boolean"},"colliders":{"type":"boolean"},"camera_fov":{"type":"boolean"},"expected_state_rev":{"type":"integer"}},"required":["expected_state_rev"]})),
            spec_mut("scene.resize_room", "scene", "Resize room floor dimensions in metres.", json!({"type":"object","properties":{"width_m":{"type":"number"},"depth_m":{"type":"number"},"expected_state_rev":{"type":"integer"}},"required":["width_m","depth_m","expected_state_rev"]})),
            spec_mut("scene.set_robot_start", "scene", "Set the robot start floor pose (x_m, y_m, yaw_deg) inside the room.", json!({"type":"object","properties":{"x_m":{"type":"number"},"y_m":{"type":"number"},"yaw_deg":{"type":"number"},"expected_state_rev":{"type":"integer"}},"required":["x_m","y_m","yaw_deg","expected_state_rev"]})),
            spec_mut("scene.set_fixed_camera", "scene", "Upsert or remove a room-registered fixed camera pose [x,y,z,r,p,y].", json!({"type":"object","properties":{"name":{"type":"string"},"pose6":{"type":"array"},"remove":{"type":"boolean"},"expected_state_rev":{"type":"integer"}},"required":["name","expected_state_rev"]})),
            spec_mut("scene.set_start_area", "scene", "Configure or clear a randomized start area on an object.", json!({"type":"object","properties":{"target":{"type":"string"},"support":{"type":"object"},"bounds_m":{"type":"array"},"clear":{"type":"boolean"},"expected_state_rev":{"type":"integer"}},"required":["target","expected_state_rev"]})),
            spec_mut("scene.upsert_rule", "scene", "Add, update, or remove a SceneRule domain randomization range.", json!({"type":"object","properties":{"name":{"type":"string"},"property":{"type":"string"},"instance":{"type":"string"},"range":{"type":"array"},"remove":{"type":"boolean"},"expected_state_rev":{"type":"integer"}},"required":["name","expected_state_rev"]})),
            spec_mut("scene.select_and_frame", "scene", "Select an instance by ID or name and frame it in the 3D viewport.", json!({"type":"object","properties":{"target":{"type":"string"},"expected_state_rev":{"type":"integer"}},"required":["target","expected_state_rev"]})),
            spec_mut("scene.save_revision", "scene", "Persist an immutable scene revision to disk (`scenes/<id>/<rev>.json`). A `name` that differs from the open scene's name saves a new scene and leaves the original unchanged; pass `save_as: false` to rename the open scene instead.", json!({"type":"object","properties":{"name":{"type":"string"},"save_as":{"type":"boolean"},"expected_state_rev":{"type":"integer"}},"required":["expected_state_rev"]})),
            spec_mut("scene.undo", "scene", "Undo the last scene edit transaction.", json!({"type":"object","properties":{"expected_state_rev":{"type":"integer"}},"required":["expected_state_rev"]})),
            spec_mut("scene.redo", "scene", "Redo the previously undone scene edit transaction.", json!({"type":"object","properties":{"expected_state_rev":{"type":"integer"}},"required":["expected_state_rev"]})),
        ]
    }

    fn execute_command(&mut self, cmd: &AgentCommand) -> Result<CommandResult, AgentError> {
        let mut inv = UiInvalidation {
            pages: vec!["aisle_scene".into()],
            refresh_pipeline_badges: true,
            refresh_viewport: true,
        };
        let payload = match cmd.op.as_str() {
            "scene.get_state" => {
                inv.refresh_pipeline_badges = false;
                inv.refresh_viewport = false;
                self.build_snapshot()
            }
            "scene.validate" => {
                inv.refresh_pipeline_badges = false;
                inv.refresh_viewport = false;
                let issues = Self::validation_issues_json(&self.editor.scene, &self.pinned);
                json!({
                    "valid": issues.is_empty(),
                    "issue_count": issues.len(),
                    "validation_issues": issues,
                    "state_rev": self.state_rev,
                })
            }
            "scene.render_view" => {
                inv.refresh_pipeline_badges = false;
                inv.refresh_viewport = false;
                self.op_render_view(&cmd.args)?
            }
            "scene.create_asset" => self.op_create_asset(&cmd.args)?,
            "scene.import_mesh" => self.op_import_mesh(&cmd.args)?,
            "scene.patch" => self.op_patch(cmd)?,
            "scene.resolve_preview" => {
                let tx_id = cmd
                    .args
                    .get("tx_id")
                    .and_then(Value::as_str)
                    .ok_or_else(|| AgentError::InvalidArgs("missing `tx_id`".into()))?;
                let commit = cmd
                    .args
                    .get("commit")
                    .and_then(Value::as_bool)
                    .unwrap_or(true);
                let expected = cmd.expected_state_rev.unwrap_or(self.state_rev);
                return self.resolve_tx(tx_id, expected, commit);
            }
            "scene.set_viewport_overlays" => {
                if let Some(v) = cmd.args.get("axes").and_then(Value::as_bool) {
                    self.overlays.axes = v;
                }
                if let Some(v) = cmd.args.get("colliders").and_then(Value::as_bool) {
                    self.overlays.colliders = v;
                }
                if let Some(v) = cmd.args.get("camera_fov").and_then(Value::as_bool) {
                    self.overlays.camera_fov = v;
                }
                self.state_rev += 1;
                json!({ "viewport_overlays": self.overlays, "state_rev": self.state_rev })
            }
            "scene.resize_room" => {
                let w = cmd
                    .args
                    .get("width_m")
                    .and_then(Value::as_f64)
                    .ok_or_else(|| AgentError::InvalidArgs("missing `width_m`".into()))?;
                let d = cmd
                    .args
                    .get("depth_m")
                    .and_then(Value::as_f64)
                    .ok_or_else(|| AgentError::InvalidArgs("missing `depth_m`".into()))?;
                if !w.is_finite() || !d.is_finite() || w <= 0.5 || d <= 0.5 {
                    return Err(AgentError::InvalidArgs("room dimensions must be > 0.5 m".into()));
                }
                let mut next = self.editor.scene.clone();
                next.room_m = [w, d];
                next.registration
                    .check(next.room_m)
                    .map_err(|e| AgentError::InvalidArgs(e.to_string()))?;
                self.editor.change(next);
                self.state_rev += 1;
                json!({ "room_m": self.editor.scene.room_m, "state_rev": self.state_rev })
            }
            "scene.set_robot_start" => {
                let x = cmd
                    .args
                    .get("x_m")
                    .and_then(Value::as_f64)
                    .ok_or_else(|| AgentError::InvalidArgs("missing `x_m`".into()))?;
                let y = cmd
                    .args
                    .get("y_m")
                    .and_then(Value::as_f64)
                    .ok_or_else(|| AgentError::InvalidArgs("missing `y_m`".into()))?;
                let yaw = cmd
                    .args
                    .get("yaw_deg")
                    .and_then(Value::as_f64)
                    .ok_or_else(|| AgentError::InvalidArgs("missing `yaw_deg`".into()))?;
                let mut next = self.editor.scene.clone();
                next.registration.robot_xy_yaw = [x, y, yaw];
                next.registration
                    .check(next.room_m)
                    .map_err(|e| AgentError::InvalidArgs(e.to_string()))?;
                self.editor.change(next);
                self.state_rev += 1;
                json!({
                    "robot_xy_yaw": self.editor.scene.registration.robot_xy_yaw,
                    "state_rev": self.state_rev,
                })
            }
            "scene.set_fixed_camera" => {
                let name = cmd
                    .args
                    .get("name")
                    .and_then(Value::as_str)
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                    .ok_or_else(|| AgentError::InvalidArgs("missing `name`".into()))?;
                let mut next = self.editor.scene.clone();
                if cmd.args.get("remove").and_then(Value::as_bool) == Some(true) {
                    next.registration.fixed_cameras.remove(name);
                } else {
                    let arr = cmd
                        .args
                        .get("pose6")
                        .and_then(Value::as_array)
                        .filter(|a| a.len() == 6)
                        .ok_or_else(|| AgentError::InvalidArgs("missing 6-element `pose6`".into()))?;
                    let mut pose = [0.0; 6];
                    for (i, v) in arr.iter().enumerate() {
                        pose[i] = v
                            .as_f64()
                            .ok_or_else(|| AgentError::InvalidArgs("non-numeric `pose6` entry".into()))?;
                    }
                    next.registration.fixed_cameras.insert(name.to_owned(), pose);
                }
                next.registration
                    .check(next.room_m)
                    .map_err(|e| AgentError::InvalidArgs(e.to_string()))?;
                self.editor.change(next);
                self.state_rev += 1;
                json!({
                    "fixed_cameras": self.editor.scene.registration.fixed_cameras,
                    "state_rev": self.state_rev,
                })
            }
            "scene.set_start_area" => {
                let target = cmd
                    .args
                    .get("target")
                    .and_then(Value::as_str)
                    .ok_or_else(|| AgentError::InvalidArgs("missing `target`".into()))?;
                let mut next = self.editor.scene.clone();
                let idx = Self::resolve_instance_idx(&next, target)?;
                if cmd.args.get("clear").and_then(Value::as_bool) == Some(true) {
                    next.instances[idx].start_area = None;
                } else {
                    let support = cmd
                        .args
                        .get("support")
                        .and_then(|v| serde_json::from_value::<Support>(v.clone()).ok());
                    let bounds_m = cmd
                        .args
                        .get("bounds_m")
                        .and_then(|v| serde_json::from_value::<[[f64; 2]; 2]>(v.clone()).ok());
                    let area = StartArea { support, bounds_m };
                    next.start_area_outline(&next.instances[idx], &area, &self.pinned)
                        .map_err(|e| AgentError::InvalidArgs(e.to_string()))?;
                    next.instances[idx].start_area = Some(area);
                }
                self.editor.change(next);
                self.state_rev += 1;
                json!({ "target": target, "state_rev": self.state_rev })
            }
            "scene.upsert_rule" => {
                let name = cmd
                    .args
                    .get("name")
                    .and_then(Value::as_str)
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                    .ok_or_else(|| AgentError::InvalidArgs("missing `name`".into()))?;
                let mut next = self.editor.scene.clone();
                next.rules.retain(|r| r.name != name);
                if cmd.args.get("remove").and_then(Value::as_bool) != Some(true) {
                    let prop = match cmd.args.get("property").and_then(Value::as_str).unwrap_or("x") {
                        "x" => RuleProperty::X,
                        "y" => RuleProperty::Y,
                        "z" => RuleProperty::Z,
                        "yaw" => RuleProperty::Yaw,
                        "friction" => RuleProperty::Friction,
                        "ambient" => RuleProperty::Ambient,
                        other => return Err(AgentError::InvalidArgs(format!("unknown rule property `{other}`"))),
                    };
                    let range_arr = cmd
                        .args
                        .get("range")
                        .and_then(Value::as_array)
                        .filter(|a| a.len() == 2)
                        .ok_or_else(|| AgentError::InvalidArgs("missing 2-element `range`".into()))?;
                    let range = [
                        range_arr[0].as_f64().ok_or_else(|| AgentError::InvalidArgs("invalid range[0]".into()))?,
                        range_arr[1].as_f64().ok_or_else(|| AgentError::InvalidArgs("invalid range[1]".into()))?,
                    ];
                    let instance = if prop == RuleProperty::Ambient {
                        None
                    } else {
                        let sel = cmd
                            .args
                            .get("instance")
                            .and_then(Value::as_str)
                            .ok_or_else(|| AgentError::InvalidArgs("non-ambient rule requires `instance`".into()))?;
                        let idx = Self::resolve_instance_idx(&next, sel)?;
                        Some(next.instances[idx].id.clone())
                    };
                    let rule = SceneRule {
                        name: name.to_owned(),
                        property: prop,
                        instance,
                        range,
                    };
                    rule.check(&next)
                        .map_err(|e| AgentError::InvalidArgs(e.to_string()))?;
                    next.rules.push(rule);
                }
                self.editor.change(next);
                self.state_rev += 1;
                json!({ "rules": self.editor.scene.rules, "state_rev": self.state_rev })
            }
            "scene.select_and_frame" => {
                let target = cmd
                    .args
                    .get("target")
                    .and_then(Value::as_str)
                    .ok_or_else(|| AgentError::InvalidArgs("missing `target`".into()))?;
                let idx = Self::resolve_instance_idx(&self.editor.scene, target)?;
                let id = self.editor.scene.instances[idx].id.clone();
                let name = self.editor.scene.instances[idx].name.clone();
                self.selected_id = Some(id.clone());
                self.state_rev += 1;
                json!({ "selected_id": id, "selected_name": name, "state_rev": self.state_rev })
            }
            "scene.save_revision" => {
                let mut draft = self.editor.scene.clone();
                let mut new_name = false;
                if let Some(name) = cmd
                    .args
                    .get("name")
                    .and_then(Value::as_str)
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                {
                    new_name = draft.reference().is_some() && name != draft.name.trim();
                    draft.name = name.to_owned();
                }
                // A new name for a scene that is already in the library saves a new scene and
                // leaves the original (its name and its revisions) as it was. Renaming the open
                // scene has to be asked for in so many words: `save_as: false`.
                let save_as = cmd.args.get("save_as").and_then(Value::as_bool).unwrap_or(new_name);
                let saved = self
                    .survey
                    .save_scene(&draft, save_as)
                    .map_err(|e| AgentError::InvalidArgs(format!("save_scene failed: {e}")))?;
                let issues = Self::validation_issues_json(&saved, &self.pinned);
                self.editor.scene = saved.clone();
                self.staged.clear();
                self.state_rev += 1;
                inv.pages.push("aisle_task".into());
                json!({
                    "scene_id": saved.id,
                    "revision": saved.revision,
                    "name": saved.name,
                    "instance_count": saved.instances.len(),
                    "issue_count": issues.len(),
                    "state_rev": self.state_rev,
                })
            }
            "scene.undo" => {
                let before_count = self.editor.scene.instances.len();
                self.editor.undo();
                self.staged.clear();
                self.state_rev += 1;
                json!({
                    "undone": true,
                    "before_instance_count": before_count,
                    "instance_count": self.editor.scene.instances.len(),
                    "state_rev": self.state_rev,
                })
            }
            "scene.redo" => {
                self.editor.redo();
                self.staged.clear();
                self.state_rev += 1;
                json!({
                    "redone": true,
                    "instance_count": self.editor.scene.instances.len(),
                    "state_rev": self.state_rev,
                })
            }
            other => return Err(AgentError::UnknownTool(other.to_owned())),
        };
        Ok(CommandResult {
            payload,
            state_rev: self.state_rev,
            invalidation: inv,
        })
    }

    fn resolve_tx(
        &mut self,
        tx_id: &str,
        expected_state_rev: u64,
        commit: bool,
    ) -> Result<CommandResult, AgentError> {
        if expected_state_rev != self.state_rev {
            return Err(AgentError::ConflictStaleRevision {
                expected: Some(expected_state_rev),
                current: self.state_rev,
            });
        }
        let tx = self
            .staged
            .remove(tx_id)
            .ok_or_else(|| AgentError::InvalidArgs(format!("unknown staged tx `{tx_id}`")))?;
        if tx.base_rev != self.state_rev {
            return Err(AgentError::ConflictStaleRevision {
                expected: Some(tx.base_rev),
                current: self.state_rev,
            });
        }
        if commit {
            self.editor.change(tx.candidate);
            self.staged.clear();
        }
        self.state_rev += 1;
        let issues = Self::validation_issues_json(&self.editor.scene, &self.pinned);
        Ok(CommandResult {
            payload: json!({
                "tx_id": tx_id,
                "status": if commit { "applied" } else { "discarded" },
                "affected_ids": tx.affected_ids,
                "issue_count": issues.len(),
                "state_rev": self.state_rev,
            }),
            state_rev: self.state_rev,
            invalidation: UiInvalidation {
                pages: vec!["aisle_scene".into()],
                refresh_pipeline_badges: true,
                refresh_viewport: true,
            },
        })
    }
}

/// UI-decoupled lifted store for `Scene -> Photos & Assets` (`SurveyPane`, ADR 0003 D4.1).
pub struct SurveyStore {
    survey: Survey,
    active_photo_id: Option<String>,
    draft: Asset,
    proposals: Vec<Value>,
    state_rev: u64,
}

impl SurveyStore {
    pub fn new(aisle_root: PathBuf) -> Self {
        let survey = Survey::new(aisle_root.join("survey"));
        let active_photo_id = survey
            .list()
            .ok()
            .and_then(|list| list.first().map(|p| p.id.clone()));
        Self {
            survey,
            active_photo_id,
            draft: Asset::default(),
            proposals: Vec::new(),
            state_rev: 1,
        }
    }
}

impl AgentControllable for SurveyStore {
    fn snapshot(&self) -> Value {
        let photos = self.survey.list().unwrap_or_default();
        json!({
            "state_rev": self.state_rev,
            "photo_count": photos.len(),
            "photos": photos,
            "active_photo_id": self.active_photo_id,
            "draft": {
                "name": self.draft.name,
                "category": self.draft.category,
                "shape": self.draft.physics.shape,
                "dimensions": self.draft.dimensions,
                "physics": self.draft.physics,
            },
            "pending_proposals": self.proposals,
        })
    }

    fn state_rev(&self) -> u64 {
        self.state_rev
    }

    fn tool_specs(&self) -> Vec<ToolSpec> {
        vec![
            spec_ro("survey.get_state", "survey", "List imported room photos, active photo, current AssetEditor draft, and pending proposals.", json!({"type":"object","properties":{}})),
            spec_mut("survey.propose_asset_from_photos", "survey", "Propose a structured metric asset draft from one or more room photos and ruler scale.", json!({"type":"object","properties":{"photo_ids":{"type":"array","items":{"type":"string"}},"instruction":{"type":"string"},"ruler_m":{"type":"number"},"expected_state_rev":{"type":"integer"}},"required":["instruction","expected_state_rev"]})),
            spec_mut("survey.update_asset_draft", "survey", "Update fields on the active AssetEditor draft (name, shape, dimensions_m, physics).", json!({"type":"object","properties":{"fields":{"type":"object"},"expected_state_rev":{"type":"integer"}},"required":["fields","expected_state_rev"]})),
            spec_mut("survey.commit_asset_revision", "survey", "Commit the current AssetEditor draft as an immutable asset revision in the catalog.", json!({"type":"object","properties":{"expected_state_rev":{"type":"integer"}},"required":["expected_state_rev"]})),
        ]
    }

    fn execute_command(&mut self, cmd: &AgentCommand) -> Result<CommandResult, AgentError> {
        let mut inv = UiInvalidation {
            pages: vec!["aisle_scene".into()],
            refresh_pipeline_badges: false,
            refresh_viewport: false,
        };
        let payload = match cmd.op.as_str() {
            "survey.get_state" => self.snapshot(),
            "survey.propose_asset_from_photos" => {
                let instruction = cmd
                    .args
                    .get("instruction")
                    .and_then(Value::as_str)
                    .unwrap_or("Surveyed object");
                let ruler_m = cmd.args.get("ruler_m").and_then(Value::as_f64).unwrap_or(0.8);
                let is_table = instruction.to_ascii_lowercase().contains("table");
                let proposal = json!({
                    "name": if is_table { "Surveyed table" } else { instruction.trim() },
                    "shape": if is_table { "four_leg_table" } else { "box" },
                    "dimensions_m": if is_table { [ruler_m.max(0.6), (ruler_m * 0.65).max(0.4), 0.45] } else { [ruler_m.clamp(0.05, 1.5), ruler_m.clamp(0.05, 1.5), 0.4] },
                    "photo_ids": cmd.args.get("photo_ids").cloned().unwrap_or_else(|| json!([])),
                });
                self.proposals.push(proposal.clone());
                self.state_rev += 1;
                json!({ "proposal": proposal, "state_rev": self.state_rev })
            }
            "survey.update_asset_draft" => {
                let fields = cmd
                    .args
                    .get("fields")
                    .and_then(Value::as_object)
                    .ok_or_else(|| AgentError::InvalidArgs("missing `fields` object".into()))?;
                if let Some(name) = fields.get("name").and_then(Value::as_str) {
                    self.draft.name = name.trim().to_owned();
                }
                if let Some(cat) = fields.get("category").and_then(Value::as_str) {
                    self.draft.category = cat.trim().to_owned();
                }
                if let Some(shape) = fields.get("shape").and_then(Value::as_str) {
                    self.draft.physics.shape = match shape {
                        "four_leg_table" | "table" => Shape::FourLegTable,
                        _ => Shape::Box,
                    };
                }
                if let Some(dims) = fields.get("dimensions_m") {
                    let v = parse_vec3(Some(dims), [0.5, 0.5, 0.5])?;
                    self.draft.dimensions = v.map(|value| {
                        Some(Dimension {
                            value,
                            unit: Unit::M,
                            provenance: Origin::Operator,
                        })
                    });
                }
                if let Some(app) = fields.get("appearance").and_then(Value::as_str) {
                    self.draft.physics.appearance.edit(app.to_owned());
                }
                if let Some(g) = fields.get("graspable").and_then(Value::as_bool) {
                    self.draft.physics.graspable.edit(g);
                }
                if let Some(m) = fields.get("movable").and_then(Value::as_bool) {
                    self.draft.physics.movable.edit(m);
                }
                self.state_rev += 1;
                json!({ "draft_name": self.draft.name, "state_rev": self.state_rev })
            }
            "survey.commit_asset_revision" => {
                if self.draft.name.trim().is_empty() {
                    return Err(AgentError::InvalidArgs(
                        "set asset draft `name` before committing".into(),
                    ));
                }
                let saved = self
                    .survey
                    .save_asset(&self.draft)
                    .map_err(|e| AgentError::InvalidArgs(e.to_string()))?;
                self.draft = saved.clone();
                self.state_rev += 1;
                inv.refresh_viewport = true;
                json!({
                    "asset_id": saved.id,
                    "revision": saved.revision,
                    "name": saved.name,
                    "state_rev": self.state_rev,
                })
            }
            other => return Err(AgentError::UnknownTool(other.to_owned())),
        };
        Ok(CommandResult {
            payload,
            state_rev: self.state_rev,
            invalidation: inv,
        })
    }

    fn resolve_tx(
        &mut self,
        _tx_id: &str,
        expected_state_rev: u64,
        _commit: bool,
    ) -> Result<CommandResult, AgentError> {
        if expected_state_rev != self.state_rev {
            return Err(AgentError::ConflictStaleRevision {
                expected: Some(expected_state_rev),
                current: self.state_rev,
            });
        }
        Ok(CommandResult {
            payload: json!({ "state_rev": self.state_rev }),
            state_rev: self.state_rev,
            invalidation: UiInvalidation::default(),
        })
    }
}

pub(super) fn parse_vec3(value: Option<&Value>, default: [f64; 3]) -> Result<[f64; 3], AgentError> {
    let Some(v) = value else {
        return Ok(default);
    };
    let arr = v
        .as_array()
        .filter(|a| a.len() == 3)
        .ok_or_else(|| AgentError::InvalidArgs("expected 3-element numeric array".into()))?;
    let mut out = [0.0; 3];
    for (i, item) in arr.iter().enumerate() {
        let n = item
            .as_f64()
            .filter(|n| n.is_finite())
            .ok_or_else(|| AgentError::InvalidArgs("expected finite numeric coordinate".into()))?;
        out[i] = n;
    }
    Ok(out)
}

pub(super) fn spec_ro(name: &str, page: &str, desc: &str, schema: Value) -> ToolSpec {
    ToolSpec {
        name: name.into(),
        target_page: page.into(),
        description: desc.into(),
        input_schema: schema,
        safety_tier: SafetyTier::ReadOnly,
        impact_summary: None,
    }
}

pub(super) fn spec_mut(name: &str, page: &str, desc: &str, schema: Value) -> ToolSpec {
    ToolSpec {
        name: name.into(),
        target_page: page.into(),
        description: desc.into(),
        input_schema: schema,
        safety_tier: SafetyTier::DraftMutation,
        impact_summary: None,
    }
}

pub(super) fn spec_compute(
    name: &str,
    page: &str,
    desc: &str,
    schema: Value,
    impact: &str,
) -> ToolSpec {
    ToolSpec {
        name: name.into(),
        target_page: page.into(),
        description: desc.into(),
        input_schema: schema,
        safety_tier: SafetyTier::ComputeJob,
        impact_summary: Some(impact.into()),
    }
}

pub(super) fn spec_approval(
    name: &str,
    page: &str,
    desc: &str,
    schema: Value,
    impact: &str,
) -> ToolSpec {
    ToolSpec {
        name: name.into(),
        target_page: page.into(),
        description: desc.into(),
        input_schema: schema,
        safety_tier: SafetyTier::RequiresHumanApproval,
        impact_summary: Some(impact.into()),
    }
}
