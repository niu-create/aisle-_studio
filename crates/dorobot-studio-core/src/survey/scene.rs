//! Editable metric scenes. Instances pin the asset revision used for geometry and physics.
use super::{Survey, asset::Asset};
use anyhow::{Context, Result, bail, ensure};
use serde::{Deserialize, Serialize};
use std::{
    collections::{BTreeMap, HashSet},
    fs,
    io::Write,
    path::Path,
};

#[derive(Clone, Debug, Eq, PartialEq, Hash, Serialize, Deserialize)]
pub struct Revision {
    pub id: String,
    pub revision: u64,
}

impl Revision {
    fn check(&self) -> Result<()> {
        ensure!(
            self.revision > 0
                && !self.id.is_empty()
                && self.id.len() <= 80
                && self
                    .id
                    .bytes()
                    .all(|c| c.is_ascii_alphanumeric() || c == b'-'),
            "Invalid library reference"
        );
        Ok(())
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Instance {
    pub id: String,
    pub name: String,
    pub asset: Revision,
    /// World floor coordinates and the height of the bottom of the object.
    pub position_m: [f64; 3],
    pub yaw_deg: f64,
    #[serde(default)]
    pub support: Option<validation::Support>,
    /// Named parts of one imported fixed environment may share joints and floor slabs.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub assembly: Option<String>,
    /// Operator-defined Outliner grouping. Assembly continues to describe the physical import.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub collection: Option<String>,
    /// The Outliner can select this instance while viewport pointer hits pass through it.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub viewport_click_through: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub start_area: Option<StartArea>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct StartArea {
    /// None selects the room floor. Coordinates are relative to the support centre and yaw.
    pub support: Option<validation::Support>,
    /// Local XY minimum and maximum in metres. None selects the complete surface.
    pub bounds_m: Option<[[f64; 2]; 2]>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RuleProperty {
    X,
    Y,
    Z,
    Yaw,
    Friction,
    Ambient,
}

impl RuleProperty {
    pub const ALL: [Self; 6] = [
        Self::X,
        Self::Y,
        Self::Z,
        Self::Yaw,
        Self::Friction,
        Self::Ambient,
    ];
    pub fn label(self) -> &'static str {
        match self {
            Self::X => "World X (m)",
            Self::Y => "World Y (m)",
            Self::Z => "World Z (m)",
            Self::Yaw => "Yaw (°)",
            Self::Friction => "Surface friction",
            Self::Ambient => "Room ambient light",
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SceneRule {
    pub name: String,
    pub property: RuleProperty,
    pub instance: Option<String>,
    pub range: [f64; 2],
}
impl SceneRule {
    pub fn check(&self, scene: &Scene) -> Result<()> {
        ensure!(
            !self.name.trim().is_empty() && self.name == self.name.trim(),
            "Enter a rule name"
        );
        let [lo, hi] = self.range;
        ensure!(
            lo.is_finite() && hi.is_finite() && lo <= hi,
            "Minimum must be at or below maximum"
        );
        if self.property == RuleProperty::Ambient {
            ensure!(
                self.instance.is_none() && lo >= 0. && hi <= 1.,
                "Ambient light needs a room range from 0 to 1"
            );
        } else {
            ensure!(
                scene
                    .instances
                    .iter()
                    .any(|i| self.instance.as_ref() == Some(&i.id)),
                "Choose an existing object for the rule"
            );
            ensure!(
                self.property != RuleProperty::Friction || lo >= 0.,
                "Friction must be nonnegative"
            );
        }
        Ok(())
    }
}

/// Poses are expressed in the room frame, with translations in metres and angles in degrees.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Registration {
    /// X, Y and counterclockwise heading of the robot on the floor.
    pub robot_xy_yaw: [f64; 3],
    /// Room-from-camera X, Y, Z, roll, pitch and yaw (extrinsic XYZ).
    pub fixed_cameras: BTreeMap<String, [f64; 6]>,
}

impl Registration {
    fn is_default(&self) -> bool {
        self == &Self::default()
    }

    pub fn check(&self, room: [f64; 2]) -> Result<()> {
        let [x, y, yaw] = self.robot_xy_yaw;
        ensure!(x.is_finite() && y.is_finite() && yaw.is_finite()
            && x.abs() < room[0] / 2. && y.abs() < room[1] / 2., "Set the robot start inside the room");
        for (name, pose) in &self.fixed_cameras {
            ensure!(!name.trim().is_empty() && !name.chars().any(char::is_whitespace)
                && pose.iter().all(|v| v.is_finite()) && pose[2] >= 0.,
                "Each fixed camera needs a name, finite coordinates and a height above the floor");
        }
        Ok(())
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Scene {
    pub id: String,
    pub revision: u64,
    pub parent: Option<Revision>,
    pub name: String,
    pub room_m: [f64; 2],
    #[serde(default, skip_serializing_if = "Registration::is_default")]
    pub registration: Registration,
    pub instances: Vec<Instance>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub rules: Vec<SceneRule>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub edit_history: Vec<agent_edit::EditSource>,
}

impl Default for Scene {
    fn default() -> Self {
        Self {
            id: String::new(),
            revision: 0,
            parent: None,
            name: "Untitled room".into(),
            room_m: [6., 4.],
            registration: Registration::default(),
            instances: vec![],
            rules: vec![],
            edit_history: vec![],
        }
    }
}

impl Scene {
    pub fn reference(&self) -> Option<Revision> {
        (self.revision > 0).then(|| Revision {
            id: self.id.clone(),
            revision: self.revision,
        })
    }

    pub fn place(&mut self, asset: &Asset, position_m: [f64; 3]) -> Result<String> {
        self.place_on(asset, position_m, None)
    }

    pub fn place_on(&mut self, asset: &Asset, position_m: [f64; 3], support: Option<validation::Support>) -> Result<String> {
        let pin = Revision {
            id: asset.id.clone(),
            revision: asset.revision,
        };
        pin.check()?;
        ensure!(position_m.iter().all(|v| v.is_finite()), "Invalid position");
        let id = format!("object-{:032x}", fastrand::u128(..));
        let mut name = asset.name.clone();
        let mut n = 2;
        while self.instances.iter().any(|item| item.name == name) {
            name = format!("{} {n}", asset.name);
            n += 1;
        }
        self.instances.push(Instance {
            id: id.clone(),
            name,
            asset: pin,
            position_m,
            yaw_deg: 0.,
            support,
            assembly: None,
            collection: None,
            viewport_click_through: false,
            start_area: None,
        });
        Ok(id)
    }

    pub fn move_to_collection(&mut self, instance: &str, name: Option<&str>) -> Result<()> {
        let name = name.map(str::trim);
        if let Some(value) = name {
            Self::check_collection_name(value)?;
        }
        let object = self
            .instances
            .iter_mut()
            .find(|o| o.id == instance)
            .ok_or_else(|| anyhow::anyhow!("Select an object in this scene"))?;
        object.collection = name.map(str::to_owned);
        Ok(())
    }

    fn check_collection_name(value: &str) -> Result<()> {
        ensure!(
            !value.is_empty()
                && value == value.trim()
                && value.chars().count() <= 80
                && !value.chars().any(char::is_control),
            "Use a collection name of 1 to 80 printable characters"
        );
        Ok(())
    }

    fn check(&self) -> Result<()> {
        ensure!(!self.name.trim().is_empty(), "Name the scene");
        ensure!(
            self.room_m.iter().all(|n| n.is_finite() && *n > 0.),
            "Room dimensions must be positive and finite"
        );
        self.registration.check(self.room_m)?;
        let mut ids = HashSet::new();
        for item in &self.instances {
            ensure!(
                !item.id.is_empty() && ids.insert(&item.id),
                "Scene instance IDs must be unique"
            );
            ensure!(!item.name.trim().is_empty(), "Name each scene object");
            ensure!(
                item.position_m.iter().all(|n| n.is_finite()) && item.yaw_deg.is_finite(),
                "Invalid object pose"
            );
            if let Some(name) = &item.collection {
                Self::check_collection_name(name)?;
            }
            item.asset.check()?;
        }
        let mut names = HashSet::new();
        for rule in &self.rules {
            rule.check(self)?;
            ensure!(names.insert(&rule.name), "Scene rule names must be unique");
        }
        Ok(())
    }
}

#[derive(Default)]
pub struct SceneEditor {
    pub scene: Scene,
    back: Vec<Scene>,
    forward: Vec<Scene>,
}

impl SceneEditor {
    pub fn open(&mut self, scene: Scene) {
        self.scene = scene;
        self.back.clear();
        self.forward.clear();
    }

    pub fn change(&mut self, next: Scene) {
        if next != self.scene {
            self.back.push(std::mem::replace(&mut self.scene, next));
            self.forward.clear();
        }
    }

    fn restore(&mut self, mut layout: Scene) -> Scene {
        // History edits the content of the current document, including after Save As.
        layout.id.clone_from(&self.scene.id);
        layout.revision = self.scene.revision;
        layout.parent.clone_from(&self.scene.parent);
        std::mem::replace(&mut self.scene, layout)
    }

    pub fn undo(&mut self) {
        if let Some(previous) = self.back.pop() {
            let current = self.restore(previous);
            self.forward.push(current);
        }
    }
    pub fn redo(&mut self) {
        if let Some(next) = self.forward.pop() {
            let current = self.restore(next);
            self.back.push(current);
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SceneFileBundle {
    pub schema: String,
    pub scene: Scene,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub assets: Vec<Asset>,
}

pub fn scene_name_from_path(path: &Path) -> String {
    let raw = path
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("")
        .trim();
    let without_json = raw
        .strip_suffix(".json")
        .or_else(|| raw.strip_suffix(".JSON"))
        .unwrap_or(raw);
    let without_scene = without_json
        .strip_suffix(".scene")
        .or_else(|| without_json.strip_suffix(".SCENE"))
        .unwrap_or(without_json)
        .trim();
    if without_scene.is_empty() {
        "Imported scene".into()
    } else {
        without_scene.to_owned()
    }
}

impl Survey {
    pub fn asset_revision(&self, pin: &Revision) -> Result<Asset> {
        pin.check()?;
        let path = self
            .root
            .join("assets")
            .join(&pin.id)
            .join(format!("{}.json", pin.revision));
        let asset: Asset =
            serde_json::from_slice(&fs::read(path).context("Pinned asset revision is missing")?)?;
        ensure!(
            asset.id == pin.id && asset.revision == pin.revision,
            "Pinned asset identity changed"
        );
        Ok(asset)
    }

    pub fn scene_revision(&self, pin: &Revision) -> Result<Scene> {
        pin.check()?;
        let path = self
            .root
            .join("scenes")
            .join(&pin.id)
            .join(format!("{}.json", pin.revision));
        let scene: Scene =
            serde_json::from_slice(&fs::read(path).context("Scene revision is missing")?)?;
        ensure!(
            scene.reference().as_ref() == Some(pin),
            "Scene revision identity changed"
        );
        scene.check()?;
        Ok(scene)
    }

    pub fn scenes(&self) -> Result<Vec<Scene>> {
        let root = self.root.join("scenes");
        if !root.exists() {
            return Ok(vec![]);
        }
        let mut scenes = vec![];
        for entry in fs::read_dir(root)? {
            let entry = entry?;
            if !entry.file_type()?.is_dir() {
                continue;
            }
            let mut latest = 0;
            for file in fs::read_dir(entry.path())? {
                let path = file?.path();
                if path.extension().and_then(|s| s.to_str()) == Some("json") {
                    if let Some(n) = path
                        .file_stem()
                        .and_then(|s| s.to_str())
                        .and_then(|s| s.parse::<u64>().ok())
                    {
                        latest = latest.max(n);
                    }
                }
            }
            if latest > 0 {
                scenes.push(self.scene_revision(&Revision {
                    id: entry.file_name().to_string_lossy().into_owned(),
                    revision: latest,
                })?);
            }
        }
        scenes.sort_by(|a, b| (&a.name, &a.id).cmp(&(&b.name, &b.id)));
        Ok(scenes)
    }

    pub fn save_scene(&self, draft: &Scene, save_as: bool) -> Result<Scene> {
        draft.check()?;
        for pin in draft
            .instances
            .iter()
            .map(|i| &i.asset)
            .collect::<HashSet<_>>()
        {
            self.asset_revision(pin)?;
        }
        let root = self.root.join("scenes");
        fs::create_dir_all(&root)?;
        let mut saved = draft.clone();
        saved.name = saved.name.trim().to_string();
        ensure!(!saved.name.is_empty(), "Name the scene before saving");
        let existing_id = if save_as { "" } else { draft.id.as_str() };
        if let Ok(existing) = self.scenes() {
            if super::has_duplicate_name(
                &saved.name,
                existing_id,
                existing.iter().map(|s| (s.id.as_str(), s.name.as_str())),
            ) {
                bail!(
                    "A scene named '{}' already exists. Choose a unique name or reopen it to save a new revision.",
                    saved.name
                );
            }
        }
        let dir = if let Some(pin) = draft.reference() {
            self.scene_revision(&pin)?;
            if save_as {
                saved.parent = Some(pin);
                saved.revision = 0;
                saved.id.clear();
            }
            root.join(&saved.id)
        } else {
            ensure!(draft.id.is_empty(), "New scenes receive a new identity");
            root.clone()
        };
        let dir = if saved.revision == 0 {
            let dir = tempfile::Builder::new()
                .prefix("scene-")
                .tempdir_in(&root)?
                .keep();
            saved.id = dir.file_name().unwrap().to_string_lossy().into_owned();
            dir
        } else {
            dir
        };
        saved.revision = saved
            .revision
            .checked_add(1)
            .context("Invalid scene revision")?;
        let mut file = tempfile::NamedTempFile::new_in(&dir)?;
        file.write_all(&serde_json::to_vec_pretty(&saved)?)?;
        file.as_file().sync_all()?;
        match file.persist_noclobber(dir.join(format!("{}.json", saved.revision))) {
            Ok(_) => Ok(saved),
            Err(e) if e.error.kind() == std::io::ErrorKind::AlreadyExists => {
                bail!("Another session saved a new revision. Reopen the scene before saving")
            }
            Err(e) => Err(e.error.into()),
        }
    }

    pub fn unique_scene_name(&self, desired: &str) -> String {
        let scenes = self.scenes().unwrap_or_default();
        super::disambiguate_unique_name(
            desired,
            "Workspace room",
            scenes.iter().map(|s| s.name.as_str()),
        )
    }

    pub fn delete_scene(&self, scene_id: &str) -> Result<()> {
        let id = scene_id.trim();
        ensure!(
            !id.is_empty() && !id.contains('/') && !id.contains('\\') && !id.contains(".."),
            "Invalid scene ID"
        );
        let dir = self.root.join("scenes").join(id);
        ensure!(dir.is_dir(), "Scene not found");
        fs::remove_dir_all(&dir)?;
        // Clear any active bound task markers that referenced the deleted scene so no stale binding remains.
        if let Ok(entries) = fs::read_dir(&self.root) {
            for entry in entries.flatten() {
                let name = entry.file_name().to_string_lossy().into_owned();
                if name == "active-task" || name.starts_with("active-task-") {
                    if let Ok(sha) = fs::read_to_string(entry.path()) {
                        let task_path = self.root.join("tasks").join(format!("{}.json", sha.trim()));
                        if let Ok(raw) = fs::read(&task_path) {
                            if let Ok(v) = serde_json::from_slice::<serde_json::Value>(&raw) {
                                if v["scene"]["id"].as_str() == Some(id) {
                                    let _ = fs::remove_file(entry.path());
                                }
                            }
                        }
                    }
                }
            }
        }
        Ok(())
    }

    /// Seeds editable, inspectable default scenes into the normal Scene Library when empty
    /// so every workflow uses real scenes instead of a separate "built-in room" bypass.
    pub fn ensure_default_scenes(&self) -> Result<Vec<Scene>> {
        let existing = self.scenes()?;
        if !existing.is_empty() {
            return Ok(existing);
        }
        use super::asset::{Dimension, Origin, PhysicalAsset, Shape, Unit};
        let make_dim = |v: f64| {
            Some(Dimension {
                value: v,
                unit: Unit::M,
                provenance: Origin::Operator,
            })
        };

        // 1. Open Calibration Lab (clean open workspace floor)
        let mut open_lab = Scene::default();
        open_lab.name = "Open Calibration Lab".into();
        open_lab.room_m = [4.0, 4.0];
        let open_lab = self.seed_scene(&open_lab, "Workspace reach check")?;

        // 2. Tabletop Workspace (workbench table + 3 graspable cubes)
        let mut table_phys = PhysicalAsset::default();
        table_phys.shape = Shape::FourLegTable;
        table_phys.movable.edit(false);
        table_phys.graspable.edit(false);
        table_phys.appearance.edit("wood".into());
        table_phys.friction.edit(0.7);
        table_phys.surface_name.edit("tabletop".into());
        let table_asset = self.seed_asset(Asset {
            name: "Workbench table".into(),
            category: "Furniture".into(),
            dimensions: [make_dim(1.0), make_dim(0.6), make_dim(0.45)],
            physics: table_phys,
            ..Default::default()
        })?;

        let make_cube = |label: &str, color: &str| -> Result<Asset> {
            let mut phys = PhysicalAsset::default();
            phys.shape = Shape::Box;
            phys.movable.edit(true);
            phys.graspable.edit(true);
            phys.mass_kg.edit(Some(0.18));
            phys.friction.edit(0.75);
            phys.appearance.edit(color.into());
            self.seed_asset(Asset {
                name: label.into(),
                category: "Manipulable".into(),
                dimensions: [make_dim(0.06), make_dim(0.06), make_dim(0.06)],
                physics: phys,
                ..Default::default()
            })
        };
        let red_cube = make_cube("Red cube", "red")?;
        let green_cube = make_cube("Green cube", "green")?;
        let blue_cube = make_cube("Blue cube", "blue")?;

        let mut tabletop = Scene::default();
        tabletop.name = "Tabletop Workspace".into();
        tabletop.room_m = [4.0, 4.0];
        let _ = tabletop.place(&table_asset, [0.85, 0.0, 0.0])?;
        let _ = tabletop.place(&red_cube, [0.42, 0.22, 0.0])?;
        let _ = tabletop.place(&green_cube, [0.46, 0.0, 0.0])?;
        let _ = tabletop.place(&blue_cube, [0.42, -0.22, 0.0])?;
        let tabletop = self.seed_scene(&tabletop, "Tabletop object transfer")?;

        Ok(vec![open_lab, tabletop])
    }

    /// A built-in asset that is still in the library is pinned again at its first revision, which
    /// never changes; only a missing one is added (numbered when its name is taken meanwhile).
    fn seed_asset(&self, draft: Asset) -> Result<Asset> {
        for latest in self.assets().unwrap_or_default() {
            let first = self.asset_revision(&Revision {
                id: latest.id,
                revision: 1,
            });
            if let Ok(first) = first {
                if first.mesh.is_none()
                    && first.name == draft.name
                    && first.category == draft.category
                    && first.dimensions == draft.dimensions
                    && first.physics == draft.physics
                {
                    return Ok(first);
                }
            }
        }
        self.save_asset(&Asset {
            name: self.unique_asset_name(&draft.name),
            ..draft
        })
    }

    /// A built-in scene of a refilled library comes back under the identity that the first
    /// revision of its starter task pins, so that task finds its scene revision again.
    fn seed_scene(&self, draft: &Scene, starter_task: &str) -> Result<Scene> {
        let pin = self
            .saved_tasks()
            .unwrap_or_default()
            .into_iter()
            .filter_map(|task| {
                self.saved_task_revision(&Revision {
                    id: task.id,
                    revision: 1,
                })
                .ok()
            })
            .find(|first| first.name == starter_task)
            .and_then(|first| first.scene)
            .filter(|pin| pin.revision == 1 && pin.check().is_ok());
        let Some(pin) = pin else {
            return self.save_scene(draft, false);
        };
        let dir = self.root.join("scenes").join(&pin.id);
        if dir.exists() {
            return self.save_scene(draft, false);
        }
        draft.check()?;
        let mut saved = draft.clone();
        saved.id = pin.id;
        saved.revision = 1;
        fs::create_dir_all(&dir)?;
        let mut file = tempfile::NamedTempFile::new_in(&dir)?;
        file.write_all(&serde_json::to_vec_pretty(&saved)?)?;
        file.as_file().sync_all()?;
        file.persist_noclobber(dir.join("1.json"))
            .map_err(|e| e.error)?;
        Ok(saved)
    }

    /// Exports a self-contained `.scene.json` bundle (scene + pinned assets) to any user-chosen path.
    pub fn export_scene_file(&self, scene: &Scene, dest: &Path) -> Result<()> {
        scene.check()?;
        let mut pinned = Vec::new();
        let mut seen = HashSet::new();
        for inst in &scene.instances {
            if seen.insert(inst.asset.clone()) {
                pinned.push(self.asset_revision(&inst.asset)?);
            }
        }
        pinned.sort_by(|a, b| (&a.id, a.revision).cmp(&(&b.id, b.revision)));
        let bundle = SceneFileBundle {
            schema: "aisle-studio-scene-file-v1".into(),
            scene: scene.clone(),
            assets: pinned,
        };
        if let Some(parent) = dest.parent() {
            if !parent.as_os_str().is_empty() {
                fs::create_dir_all(parent)?;
            }
        }
        let body = serde_json::to_vec_pretty(&bundle)?;
        if let Some(parent) = dest.parent().filter(|p| !p.as_os_str().is_empty()) {
            let mut tmp = tempfile::NamedTempFile::new_in(parent)?;
            tmp.write_all(&body)?;
            tmp.as_file().sync_all()?;
            tmp.persist(dest).map_err(|e| e.error)?;
        } else {
            fs::write(dest, &body)?;
        }
        Ok(())
    }

    /// Imports a `.scene.json` file (bundle or raw `Scene`) into the local Scene Library,
    /// installing any missing pinned asset revisions from the bundle.
    pub fn import_scene_file(&self, path: &Path) -> Result<Scene> {
        let bytes = fs::read(path)
            .with_context(|| format!("Unable to read scene file {}", path.display()))?;
        let (mut scene, embedded_assets) =
            if let Ok(bundle) = serde_json::from_slice::<SceneFileBundle>(&bytes) {
                (bundle.scene, bundle.assets)
            } else {
                let raw_scene: Scene = serde_json::from_slice(&bytes)
                    .with_context(|| format!("Invalid scene file {}", path.display()))?;
                (raw_scene, Vec::new())
            };

        for asset in embedded_assets {
            let pin = Revision {
                id: asset.id.clone(),
                revision: asset.revision,
            };
            pin.check()?;
            if self.asset_revision(&pin).is_err() {
                let dir = self.root.join("assets").join(&pin.id);
                fs::create_dir_all(&dir)?;
                let mut tmp = tempfile::NamedTempFile::new_in(&dir)?;
                tmp.write_all(&serde_json::to_vec_pretty(&asset)?)?;
                tmp.as_file().sync_all()?;
                let dst = dir.join(format!("{}.json", pin.revision));
                if let Err(e) = tmp.persist_noclobber(&dst) {
                    if e.error.kind() != std::io::ErrorKind::AlreadyExists {
                        return Err(e.error.into());
                    }
                }
            }
        }

        if scene.name.trim().is_empty() || scene.name.trim().eq_ignore_ascii_case("Untitled room") {
            scene.name = scene_name_from_path(path);
        } else {
            scene.name = scene.name.trim().to_owned();
        }
        scene.check()?;

        let existing = self.scenes()?;
        if !scene.id.is_empty() {
            if let Some(current) = existing.iter().find(|s| s.id == scene.id) {
                // If identical to latest library revision, return it without bumping revision.
                let mut normalized = scene.clone();
                normalized.revision = current.revision;
                normalized.parent = current.parent.clone();
                if &normalized == current {
                    return Ok(current.clone());
                }
                if super::has_duplicate_name(
                    &normalized.name,
                    &current.id,
                    existing.iter().map(|s| (s.id.as_str(), s.name.as_str())),
                ) {
                    normalized.name = self.unique_scene_name(&normalized.name);
                }
                return self.save_scene(&normalized, false);
            }
        }

        scene.id.clear();
        scene.revision = 0;
        scene.parent = None;
        if super::has_duplicate_name(
            &scene.name,
            "",
            existing.iter().map(|s| (s.id.as_str(), s.name.as_str())),
        ) {
            scene.name = self.unique_scene_name(&scene.name);
        }
        self.save_scene(&scene, false)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn empty_ranges_preserve_legacy_scene_bytes_and_invalid_ranges_cannot_be_saved() -> Result<()> {
        let mut scene = Scene::default();
        let original = serde_json::to_string(&scene)?;
        assert!(!original.contains("\"rules\""));
        assert_eq!(
            serde_json::to_string(&serde_json::from_str::<Scene>(&original)?)?,
            original
        );
        let rule = SceneRule {
            name: "Daylight".into(),
            property: RuleProperty::Ambient,
            instance: None,
            range: [0.2, 0.8],
        };
        scene.rules.push(rule.clone());
        scene.check()?;
        scene.rules.push(rule);
        assert!(scene.check().is_err());
        scene.rules.pop();
        scene.rules[0].range = [0.2, 1.2];
        assert!(scene.check().is_err());
        scene.rules[0].property = RuleProperty::Friction;
        scene.rules[0].instance = Some("missing-table".into());
        assert!(scene.check().is_err());
        Ok(())
    }

    #[test]
    fn two_chairs_keep_independent_poses_and_revision_pins_across_undo_and_save_as() -> Result<()> {
        let tmp = tempfile::tempdir()?;
        let lib = Survey::new(tmp.path().into());
        let chair = lib.save_asset(&Asset {
            name: "Chair".into(),
            ..Default::default()
        })?;
        let mut editor = SceneEditor::default();
        let mut layout = editor.scene.clone();
        let left = layout.place(&chair, [-1., 0., 0.])?;
        let right = layout.place(&chair, [1., 0., 0.])?;
        assert_ne!(left, right);
        editor.change(layout);
        let base = lib.save_scene(&editor.scene, false)?;
        editor.scene = base.clone();
        let mut layout = editor.scene.clone();
        layout.instances.remove(0);
        editor.change(layout);
        editor.undo();
        assert_eq!(editor.scene, base);
        editor.redo();
        let mut layout = editor.scene.clone();
        layout.name = "One chair".into();
        editor.change(layout);
        let variant = lib.save_scene(&editor.scene, true)?;
        assert_ne!(variant.id, base.id);
        assert_eq!(variant.parent, base.reference());
        assert_eq!(variant.instances[0].id, right);
        assert_eq!(lib.scene_revision(&base.reference().unwrap())?, base);
        let later = lib.save_scene(&base, false)?;
        assert_eq!(later.revision, 2);
        assert!(lib.save_scene(&base, false).is_err());
        assert_eq!(lib.scenes()?.len(), 2);
        lib.save_asset(&Asset {
            name: "Renamed chair".into(),
            ..chair.clone()
        })?;
        assert_eq!(lib.asset_revision(&variant.instances[0].asset)?, chair);
        // Duplicate scene names across distinct IDs are rejected on BOTH Save and Save As.
        let dup_save_as = lib.save_scene(&editor.scene, true);
        assert!(dup_save_as.is_err(), "duplicate scene name on save_as must be rejected");
        let mut rename_conflict = later.clone();
        rename_conflict.name = "One chair".into();
        assert!(
            lib.save_scene(&rename_conflict, false).is_err(),
            "renaming an existing scene to another scene's name must be rejected on save"
        );
        assert_eq!(lib.unique_scene_name("One chair"), "One chair (2)");
        let mut numbered = variant.clone();
        numbered.name = lib.unique_scene_name(&variant.name);
        let variant2 = lib.save_scene(&numbered, true)?;
        assert_eq!(variant2.name, "One chair (2)");
        assert_eq!(lib.unique_scene_name(&variant2.name), "One chair (3)");
        lib.delete_scene(&variant2.id)?;
        lib.delete_scene(&variant.id)?;
        assert_eq!(lib.scenes()?.len(), 1);
        Ok(())
    }

    #[test]
    fn scene_file_bundle_export_and_import_round_trip() -> Result<()> {
        let src_dir = tempfile::tempdir()?;
        let dst_dir = tempfile::tempdir()?;
        let export_dir = tempfile::tempdir()?;
        let src = Survey::new(src_dir.path().into());
        let dst = Survey::new(dst_dir.path().into());

        let chair = src.save_asset(&Asset {
            name: "Studio Chair".into(),
            ..Default::default()
        })?;
        let mut draft = Scene::default();
        draft.name = "Kitchen Bench".into();
        draft.room_m = [5.0, 4.0];
        draft.place(&chair, [0.5, -0.3, 0.0])?;
        let saved = src.save_scene(&draft, false)?;

        let file_path = export_dir.path().join("Kitchen Bench.scene.json");
        src.export_scene_file(&saved, &file_path)?;
        assert!(file_path.is_file());
        assert_eq!(scene_name_from_path(&file_path), "Kitchen Bench");

        // Import into a brand-new survey with no pre-existing assets.
        let imported = dst.import_scene_file(&file_path)?;
        assert_eq!(imported.name, "Kitchen Bench");
        assert_eq!(imported.instances.len(), 1);
        assert_eq!(dst.asset_revision(&imported.instances[0].asset)?.name, "Studio Chair");

        // Re-importing the same file into the source survey is idempotent (no revision bump).
        let reopened = src.import_scene_file(&file_path)?;
        assert_eq!(reopened.id, saved.id);
        assert_eq!(reopened.revision, saved.revision);
        Ok(())
    }

    #[test]
    fn refilled_default_scenes_reuse_built_in_assets_and_keep_starter_tasks_bound() -> Result<()> {
        let tmp = tempfile::tempdir()?;
        let lib = Survey::new(tmp.path().into());
        let tasks = lib.ensure_default_tasks()?;
        let first = lib.scenes()?;
        let assets = lib.assets()?;
        assert_eq!((first.len(), assets.len()), (2, 4));
        // An edited built-in asset is still the built-in one: its first revision is pinned again.
        let cube = assets.iter().find(|a| a.name == "Red cube").unwrap();
        lib.save_asset(&Asset {
            name: "Crimson cube".into(),
            ..cube.clone()
        })?;
        for scene in &first {
            lib.delete_scene(&scene.id)?;
        }
        for task in &tasks {
            assert!(lib.scene_revision(task.scene.as_ref().unwrap()).is_err());
        }
        let again = lib.ensure_default_scenes()?;
        assert_eq!(lib.assets()?.len(), 4);
        for task in &tasks {
            lib.scene_revision(task.scene.as_ref().unwrap())?;
        }
        let ids = |scenes: &[Scene]| scenes.iter().map(|s| s.id.clone()).collect::<Vec<_>>();
        assert_eq!(ids(&again), ids(&first));
        let tabletop = again.iter().find(|s| s.name == "Tabletop Workspace").unwrap();
        let names: Vec<_> = tabletop.instances.iter().map(|i| i.name.as_str()).collect();
        assert_eq!(names, ["Workbench table", "Red cube", "Green cube", "Blue cube"]);
        assert!(tabletop.instances.iter().all(|i| i.asset.revision == 1));
        // The refilled scene is an ordinary scene: it saves its next revision.
        assert_eq!(lib.save_scene(tabletop, false)?.revision, 2);
        // Without the starter tasks and assets a refill adds fresh scenes and assets as before.
        let bare = Survey::new(tmp.path().join("bare"));
        let seeded = bare.ensure_default_scenes()?;
        bare.delete_scene(&seeded[0].id)?;
        bare.delete_scene(&seeded[1].id)?;
        let reseeded = bare.ensure_default_scenes()?;
        assert!(reseeded.iter().all(|s| !ids(&seeded).contains(&s.id)));
        assert_eq!(bare.assets()?.len(), 4);
        Ok(())
    }
}

pub mod agent_edit;
mod training_room;
pub mod composition;
pub mod viewport;

pub mod validation;
