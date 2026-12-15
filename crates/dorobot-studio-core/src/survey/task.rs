//! Content-addressed task versions carry the scene, its pinned assets and explicit instance bindings.
use super::{
    asset::Asset,
    scene::{validation::Support, Revision, Scene},
    Survey,
};
use anyhow::{ensure, Context, Result};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::{
    collections::HashMap,
    fs,
    io::{ErrorKind, Write},
    path::{Path, PathBuf},
};

fn default_record_video() -> bool {
    true
}

fn default_video_fps() -> u32 {
    20
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct BoundTask {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub placement_offset_m: Option<[f64; 2]>,
    pub schema: String,
    pub robot: String,
    pub instruction: String,
    pub scene: Scene,
    pub assets: Vec<Asset>,
    #[serde(flatten)]
    pub goal: SceneGoal,
    pub observations: Vec<String>,
    pub success_criteria: Vec<String>,
    #[serde(default = "default_record_video")]
    pub record_video: bool,
    #[serde(default = "default_video_fps")]
    pub video_fps: u32,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(untagged)]
pub enum SceneGoal {
    Pickup { pickup: String, placement: Support },
    Standing { standing: StandingReach },
    General {
        #[serde(default)]
        target_objects: Vec<String>,
        #[serde(default)]
        target_surfaces: Vec<String>,
        #[serde(default)]
        parameters: serde_json::Value,
    },
}

/// Editable, versioned Task document stored in `<survey>/saved_tasks/<id>/<rev>.json`
/// with full Create / Edit / Rename / Save / Save-As / Delete parity with `Scene`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SavedTask {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub placement_offset_m: Option<[f64; 2]>,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub nano_floor_transfer: bool,
    #[serde(default)]
    pub id: String,
    #[serde(default)]
    pub revision: u64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub parent: Option<Revision>,
    pub name: String,
    #[serde(default = "default_robot_name")]
    pub robot: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub scene: Option<Revision>,
    pub instruction: String,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub target_objects: Vec<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub target_surfaces: Vec<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub success_criteria: Vec<String>,
    #[serde(default = "default_record_video")]
    pub record_video: bool,
    #[serde(default = "default_video_fps")]
    pub video_fps: u32,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TaskFileBundle {
    pub schema: String,
    pub task: SavedTask,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub scene_name: Option<String>,
}

pub fn task_name_from_path(path: &Path) -> String {
    let raw = path
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("")
        .trim();
    let without_json = raw
        .strip_suffix(".json")
        .or_else(|| raw.strip_suffix(".JSON"))
        .unwrap_or(raw);
    let without_task = without_json
        .strip_suffix(".task")
        .or_else(|| without_json.strip_suffix(".TASK"))
        .unwrap_or(without_json)
        .trim();
    if without_task.is_empty() {
        "Imported task".into()
    } else {
        without_task.to_owned()
    }
}

fn default_robot_name() -> String {
    "Nano".into()
}

impl Default for SavedTask {
    fn default() -> Self {
        Self {
            placement_offset_m: None,
            nano_floor_transfer: false,
            id: String::new(),
            revision: 0,
            parent: None,
            name: "Untitled task".into(),
            robot: "Nano".into(),
            scene: None,
            instruction: "Move the left arm smoothly to the commanded target while avoiding obstacles.".into(),
            target_objects: Vec::new(),
            target_surfaces: Vec::new(),
            success_criteria: vec![
                "Track the target trajectory within tolerance with zero obstacle contacts.".into(),
            ],
            record_video: true,
            video_fps: 20,
        }
    }
}

impl SavedTask {
    pub fn reference(&self) -> Option<Revision> {
        (!self.id.is_empty() && self.revision > 0).then(|| Revision {
            id: self.id.clone(),
            revision: self.revision,
        })
    }
}
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct StandingReach {
    pub joint: String,
    pub delta_rad: f64,
    pub impact: Impact,
}
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Impact {
    pub mass_kg: f64,
    pub speed_m_s: f64,
    pub lateral_m: f64,
}
impl Default for StandingReach {
    fn default() -> Self {
        Self {
            joint: "left_shoulder_pitch_joint".into(),
            delta_rad: 0.10,
            impact: Impact {
                mass_kg: 0.25,
                speed_m_s: 1.20,
                lateral_m: 0.0,
            },
        }
    }
}
fn active_marker(robot: &str) -> Result<String> {
    let trimmed = robot.trim();
    ensure!(!trimmed.is_empty(), "Choose a robot");
    match trimmed {
        "Nano" => Ok("active-task".into()),
        "G1" => Ok("active-task-g1".into()),
        other => {
            let slug: String = other
                .chars()
                .map(|c| {
                    if c.is_ascii_alphanumeric() {
                        c.to_ascii_lowercase()
                    } else {
                        '-'
                    }
                })
                .collect();
            Ok(format!("active-task-{slug}"))
        }
    }
}

/// Beside the active-task marker: the binding's hash and the id of the library task it was made
/// from. The bound task itself is content-addressed and read by the simulation workers, so the
/// library identity is kept out of it.
fn active_source_marker(robot: &str) -> Result<String> {
    Ok(format!("{}.source", active_marker(robot)?))
}

impl Survey {
    pub fn bind_saved_task(&self, pin: &Revision, robot: &str, task: &SavedTask) -> Result<BoundTask> {
        let mut bound = if task.nano_floor_transfer {
            ensure!(robot == "Nano", "Select Nano for the floor transfer task");
            let ([pickup], [surface]) = (&task.target_objects[..], &task.target_surfaces[..]) else {
                anyhow::bail!("Select one pickup object and one placement surface")
            };
            let scene = self.scene_revision(pin)?;
            let (parent, surface) = surface.rsplit_once(" / ").context("Select a placement surface")?;
            let id = |name: &str| scene.instances.iter().find(|i| i.name == name)
                .map(|i| i.id.clone()).context("Selected object is missing from the scene");
            let target = Support { instance: id(parent)?, surface: surface.to_owned() };
            self.bind_pickup(pin, &task.instruction, &id(pickup)?, &target)?
        } else {
            self.bind_general_task(pin, robot, &task.instruction, task.target_objects.clone(),
                task.target_surfaces.clone(), task.success_criteria.clone())?
        };
        bound.placement_offset_m = task.placement_offset_m;
        bound.record_video = task.record_video;
        bound.video_fps = task.video_fps;
        Ok(bound)
    }
    /// Freeze the most recent saved revision of the bound room. Keep object identity
    /// across renames, and reject removal instead of picking a namesake.
    pub fn right_grasp_snapshot(&self) -> Result<Vec<u8>> {
        self.grasp_snapshot(false)
    }

    pub fn grasp_snapshot(&self, pair: bool) -> Result<Vec<u8>> {
        let (_, path) = self.active_task_for("Nano")?
            .context("请先在任务页选择方块和桌面，点击「使用此任务」 / Bind a scene task first")?;
        let bytes = fs::read(path)?;
        let mut task: BoundTask = serde_json::from_slice(&bytes)?;
        let latest = self.scenes()?.into_iter().find(|s| s.id == task.scene.id)
            .context("任务关联的场景已删除，请重新选择场景")?;
        if latest.revision == task.scene.revision { return Ok(bytes); }
        // Pair recipes bind both targets by name after refreshing the entire room.
        if let (false, SceneGoal::General { target_objects, target_surfaces, parameters }) = (pair, &mut task.goal) {
            let [pick] = &mut target_objects[..] else {
                anyhow::bail!("请选择一个抓取物体")
            };
            ensure!(target_surfaces.len() <= 1, "最多选择一个放置面");
            let update = |old: &str, pinned: Option<&str>| -> Result<(String,String)> {
                let mut matches = task.scene.instances.iter().filter(|i| i.name==old && pinned.is_none_or(|id| id==i.id));
                let item = matches.next().context("绑定的物体缺失，请重新选择")?;
                ensure!(matches.next().is_none(), "物体重名，请重新选择并绑定");
                let current = latest.instances.iter().find(|i| i.id==item.id)
                    .context("绑定物体已被移除，请重新选择")?;
                Ok((current.id.clone(),current.name.clone()))
            };
            let (id,name) = update(pick,parameters["pickup_instance"].as_str())?;
            *pick=name;
            parameters["pickup_instance"]=id.into();
            if let Some(surface) = target_surfaces.first_mut() {
                let (table,part)=surface.rsplit_once(" / ").context("请选择桌面")?;
                let (id,name)=update(table,parameters["placement_instance"].as_str())?;
                *surface=format!("{name} / {part}");
                parameters["placement_instance"]=id.into();
            }
        }
        task.assets=self.pinned_assets(&latest)?.into_values().collect();
        task.assets.sort_by(|a,b| (&a.id,a.revision).cmp(&(&b.id,b.revision)));
        task.scene=latest;
        Ok(serde_json::to_vec_pretty(&task)?)
    }

    pub fn pinned_assets(&self, scene: &Scene) -> Result<HashMap<Revision, Asset>> {
        let mut assets = HashMap::new();
        for obj in &scene.instances {
            if !assets.contains_key(&obj.asset) {
                assets.insert(obj.asset.clone(), self.asset_revision(&obj.asset)?);
            }
        }
        Ok(assets)
    }

    pub fn bind_pickup(
        &self,
        scene: &Revision,
        instruction: &str,
        pickup: &str,
        placement: &Support,
    ) -> Result<BoundTask> {
        ensure!(!instruction.trim().is_empty(), "Enter a task instruction");
        let scene = self.scene_revision(scene)?;
        let assets = self.pinned_assets(&scene)?;
        let source = scene
            .instances
            .iter()
            .find(|i| i.id == pickup)
            .context("Bound pickup object is missing from this scene revision")?;
        let dest = scene
            .instances
            .iter()
            .find(|i| i.id == placement.instance)
            .context("Bound placement object is missing from this scene revision")?;
        ensure!(
            source.id != dest.id,
            "Select separate pickup and support objects"
        );
        let object = &assets[&source.asset].physics;
        ensure!(
            object.graspable.value && object.movable.value,
            "Select a movable, graspable object"
        );
        let support = &assets[&dest.asset];
        ensure!(
            !support.physics.movable.value
                && support
                    .geometry
                    .surfaces
                    .iter()
                    .any(|s| s.name == placement.surface),
            "Bound placement surface is missing from this scene revision"
        );
        if let Some(issue) = scene.issues(&assets).first() {
            let who = scene
                .instances
                .iter()
                .find(|i| i.id == issue.instance)
                .map(|i| i.name.as_str())
                .unwrap_or("Scene object");
            anyhow::bail!("{who}: {}", issue.message);
        }
        let mut assets = assets.into_values().collect::<Vec<_>>();
        assets.sort_by(|a, b| (&a.id, a.revision).cmp(&(&b.id, b.revision)));
        Ok(BoundTask{placement_offset_m: None,
            schema:"aisle-studio-nano-pickup-v1".into(),robot:"Nano".into(),instruction:instruction.trim().into(),scene,assets,
            goal:SceneGoal::Pickup{pickup:pickup.into(),placement:placement.clone()},
            observations:["head RGB","left wrist RGB","right wrist RGB","joint and wheel encoders"].map(String::from).to_vec(),
            success_criteria:["Opposing fingers carry the selected object clear of support for at least 20 physics steps",
                "Release on the selected surface with 100 consecutive loaded contact steps and less than 3 mm settling motion",
                "Wheel support throughout with no prohibited collisions, joint excursions over 0.005 radians or rejected motor writes"].map(String::from).to_vec(),
            record_video: true,
            video_fps: 20,
        })
    }

    pub fn bind_standing(
        &self,
        pin: &Revision,
        instruction: &str,
        reach: StandingReach,
    ) -> Result<BoundTask> {
        ensure!(
            !instruction.trim().is_empty(),
            "Enter the standing task instruction"
        );
        ensure!(
            matches!(
                reach.joint.as_str(),
                "left_shoulder_pitch_joint" | "right_shoulder_pitch_joint"
            ) && (0.03..=0.15).contains(&reach.delta_rad.abs()),
            "Choose a shoulder displacement from 0.03 to 0.15 rad in either direction"
        );
        ensure!(
            (0.20..=0.30).contains(&reach.impact.mass_kg)
                && (1.10..=1.30).contains(&reach.impact.speed_m_s)
                && (-0.015..=0.015).contains(&reach.impact.lateral_m),
            "Impact must be 0.20–0.30 kg, 1.10–1.30 m/s and within ±0.015 m lateral"
        );
        let scene = self.scene_revision(pin)?;
        let assets = self.pinned_assets(&scene)?;
        if let Some(issue) = scene.issues(&assets).first() {
            anyhow::bail!("{}: {}", issue.instance, issue.message);
        }
        let mut assets: Vec<_> = assets.into_values().collect();
        assets.sort_by(|a, b| (&a.id, a.revision).cmp(&(&b.id, b.revision)));
        Ok(BoundTask{placement_offset_m: None,schema:"aisle-studio-g1-standing-v1".into(),robot:"G1".into(),instruction:instruction.trim().into(),scene,assets,goal:SceneGoal::Standing{standing:reach},
            observations:vec!["joint encoders".into(),"IMU orientation".into()],
            success_criteria:vec!["Both feet loaded throughout the scored reach and no contact with furniture".into(),"Wrist within 10 mm during the final 100 steps, impact on torso and stable recovery within two seconds".into(),"Pelvis drift below 0.10 m, peak tilt below 12 degrees and joint excursion at most 0.005 rad".into()],
            record_video: true,
            video_fps: 20})
    }

    /// General-purpose scene task binding that works for ANY robot and ANY saved scene
    /// without forcing hardcoded single-demo object/surface or impact fields.
    pub fn bind_general_task(
        &self,
        scene_pin: &Revision,
        robot: &str,
        instruction: &str,
        target_objects: Vec<String>,
        target_surfaces: Vec<String>,
        success_criteria: Vec<String>,
    ) -> Result<BoundTask> {
        ensure!(!instruction.trim().is_empty(), "Enter a task instruction");
        let scene = self.scene_revision(scene_pin)?;
        let assets_map = self.pinned_assets(&scene)?;
        let mut assets: Vec<_> = assets_map.into_values().collect();
        assets.sort_by(|a, b| (&a.id, a.revision).cmp(&(&b.id, b.revision)));
        let criteria = if success_criteria.is_empty() {
            vec![
                "Respect joint position and velocity limits throughout the trial".into(),
                "Complete the commanded goal with zero unintended obstacle collisions".into(),
            ]
        } else {
            success_criteria
        };
        Ok(BoundTask {
            placement_offset_m: None,
            schema: "aisle-studio-task-v2".into(),
            robot: robot.trim().to_owned(),
            instruction: instruction.trim().to_owned(),
            scene,
            assets,
            goal: SceneGoal::General {
                target_objects,
                target_surfaces,
                parameters: serde_json::json!({}),
            },
            observations: vec!["joint encoders".into(), "scene rigid bodies".into()],
            success_criteria: criteria,
            record_video: true,
            video_fps: 20,
        })
    }

    pub fn saved_task_revision(&self, pin: &Revision) -> Result<SavedTask> {
        ensure!(
            !pin.id.is_empty()
                && !pin.id.contains('/')
                && !pin.id.contains('\\')
                && !pin.id.contains("..")
                && pin.revision > 0,
            "Invalid task reference"
        );
        let path = self
            .root
            .join("saved_tasks")
            .join(&pin.id)
            .join(format!("{}.json", pin.revision));
        Ok(serde_json::from_slice(&fs::read(path)?)?)
    }

    pub fn saved_tasks(&self) -> Result<Vec<SavedTask>> {
        let root = self.root.join("saved_tasks");
        if !root.is_dir() {
            return Ok(Vec::new());
        }
        let mut out = Vec::new();
        for entry in fs::read_dir(&root)? {
            let path = entry?.path();
            if !path.is_dir() {
                continue;
            }
            let latest = fs::read_dir(&path)?
                .filter_map(|e| e.ok())
                .filter_map(|e| {
                    e.file_name()
                        .to_str()?
                        .strip_suffix(".json")?
                        .parse::<u64>()
                        .ok()
                })
                .max();
            if let Some(rev) = latest {
                let id = path.file_name().unwrap().to_string_lossy().into_owned();
                if let Ok(task) = self.saved_task_revision(&Revision { id, revision: rev }) {
                    out.push(task);
                }
            }
        }
        out.sort_by(|a, b| (&a.name, &a.id).cmp(&(&b.name, &b.id)));
        Ok(out)
    }

    pub fn unique_task_name(&self, desired: &str) -> String {
        let tasks = self.saved_tasks().unwrap_or_default();
        super::disambiguate_unique_name(
            desired,
            "Untitled task",
            tasks.iter().map(|t| t.name.as_str()),
        )
    }

    pub fn save_task_doc(&self, draft: &SavedTask, save_as: bool) -> Result<SavedTask> {
        let mut saved = draft.clone();
        saved.name = saved.name.trim().to_owned();
        saved.instruction = saved.instruction.trim().to_owned();
        ensure!(!saved.name.is_empty(), "Name the task before saving");
        ensure!(!saved.instruction.is_empty(), "Enter a task instruction before saving");
        let existing_id = if save_as { "" } else { draft.id.as_str() };
        if let Ok(existing) = self.saved_tasks() {
            if super::has_duplicate_name(
                &saved.name,
                existing_id,
                existing.iter().map(|t| (t.id.as_str(), t.name.as_str())),
            ) {
                anyhow::bail!(
                    "A task named '{}' already exists. Choose a unique name or reopen it to save a new revision.",
                    saved.name
                );
            }
        }
        let root = self.root.join("saved_tasks");
        fs::create_dir_all(&root)?;
        let dir = if let Some(pin) = draft.reference() {
            self.saved_task_revision(&pin)?;
            if save_as {
                saved.parent = Some(pin);
                saved.revision = 0;
                saved.id.clear();
            }
            root.join(&saved.id)
        } else {
            ensure!(draft.id.is_empty(), "New tasks receive a new identity");
            root.clone()
        };
        let dir = if saved.revision == 0 {
            let d = tempfile::Builder::new()
                .prefix("task-")
                .tempdir_in(&root)?
                .keep();
            saved.id = d.file_name().unwrap().to_string_lossy().into_owned();
            d
        } else {
            dir
        };
        saved.revision = saved
            .revision
            .checked_add(1)
            .context("Invalid task revision")?;
        let mut file = tempfile::NamedTempFile::new_in(&dir)?;
        file.write_all(&serde_json::to_vec_pretty(&saved)?)?;
        file.as_file().sync_all()?;
        match file.persist_noclobber(dir.join(format!("{}.json", saved.revision))) {
            Ok(_) => Ok(saved),
            Err(e) if e.error.kind() == ErrorKind::AlreadyExists => {
                anyhow::bail!("Another session saved a new task revision. Reopen the task before saving")
            }
            Err(e) => Err(e.error.into()),
        }
    }

    pub fn delete_task_doc(&self, task_id: &str) -> Result<()> {
        let id = task_id.trim();
        ensure!(
            !id.is_empty() && !id.contains('/') && !id.contains('\\') && !id.contains(".."),
            "Invalid task ID"
        );
        let dir = self.root.join("saved_tasks").join(id);
        ensure!(dir.is_dir(), "Task not found");
        fs::remove_dir_all(&dir)?;
        Ok(())
    }

    /// Exports a `.task.json` bundle to any user-chosen path on disk.
    pub fn export_task_file(&self, task: &SavedTask, dest: &Path) -> Result<()> {
        let mut normalized = task.clone();
        normalized.name = normalized.name.trim().to_owned();
        normalized.instruction = normalized.instruction.trim().to_owned();
        ensure!(!normalized.name.is_empty(), "Name the task before saving");
        ensure!(
            !normalized.instruction.is_empty(),
            "Enter a task instruction before saving"
        );
        normalized.video_fps = normalized.video_fps.clamp(1, 60);
        let scene_name = normalized
            .scene
            .as_ref()
            .and_then(|pin| self.scene_revision(pin).ok())
            .map(|s| s.name);
        let bundle = TaskFileBundle {
            schema: "aisle-studio-task-file-v1".into(),
            task: normalized,
            scene_name,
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

    /// Imports a `.task.json` file (bundle or raw `SavedTask`) into the local Task Library.
    pub fn import_task_file(&self, path: &Path) -> Result<SavedTask> {
        let bytes = fs::read(path)
            .with_context(|| format!("Unable to read task file {}", path.display()))?;
        let (mut task, scene_name) =
            if let Ok(bundle) = serde_json::from_slice::<TaskFileBundle>(&bytes) {
                (bundle.task, bundle.scene_name)
            } else {
                let raw_task: SavedTask = serde_json::from_slice(&bytes)
                    .with_context(|| format!("Invalid task file {}", path.display()))?;
                (raw_task, None)
            };

        if task.name.trim().is_empty() || task.name.trim().eq_ignore_ascii_case("Untitled task") {
            task.name = task_name_from_path(path);
        } else {
            task.name = task.name.trim().to_owned();
        }
        task.instruction = task.instruction.trim().to_owned();
        task.video_fps = task.video_fps.clamp(1, 60);
        ensure!(!task.instruction.is_empty(), "Task file has an empty instruction");

        // Resolve linked scene revision locally or fall back by scene name.
        if let Some(pin) = &task.scene {
            if self.scene_revision(pin).is_err() {
                task.scene = scene_name.as_deref().and_then(|wanted| {
                    self.scenes()
                        .ok()?
                        .into_iter()
                        .find(|s| s.name.eq_ignore_ascii_case(wanted))
                        .and_then(|s| s.reference())
                });
            }
        } else if let Some(wanted) = scene_name.as_deref() {
            task.scene = self
                .scenes()
                .ok()
                .and_then(|all| {
                    all.into_iter()
                        .find(|s| s.name.eq_ignore_ascii_case(wanted))
                        .and_then(|s| s.reference())
                });
        }

        let existing = self.saved_tasks()?;
        if !task.id.is_empty() {
            if let Some(current) = existing.iter().find(|t| t.id == task.id) {
                let mut normalized = task.clone();
                normalized.revision = current.revision;
                normalized.parent = current.parent.clone();
                if &normalized == current {
                    return Ok(current.clone());
                }
                if super::has_duplicate_name(
                    &normalized.name,
                    &current.id,
                    existing.iter().map(|t| (t.id.as_str(), t.name.as_str())),
                ) {
                    normalized.name = self.unique_task_name(&normalized.name);
                }
                return self.save_task_doc(&normalized, false);
            }
        }

        task.id.clear();
        task.revision = 0;
        task.parent = None;
        if super::has_duplicate_name(
            &task.name,
            "",
            existing.iter().map(|t| (t.id.as_str(), t.name.as_str())),
        ) {
            task.name = self.unique_task_name(&task.name);
        }
        self.save_task_doc(&task, false)
    }

    /// Seeds editable starter tasks linked to the default scenes when the Task Library is empty.
    pub fn ensure_default_tasks(&self) -> Result<Vec<SavedTask>> {
        let existing = self.saved_tasks()?;
        if !existing.is_empty() {
            return Ok(existing);
        }
        let scenes = self.ensure_default_scenes()?;
        let tabletop_ref = scenes
            .iter()
            .find(|s| s.name.contains("Tabletop"))
            .and_then(Scene::reference);
        let open_ref = scenes
            .iter()
            .find(|s| s.name.contains("Calibration"))
            .and_then(Scene::reference);

        let t1 = self.save_task_doc(
            &SavedTask {
                name: "Tabletop object transfer".into(),
                robot: "Any".into(),
                scene: tabletop_ref,
                instruction: "Pick up the red cube on the floor and place it on the workbench table.".into(),
                target_objects: vec!["Red cube".into()],
                target_surfaces: vec!["Workbench table / tabletop".into()],
                success_criteria: vec![
                    "Respect joint limits and avoid unintended collisions with the table.".into(),
                    "Reach and transfer the target object cleanly onto the tabletop.".into(),
                ],
                ..Default::default()
            },
            false,
        )?;
        let t2 = self.save_task_doc(
            &SavedTask {
                name: "Workspace reach check".into(),
                robot: "Any".into(),
                scene: open_ref,
                instruction: "Move the active arm smoothly to the target workspace pose while staying collision-free.".into(),
                target_objects: Vec::new(),
                target_surfaces: Vec::new(),
                success_criteria: vec![
                    "Settle accurately at the target pose within joint limits and zero contacts.".into(),
                ],
                ..Default::default()
            },
            false,
        )?;
        Ok(vec![t1, t2])
    }

    pub fn activate_task(&self, task: &BoundTask) -> Result<String> {
        let raw = serde_json::to_vec_pretty(task)?;
        let sha = format!("{:x}", Sha256::digest(&raw));
        let root = self.root.join("tasks");
        fs::create_dir_all(&root)?;
        let path = root.join(format!("{sha}.json"));
        let mut dst = tempfile::NamedTempFile::new_in(&root)?;
        dst.write_all(&raw)?;
        dst.as_file().sync_all()?;
        if let Err(e) = dst.persist_noclobber(&path) {
            if e.error.kind() != ErrorKind::AlreadyExists {
                return Err(e.error.into());
            }
            ensure!(fs::read(&path)? == raw, "Saved task contents changed");
        }
        let mut active = tempfile::NamedTempFile::new_in(&self.root)?;
        active.write_all(sha.as_bytes())?;
        active.as_file().sync_all()?;
        // A binding made here has no known library task behind it; `activate_task_from` records one.
        self.forget_active_task_source(&task.robot)?;
        active
            .persist(self.root.join(active_marker(&task.robot)?))
            .map_err(|e| e.error)?;
        Ok(sha)
    }

    /// Activates `task` and records that the binding was made from the library task `task_id`,
    /// so that deleting that task (and only that task) can take the binding with it.
    pub fn activate_task_from(&self, task: &BoundTask, task_id: &str) -> Result<String> {
        let sha = self.activate_task(task)?;
        let mut record = tempfile::NamedTempFile::new_in(&self.root)?;
        record.write_all(format!("{sha}\n{}", task_id.trim()).as_bytes())?;
        record.as_file().sync_all()?;
        record
            .persist(self.root.join(active_source_marker(&task.robot)?))
            .map_err(|e| e.error)?;
        Ok(sha)
    }

    /// The library task the active binding of `robot` was made from, when that is known. A record
    /// left behind by an earlier binding (another hash) does not count.
    pub fn active_task_source_for(&self, robot: &str) -> Result<Option<String>> {
        let record = match fs::read_to_string(self.root.join(active_source_marker(robot)?)) {
            Ok(v) => v,
            Err(e) if e.kind() == ErrorKind::NotFound => return Ok(None),
            Err(e) => return Err(e.into()),
        };
        let Some((sha, task_id)) = record.split_once('\n') else {
            return Ok(None);
        };
        let active = match fs::read_to_string(self.root.join(active_marker(robot)?)) {
            Ok(v) => v,
            Err(e) if e.kind() == ErrorKind::NotFound => return Ok(None),
            Err(e) => return Err(e.into()),
        };
        Ok((sha == active.trim() && !task_id.trim().is_empty()).then(|| task_id.trim().to_owned()))
    }

    fn forget_active_task_source(&self, robot: &str) -> Result<()> {
        match fs::remove_file(self.root.join(active_source_marker(robot)?)) {
            Ok(()) => Ok(()),
            Err(e) if e.kind() == ErrorKind::NotFound => Ok(()),
            Err(e) => Err(e.into()),
        }
    }

    pub fn active_task(&self) -> Result<Option<(String, PathBuf)>> {
        self.active_task_for("Nano")
    }
    pub fn active_task_for(&self, robot: &str) -> Result<Option<(String, PathBuf)>> {
        let sha = match fs::read_to_string(self.root.join(active_marker(robot)?)) {
            Ok(v) => v,
            Err(e) if e.kind() == ErrorKind::NotFound => return Ok(None),
            Err(e) => return Err(e.into()),
        };
        ensure!(
            sha.len() == 64 && sha.bytes().all(|b| b.is_ascii_hexdigit()),
            "Invalid active task identifier"
        );
        let path = self.root.join("tasks").join(format!("{sha}.json"));
        ensure!(
            format!("{:x}", Sha256::digest(fs::read(&path)?)) == sha,
            "Active task contents changed"
        );
        Ok(Some((sha, path)))
    }

    pub fn clear_active_task(&self) -> Result<()> {
        self.clear_active_task_for("Nano")
    }
    pub fn clear_active_task_for(&self, robot: &str) -> Result<()> {
        self.forget_active_task_source(robot)?;
        match fs::remove_file(self.root.join(active_marker(robot)?)) {
            Ok(()) => Ok(()),
            Err(e) if e.kind() == ErrorKind::NotFound => Ok(()),
            Err(e) => Err(e.into()),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn saved_task_full_crud_unique_names_and_general_binding() -> Result<()> {
        let tmp = tempfile::tempdir()?;
        let survey = Survey::new(tmp.path().into());
        let scenes = survey.ensure_default_scenes()?;
        assert_eq!(scenes.len(), 2);
        let open_pin = scenes[0].reference().unwrap();

        // Bind general task to an empty scene (0 graspable cubes!) — succeeds cleanly!
        let bound = survey.bind_general_task(
            &open_pin,
            "Nano",
            "Reach forward cleanly without contacting obstacles.",
            vec![],
            vec![],
            vec!["Zero obstacle contacts".into()],
        )?;
        let sha = survey.activate_task(&bound)?;
        assert_eq!(survey.active_task_for("Nano")?.unwrap().0, sha);

        // Full Task CRUD: create v1 -> edit v2 -> reject duplicate name -> save_as -> delete
        let mut draft = SavedTask {
            name: "Obstacle avoidance reach".into(),
            robot: "Nano".into(),
            scene: Some(open_pin.clone()),
            instruction: "Move left_j2_pitch by +0.12 rad.".into(),
            ..Default::default()
        };
        let v1 = survey.save_task_doc(&draft, false)?;
        assert_eq!(v1.revision, 1);
        draft = v1.clone();
        draft.instruction = "Move left_j2_pitch by +0.15 rad.".into();
        let v2 = survey.save_task_doc(&draft, false)?;
        assert_eq!(v2.revision, 2);
        assert_eq!(v2.id, v1.id);

        // Duplicate name across distinct IDs is rejected
        assert!(survey.save_task_doc(&v2, true).is_err());
        assert_eq!(
            survey.unique_task_name("Obstacle avoidance reach"),
            "Obstacle avoidance reach (2)"
        );

        let mut copy = v2.clone();
        copy.name = "Obstacle avoidance reach (2)".into();
        let v_copy = survey.save_task_doc(&copy, true)?;
        assert_ne!(v_copy.id, v2.id);
        assert_eq!(survey.saved_tasks()?.len(), 2);
        // Sequential auto-numbering does not nest suffixes, and save rename collisions are rejected.
        assert_eq!(
            survey.unique_task_name(&v_copy.name),
            "Obstacle avoidance reach (3)"
        );
        let mut rename_conflict = v_copy.clone();
        rename_conflict.name = v2.name.clone();
        assert!(survey.save_task_doc(&rename_conflict, false).is_err());

        survey.delete_task_doc(&v_copy.id)?;
        assert_eq!(survey.saved_tasks()?.len(), 1);
        Ok(())
    }

    #[test]
    fn a_binding_remembers_the_library_task_it_was_made_from() -> Result<()> {
        let tmp = tempfile::tempdir()?;
        let survey = Survey::new(tmp.path().into());
        let scenes = survey.ensure_default_scenes()?;
        let pin = scenes[0].reference().unwrap();
        let original = survey.save_task_doc(
            &SavedTask {
                name: "Green push".into(),
                scene: Some(pin.clone()),
                instruction: "Push the green cube to the wall".into(),
                ..Default::default()
            },
            false,
        )?;
        let mut copy = original.clone();
        copy.name = "Green push (2)".into();
        let copy = survey.save_task_doc(&copy, true)?;
        assert_ne!(copy.id, original.id);
        let bind = |robot: &str| {
            survey.bind_general_task(&pin, robot, &original.instruction, vec![], vec![], vec![])
        };

        // Same instruction in both tasks: only the task the binding was made from counts.
        let sha = survey.activate_task_from(&bind("Nano")?, &original.id)?;
        assert_eq!(survey.active_task_source_for("Nano")?.as_deref(), Some(original.id.as_str()));
        assert_ne!(survey.active_task_source_for("Nano")?.as_deref(), Some(copy.id.as_str()));
        assert_eq!(survey.active_task_source_for("G1")?, None);

        // A binding made without a library task (agent tool, Scene > Create task) has no source,
        // even when its contents and hash are the same as before.
        assert_eq!(survey.activate_task(&bind("Nano")?)?, sha);
        assert_eq!(survey.active_task_source_for("Nano")?, None);

        // A record that belongs to an earlier binding is ignored, and clearing removes it.
        survey.activate_task_from(&bind("Nano")?, &copy.id)?;
        fs::write(tmp.path().join("active-task"), "0".repeat(64))?;
        assert_eq!(survey.active_task_source_for("Nano")?, None);
        survey.activate_task_from(&bind("Nano")?, &copy.id)?;
        survey.clear_active_task_for("Nano")?;
        assert_eq!(survey.active_task_for("Nano")?, None);
        assert_eq!(survey.active_task_source_for("Nano")?, None);
        assert!(!tmp.path().join("active-task.source").exists());
        Ok(())
    }

    #[test]
    fn task_file_bundle_export_import_and_video_trace_settings() -> Result<()> {
        let tmp = tempfile::tempdir()?;
        let dst_tmp = tempfile::tempdir()?;
        let file_dir = tempfile::tempdir()?;
        let src = Survey::new(tmp.path().into());
        let dst = Survey::new(dst_tmp.path().into());
        let scenes = src.ensure_default_scenes()?;
        let _ = dst.ensure_default_scenes()?;

        let draft = SavedTask {
            name: "Fast headless reach".into(),
            robot: "Nano".into(),
            scene: scenes[0].reference(),
            instruction: "Move left_j2_pitch by +0.10 rad without recording video.".into(),
            record_video: false,
            video_fps: 10,
            ..Default::default()
        };
        let saved = src.save_task_doc(&draft, false)?;
        assert!(!saved.record_video);
        assert_eq!(saved.video_fps, 10);

        let task_path = file_dir.path().join("Fast headless reach.task.json");
        src.export_task_file(&saved, &task_path)?;
        assert_eq!(task_name_from_path(&task_path), "Fast headless reach");

        let imported = dst.import_task_file(&task_path)?;
        assert_eq!(imported.name, "Fast headless reach");
        assert!(!imported.record_video);
        assert_eq!(imported.video_fps, 10);
        assert!(imported.scene.is_some(), "should match scene by name in destination survey");

        // Idempotent re-import into source survey
        let reopened = src.import_task_file(&task_path)?;
        assert_eq!(reopened.id, saved.id);
        assert_eq!(reopened.revision, saved.revision);
        Ok(())
    }
}
