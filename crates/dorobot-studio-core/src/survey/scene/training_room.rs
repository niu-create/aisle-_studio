use super::{Scene, Survey};
use crate::survey::{
    task::SavedTask,
    templates::{AssetTemplate, RoomTemplate},
};
use anyhow::{ensure, Result};

const NAME: &str = "Nano · 红方块搬运训练";

impl Survey {
    /// Editable floor-pick scene for the Nano RGB transfer controller.
    pub fn training_room(&self) -> Result<Scene> {
        let room = RoomTemplate::build([6000., 4000., 2600.])?;
        let mut scene = Scene {
            name: NAME.into(),
            room_m: room.floor_m,
            ..Scene::default()
        };
        for wall in room.walls {
            let asset = self.seed_asset(wall.asset)?;
            let id = scene.place(&asset, wall.position_m)?;
            scene.move_to_collection(&id, Some("Template room walls"))?;
        }
        // The transfer policy recognizes oak as its placement cue. Keep its top at
        // the reference coffee table height (0.54 m above the URDF origin).
        let table = AssetTemplate::Table {
            size_mm: [1400., 800., 574.3],
            thickness_mm: Some(80.),
            leg_mm: Some(80.),
        }.build("训练工作台")?;
        let table = self.seed_asset(table)?;
        scene.place(&table, [0., 1., 0.])?;

        let mut cube = AssetTemplate::Box { size_mm: [40.; 3], mass_g: Some(32.) }.build("训练红方块")?;
        cube.physics.appearance.edit("red".into());
        let cube = self.seed_asset(cube)?;
        // Start in the reference floor-search region, clear of both the robot
        // start box and the tabletop footprint. The mobile base approaches it.
        scene.place(&cube, [0.76, 0.16, 0.])?;
        let assets = self.pinned_assets(&scene)?;
        let issues = scene.issues(&assets);
        ensure!(issues.is_empty(), "训练场景预检失败：{issues:?}");
        // Reuse an unchanged preset. An edited copy keeps its own identity and history.
        let existing = self.scenes()?.into_iter().find(|s| {
            s.name.starts_with(NAME) && s.room_m == scene.room_m
                && s.registration == scene.registration && s.rules.is_empty()
                && s.instances.len() == scene.instances.len()
                && s.instances.iter().zip(&scene.instances).all(|(a,b)| {
                    let mut expected = b.clone();
                    expected.id.clone_from(&a.id);
                    *a == expected
                })
        });
        let saved = match existing {
            Some(s) => s,
            None => {
                scene.name = self.unique_scene_name(NAME);
                self.save_scene(&scene, false)?
            }
        };
        let pin = saved.reference();
        let targets = vec![cube.name];
        let surfaces = vec![format!("{} / tabletop", table.name)];
        if !self.saved_tasks()?.iter().any(|t| t.scene == pin && t.nano_floor_transfer
            && t.target_objects == targets && t.target_surfaces == surfaces) {
            self.save_task_doc(&SavedTask {
                nano_floor_transfer: true,
                name: self.unique_task_name(&saved.name),
                scene: pin,
                instruction: "Pick up the red cube from the floor and place it on the workbench tabletop.".into(),
                target_objects: targets,
                target_surfaces: surfaces,
                success_criteria: vec!["Lift the red cube, release it on the tabletop and leave it stable.".into()],
                ..Default::default()
            }, false)?;
        }
        Ok(saved)
    }
}
