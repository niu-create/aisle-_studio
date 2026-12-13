use super::templates::{AssetTemplate, RoomTemplate};
use super::{
    scene::{validation::Support, Scene},
    Survey,
};

#[test]
fn a_small_cap_and_its_tabletop_support_survive_a_scene_save() -> anyhow::Result<()> {
    let dir = tempfile::tempdir()?;
    let survey = Survey::new(dir.path().to_owned());
    let cap = AssetTemplate::Cap {
        diameter_mm: 12.,
        height_mm: 5.,
        mass_g: 1.5,
    }
    .build("Cap")?;
    assert!(cap.physics.movable.value && cap.physics.graspable.value);
    assert_eq!(cap.physics.mass_kg.value, Some(0.0015));
    assert!(cap.geometry.tessellation.is_some());
    let cap = survey.save_asset(&cap)?;
    let table = AssetTemplate::Table {
        size_mm: [1200., 600., 750.],
        thickness_mm: Some(40.),
        leg_mm: Some(50.),
    }
    .build("Table")?;
    assert_eq!(table.geometry.colliders.len(), 5);
    assert_eq!(table.geometry.colliders[0].size_m[2], 0.04);
    assert_eq!(table.geometry.colliders[1].size_m[1], 0.05);
    let table = survey.save_asset(&table)?;
    let mut scene = Scene::default();
    let table_id = scene.place(&table, [0.; 3])?;
    let support = Support {
        instance: table_id,
        surface: "tabletop".into(),
    };
    scene.place_on(&cap, [0., 0., 0.75], Some(support.clone()))?;
    let saved = survey.save_scene(&scene, false)?;
    let reopened = survey.scenes()?.remove(0);
    assert_eq!(saved, reopened);
    let cap = survey.asset_revision(&reopened.instances[1].asset)?;
    assert_eq!(reopened.instances[1].support, Some(support));
    assert_eq!(cap.geometry.colliders[0].size_m, [0.012, 0.012, 0.005]);
    assert_eq!(cap.physics.mass_kg.value, Some(0.0015));
    Ok(())
}

#[test]
fn a_three_wall_room_keeps_the_requested_clear_dimensions() -> anyhow::Result<()> {
    let room = RoomTemplate::build([6000., 4000., 2600.])?;
    assert_eq!(room.inner_m, [6., 4.]);
    assert_eq!(room.floor_m, [6.1, 4.1]);
    let [left, right, back] = &room.walls;
    let t = left.asset.geometry.colliders[0].size_m[0];
    assert!((right.position_m[0] - left.position_m[0] - t - 6.).abs() < 1e-12);
    assert!((back.position_m[1] - t / 2. - 2.).abs() < 1e-12);
    for wall in &room.walls {
        assert!(!wall.asset.physics.movable.value);
        assert_eq!(wall.asset.geometry.colliders[0].size_m[2], 2.6);
        assert_eq!(wall.position_m[2], 0.);
    }
    Ok(())
}

#[test]
fn rejects_invalid_dimensions_and_only_moves_boxes_with_a_mass() -> anyhow::Result<()> {
    let fixed = AssetTemplate::Box {
        size_mm: [50., 30., 15.],
        mass_g: None,
    }
    .build("Box")?;
    assert!(!fixed.physics.movable.value);
    assert_eq!(fixed.geometry.colliders[0].size_m, [0.05, 0.03, 0.015]);
    let movable = AssetTemplate::Box {
        size_mm: [50., 30., 15.],
        mass_g: Some(20.),
    }
    .build("Box")?;
    assert!(movable.physics.movable.value);
    assert_eq!(movable.physics.mass_kg.value, Some(0.02));
    assert!(AssetTemplate::Cap {
        diameter_mm: 5.,
        height_mm: 0.,
        mass_g: 1.
    }
    .build("Cap")
    .is_err());
    assert!(AssetTemplate::Box {
        size_mm: [50., 30., 15.],
        mass_g: Some(f64::NAN)
    }
    .build("Box")
    .is_err());
    assert!(AssetTemplate::Table {
        size_mm: [140., 70., 50.],
        thickness_mm: Some(50.),
        leg_mm: Some(15.)
    }
    .build("Table")
    .is_err());
    Ok(())
}
