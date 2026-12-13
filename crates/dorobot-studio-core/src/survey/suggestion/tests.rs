use super::*;
use crate::survey::{
    mesh::{Element, Mode, Selection},
    Survey,
};
use serde_json::json;

fn proposal(photo: &Photo) -> serde_json::Value {
    json!({
    "photo":photo.id,"photo_sha256":photo.sha256,"provider":"codex","model":"fixture",
    "input_mode":"image","request_sha256":"c".repeat(64),"outline":[[0,0],[9,0],[0,9]],
    "reason":"estimate","fields":[{"field":"shape","value":"compound"}],
    "parts":[
        {"kind":"ring","center_mm":[0,0,4],"size_mm":[40,40,8],"rotation_deg":[0,0,0],"srgb":[150,20,170],"hole_ratio":0.6},
        {"kind":"box","center_mm":[40,0,5],"size_mm":[10,20,10],"rotation_deg":[0,0,90],"srgb":[2,3,4],"hole_ratio":0},
        {"kind":"cylinder","center_mm":[60,0,5],"size_mm":[10,10,10],"rotation_deg":[0,0,0],"srgb":[8,9,10],"hole_ratio":0}
    ]})
}

#[test]
fn compound_review_save_and_reopen() -> Result<()> {
    let tmp = tempfile::tempdir()?;
    let survey = Survey::new(tmp.path().join("project"));
    let path = tmp.path().join("part.png");
    image::RgbImage::new(12, 12).save(&path)?;
    let photo = survey.import(&path)?;
    let suggestion: Suggestion = serde_json::from_value(proposal(&photo))?;
    suggestion.validate(&photo)?;
    let mut asset = Asset {
        name: "Compound".into(),
        ..Default::default()
    };
    asset.photos.entry(photo.id.clone()).or_default().rulers[2] = vec![[0., 0.], [0., 9.]];
    asset.set_dimension(2, 20., Unit::Mm, &photo)?;
    asset.suggestions.push(suggestion);
    let baseline = survey.save_asset(&asset)?;
    let mut discarded = baseline.clone();
    assert_eq!(discarded.review_field(0, 0, None)?, Decision::Discarded);
    assert!(discarded.mesh.is_none());
    let mut accepted = baseline.clone();
    assert_eq!(
        accepted.review_field(0, 0, Some("compound"))?,
        Decision::Accepted
    );
    let saved = survey.save_asset(&accepted)?;
    assert_eq!(survey.assets()?, vec![saved.clone()]);
    assert_eq!(saved.dimensions[2], baseline.dimensions[2]);
    assert!(matches!(
        saved.dimensions[0].as_ref().unwrap().provenance,
        Origin::Suggested { .. }
    ));
    assert_eq!(
        saved.geometry.tessellation,
        Some(saved.mesh.as_ref().unwrap().tessellate()?)
    );
    use crate::survey::scene::{Revision, Scene};
    assert_eq!(
        survey.asset_revision(&Revision {
            id: baseline.id.clone(),
            revision: baseline.revision
        })?,
        baseline
    );
    // Locate a 2 mm probe in the ring opening, then in the ring wall.
    let mut probe = Asset {
        name: "Probe".into(),
        ..Default::default()
    };
    for axis in 0..3 {
        probe.set_dimension(axis, 2., Unit::Mm, &photo)?;
    }
    let probe = survey.save_asset(&probe)?;
    let mut scene = Scene::default();
    scene.place(&saved, [0.; 3])?;
    scene.place(&probe, [-0.0225, 0., 0.])?;
    let pinned = std::collections::HashMap::from([
        (scene.instances[0].asset.clone(), saved.clone()),
        (scene.instances[1].asset.clone(), probe),
    ]);
    assert!(scene.issues(&pinned).is_empty());
    scene.instances[1].position_m[0] += 0.019;
    assert!(scene
        .issues(&pinned)
        .iter()
        .any(|issue| issue.message.contains("intersects")));
    let mesh = saved.mesh.unwrap();
    let (lo, hi) = mesh.bounds();
    for (k, expected) in [0.085, 0.040, 0.020].iter().enumerate() {
        assert!((hi[k] - lo[k] - expected).abs() < 1e-8);
    }
    assert!(lo[2].abs() < 1e-8);
    for color in [[150, 20, 170], [2, 3, 4], [8, 9, 10]] {
        assert!(mesh.faces.iter().any(|f| f.color == color));
    }
    let ring = mesh.select_linked(Mode::Face, &Selection::from([Element::Face(0)]));
    assert!(ring.len() < mesh.faces.len());
    let cap_area: f64 = ring
        .iter()
        .filter_map(|e| match e {
            Element::Face(i) if mesh.normal(&mesh.faces[*i]).z > 0.99 => {
                Some(mesh.selected_area_m2(
                    saved.geometry.tessellation.as_ref().unwrap(),
                    &Selection::from([e.clone()]),
                ))
            }
            _ => None,
        })
        .sum();
    assert!(
        (cap_area - std::f64::consts::PI * 0.02_f64.powi(2) * (1. - 0.6_f64.powi(2))).abs()
            < 0.00002
    );
    Ok(())
}

#[test]
fn compound_validation_requires_bounded_parts_only_for_compound_shape() {
    let photo = Photo {
        id: "a".into(),
        filename: "a.png".into(),
        format: "png".into(),
        width: 10,
        height: 10,
        sha256: "b".repeat(64),
    };
    let valid =
        |v| serde_json::from_value::<Suggestion>(v).is_ok_and(|s| s.validate(&photo).is_ok());
    let base = proposal(&photo);
    assert!(valid(base.clone()));
    for (key, value) in [
        ("kind", json!("unknown")),
        ("size_mm", json!([0.5, 1, 1])),
        ("center_mm", json!([0, 0, 5001])),
        ("rotation_deg", json!([361, 0, 0])),
        ("hole_ratio", json!(0.99)),
        ("srgb", json!([256, 0, 0])),
    ] {
        let mut value_case = base.clone();
        value_case["parts"][0][key] = value;
        assert!(!valid(value_case), "{key}");
    }
    for parts in [json!([]), json!(vec![base["parts"][0].clone(); 17])] {
        let mut case = base.clone();
        case["parts"] = parts;
        assert!(!valid(case));
    }
    let mut case = base.clone();
    case["fields"][0]["value"] = json!("box");
    assert!(!valid(case.clone()));
    case.as_object_mut().unwrap().remove("parts");
    assert!(valid(case));
}

#[test]
fn compound_review_order_applies_calibrated_extent_to_geometry() -> Result<()> {
    let photo = Photo {
        id: "a".into(),
        filename: "a.png".into(),
        format: "png".into(),
        width: 12,
        height: 12,
        sha256: "b".repeat(64),
    };
    let mut value = proposal(&photo);
    value["flat_reference"] = json!({"axis":0,"length_m":0.2,"endpoints":[[0,0],[10,0]]});
    value["fields"]
        .as_array_mut()
        .unwrap()
        .push(json!({"field":"width","value":"0.170"}));
    for order in [[0, 1], [1, 0]] {
        let suggestion: Suggestion = serde_json::from_value(value.clone())?;
        suggestion.validate(&photo)?;
        let mut asset = Asset {
            suggestions: vec![suggestion],
            ..Default::default()
        };
        for index in order {
            asset.review_field(0, index, Some(["compound", "0.170"][index]))?;
        }
        let mesh = asset.mesh.as_ref().unwrap();
        let (lo, hi) = mesh.bounds();
        assert!((hi[0] - lo[0] - 0.170).abs() < 1e-9);
        assert!(asset.review_field(0, 0, Some("box")).is_err());
    }
    let mut bad = value;
    bad["parts"][1]["hole_ratio"] = json!(0.3);
    let mut asset = Asset {
        suggestions: vec![serde_json::from_value(bad)?],
        ..Default::default()
    };
    let before = asset.clone();
    assert!(asset.review_field(0, 0, Some("compound")).is_err());
    assert_eq!(asset, before);
    Ok(())
}
