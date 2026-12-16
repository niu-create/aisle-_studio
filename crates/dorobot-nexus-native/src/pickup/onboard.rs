//! Perception and docking in the robot's odometry frame, using calibrated onboard exposures.
use super::{
    fs, io, json, renderer, vision, NativeController, OnboardCameraId, Path, TargetColor,
    Transform3, Value, H, W,
};

pub(super) fn targets(
    config: &Value,
    ctrl: &NativeController,
    cube_width: f64,
) -> io::Result<Vec<TargetColor>> {
    if !(0.0..=0.1).contains(&cube_width) || cube_width == 0.0 {
        return Err(io::Error::other("Invalid nominal cube width"));
    }
    let colors = if let Some(order) = config.get("color_order") {
        let order = order
            .as_str()
            .ok_or_else(|| io::Error::other("Expected comma-separated color_order"))?;
        order
            .split(',')
            .map(|name| match name.trim() {
                "red" => Ok(TargetColor::Red),
                "green" => Ok(TargetColor::Green),
                "blue" => Ok(TargetColor::Blue),
                other => Err(io::Error::other(format!("Unknown target color {other}"))),
            })
            .collect::<io::Result<Vec<_>>>()?
    } else if ctrl.target_objects.is_empty() {
        let task = ctrl.task.to_lowercase();
        let mut mentioned = [
            ("red", "红", TargetColor::Red),
            ("green", "绿", TargetColor::Green),
            ("blue", "蓝", TargetColor::Blue),
        ]
        .into_iter()
        .filter_map(|(name, local, color)| {
            task.find(name)
                .or_else(|| task.find(local))
                .map(|i| (i, color))
        })
        .collect::<Vec<_>>();
        mentioned.sort_by_key(|(i, _)| *i);
        if mentioned.is_empty() {
            vec![TargetColor::Red]
        } else {
            mentioned.into_iter().map(|(_, color)| color).collect()
        }
    } else {
        ctrl.target_objects
            .iter()
            .map(|name| {
                TargetColor::parse(name)
                    .ok_or_else(|| io::Error::other(format!("No RGB target color in {name}")))
            })
            .collect::<io::Result<Vec<_>>>()?
    };
    if colors
        .iter()
        .enumerate()
        .any(|(i, c)| colors[..i].contains(c))
    {
        return Err(io::Error::other(
            "Expected a distinct color for each floor cube",
        ));
    }
    Ok(colors)
}

pub(super) fn checkpoint(
    config: &Value,
    ctrl: &NativeController,
    controller_path: &Path,
) -> io::Result<Option<vision::GraspCheckpoint>> {
    if config.get("grasp_checkpoint").is_none() && config.get("grasp_estimator").is_none() {
        return Ok(None);
    }
    let path = controller_path.with_file_name("grasp-checkpoint.json");
    let expected = config["grasp_checkpoint"]
        .as_str()
        .ok_or_else(|| io::Error::other("Missing grasp checkpoint digest"))?;
    let estimator = &config["grasp_estimator"];
    let valid = match fs::read(&path) {
        Ok(raw) => {
            crate::sha256_bytes(&raw) == expected
                && serde_json::from_slice::<Value>(&raw)? == *estimator
        }
        Err(e) if e.kind() == io::ErrorKind::NotFound => {
            let python = format!("{}\n", crate::evidence_json::canonical(estimator));
            crate::sha256_bytes(python.as_bytes()) == expected
                || crate::sha256_bytes(&serde_json::to_vec_pretty(estimator)?) == expected
        }
        Err(e) => return Err(e),
    };
    if !valid {
        return Err(io::Error::other(
            "Grasp checkpoint differs from the controller",
        ));
    }
    let ck: vision::GraspCheckpoint = serde_json::from_value(estimator.clone())?;
    if ck.method != vision::GRASP_METHOD
        || ck.model_hash != ctrl.model_hash
        || (ck.features != vision::GRASP_FEATURES && ck.features != vision::LEGACY_GRASP_FEATURES)
        || [
            &ck.dataset_sha256,
            &ck.model_hash,
            &ck.teacher_controller_sha256,
            &ck.training_sha256,
        ]
        .iter()
        .any(|s| s.len() != 64 || !s.bytes().all(|b| b.is_ascii_hexdigit()))
        || ck.scale.iter().any(|s| *s <= 0.0)
        || config["parent_controller_sha256"] != ck.teacher_controller_sha256
        || config["training_dataset"] != ck.dataset_sha256
    {
        return Err(io::Error::other("Invalid grasp checkpoint contract"));
    }
    Ok(Some(ck))
}

#[derive(Default)]
pub(super) struct Perception {
    pub cube: [f64; 3],
    pub yaw: f64,
    pub confirmed_carry: bool,
    pub table_height: Option<f64>,
}

impl Perception {
    pub fn locate(
        &mut self,
        head: &[u8],
        camera: &Transform3,
        odom: &Transform3,
        obs: &vision::CubeObservation,
        color: TargetColor,
        width: f64,
    ) {
        self.cube = odom.transform_point([
            obs.base_xy_m[0],
            obs.base_xy_m[1],
            width / 2.0 - odom.pos[2],
        ]);
        self.cube[2] = width / 2.0;
        if let Some((center, yaw)) = vision::cube_top_pose(head, camera, color, width, self.cube) {
            self.cube = center;
            self.yaw = yaw;
        }
    }

    pub fn dock(
        &mut self,
        edge: Option<([f64; 2], [f64; 2], f64)>,
        index: usize,
        count: usize,
    ) -> Option<([f64; 2], [f64; 2], f64)> {
        let (mid, normal, height) = edge?;
        self.table_height = Some(height);
        let along = [-normal[1], normal[0]];
        let offset = (index as f64 - (count - 1) as f64 / 2.0) * 0.095;
        let point = |inward: f64, lateral: f64| {
            [
                mid[0] + normal[0] * inward + along[0] * lateral,
                mid[1] + normal[1] * inward + along[1] * lateral,
            ]
        };
        self.confirmed_carry.then(|| {
            (
                point(0.065, offset),
                point(-0.385, offset - 0.22),
                normal[1].atan2(normal[0]),
            )
        })
    }
}

pub(super) fn save_frames(
    out: &Path,
    step: usize,
    frames: &[Vec<u8>; 3],
) -> io::Result<serde_json::Map<String, Value>> {
    let folder = out.join("grasp-observations").join(format!("{step:06}"));
    fs::create_dir_all(&folder)?;
    let mut hashes = serde_json::Map::new();
    for (camera, pixels) in OnboardCameraId::ALL.iter().zip(frames) {
        let png = renderer::encode_png(W, H, pixels)?;
        hashes.insert(camera.name().to_owned(), json!(crate::sha256_bytes(&png)));
        fs::write(folder.join(format!("{}.png", camera.name())), png)?;
    }
    Ok(hashes)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn portable_python_checkpoint_and_separate_file_verify_the_same_digest() {
        let hash = "a".repeat(64);
        let ctrl: NativeController = serde_json::from_value(json!({
            "joint":"left_j2_pitch","delta_rad":0.0,"robot":"Nano","task":"transfer red",
            "provider":"reference","model_hash":hash,
        }))
        .unwrap();
        let estimator = json!({"method":vision::GRASP_METHOD,"features":vision::GRASP_FEATURES,
            "model_hash":hash,"dataset_sha256":hash,"teacher_controller_sha256":hash,"training_sha256":hash,
            "mean":vec![0.0;10],"scale":vec![1.0;10],"weights":vec![2.9802322387695312e-8;10],"bias":-0.05});
        let bytes = format!("{}\n", crate::evidence_json::canonical(&estimator));
        assert!(bytes.contains("2.9802322387695312e-08"));
        let plan = json!({"grasp_checkpoint":crate::sha256_bytes(bytes.as_bytes()),"grasp_estimator":estimator,
            "training_dataset":hash,"parent_controller_sha256":hash});
        let dir = std::env::temp_dir().join(format!("aisle-portable-grasp-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let controller = dir.join("controller.json");
        assert!(checkpoint(&plan, &ctrl, &controller).unwrap().is_some());
        std::fs::write(dir.join("grasp-checkpoint.json"), bytes).unwrap();
        assert!(checkpoint(&plan, &ctrl, &controller).unwrap().is_some());
        std::fs::write(dir.join("grasp-checkpoint.json"), b"{}").unwrap();
        assert!(checkpoint(&plan, &ctrl, &controller).is_err());
        std::fs::remove_dir_all(dir).unwrap();
    }
}
