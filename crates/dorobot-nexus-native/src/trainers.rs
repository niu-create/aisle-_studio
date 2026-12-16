//! Pure-Rust offline trainers and camera calibration solvers replacing AISLE Python scripts:
//! - `nano_grasp_checkpoint.py` -> `train_nano_grasp_checkpoint` (10-feature Newton-IRLS logistic)
//! - `g1_reach_checkpoint.py`   -> `train_g1_reach_checkpoint` (3-feature ridge regression)
//! - `camera_survey.py`         -> `calibrate_nano_cameras` (rectified rig validator + PnP fit)

use std::collections::BTreeMap;
use std::fs;
use std::io;
use std::path::Path;

use serde_json::{json, Value};

use crate::vision::{
    train_grasp_logistic, wrist_carry_features, GraspCheckpoint, OnboardCameraId, TargetColor,
    GRASP_FEATURES, GRASP_METHOD,
};
use crate::{atomic_write_json, sha256_bytes, sha256_file};

pub const G1_REACH_METHOD: &str = "g1-shoulder-ridge-v1";

/// Pure-Rust replacement for `tools/aisle_workbench/g1_reach_checkpoint.py::train`.
///
/// Fits the exact 3-feature linear shoulder correction `[1.0, phase, error / 0.04]` via
/// L2-regularized normal equations (`ridge = 1e-5`) from a successful G1 standing trial, writes
/// `training.json`, `reach-checkpoint.json`, and a revised `controller.json`.
pub fn train_g1_reach_checkpoint(
    trial_dir: &Path,
    dataset_dir: Option<&Path>,
    out_dir: &Path,
) -> io::Result<Value> {
    fs::create_dir_all(out_dir)?;
    let plan_bytes = fs::read(trial_dir.join("controller.json"))?;
    let plan: Value = serde_json::from_slice(&plan_bytes)
        .map_err(|e| io::Error::other(format!("Invalid trial controller.json: {e}")))?;
    let result: Value = serde_json::from_slice(&fs::read(trial_dir.join("result.json"))?)
        .map_err(|e| io::Error::other(format!("Invalid trial result.json: {e}")))?;

    if result["task_success"].as_bool() != Some(true)
        || plan["robot"].as_str() != Some("G1")
        || plan.get("reach_checkpoint").is_some()
    {
        return Err(io::Error::other(
            "Select a successful G1 standing teacher trial without an existing reach checkpoint",
        ));
    }

    let joint = plan["joint"]
        .as_str()
        .ok_or_else(|| io::Error::other("Missing target joint in G1 controller.json"))?;
    let delta_rad = plan["delta_rad"]
        .as_f64()
        .ok_or_else(|| io::Error::other("Missing delta_rad in G1 controller.json"))?;
    let model_hash = plan["model_hash"].as_str().unwrap_or_default().to_owned();
    let parent_ctrl_hash = sha256_bytes(&plan_bytes);

    let traj: Value = serde_json::from_slice(&fs::read(trial_dir.join("trajectory.json"))?)
        .map_err(|e| io::Error::other(format!("Invalid G1 trajectory.json: {e}")))?;
    let pts = traj
        .as_array()
        .or_else(|| traj["points"].as_array())
        .ok_or_else(|| io::Error::other("Missing trajectory points in G1 teacher trial"))?;
    if pts.len() < 10 {
        return Err(io::Error::other(
            "Incomplete G1 standing trajectory (< 10 samples)",
        ));
    }

    let mut xs: Vec<[f64; 3]> = Vec::with_capacity(pts.len());
    let mut ys: Vec<f64> = Vec::with_capacity(pts.len());
    for (idx, p) in pts.iter().enumerate() {
        let phase = p["phase"]
            .as_f64()
            .unwrap_or_else(|| (((idx + 1) as f64) / 10.0).min(1.0));
        let q = p["q_rad"].as_f64().unwrap_or(0.0);
        let target = p["target_rad"].as_f64().unwrap_or(q);
        let reference = p["reference_rad"].as_f64().unwrap_or(delta_rad * phase);
        let err = reference - q;
        xs.push([1.0, phase, err / 0.04]);
        ys.push(target - reference);
    }

    let ridge = 1e-5f64;
    let mut xtx = [[0.0f64; 3]; 3];
    let mut xty = [0.0f64; 3];
    for (x, &y) in xs.iter().zip(ys.iter()) {
        for r in 0..3 {
            xty[r] += x[r] * y;
            for c in 0..3 {
                xtx[r][c] += x[r] * x[c];
            }
        }
    }
    for d in 0..3 {
        xtx[d][d] += ridge;
    }
    let coef = solve_3x3_linear(xtx, xty)
        .ok_or_else(|| io::Error::other("G1 ridge regression matrix is singular"))?;
    if !coef.iter().all(|v| v.is_finite()) {
        return Err(io::Error::other("G1 ridge fit produced non-finite coefficients"));
    }
    let mse: f64 = xs
        .iter()
        .zip(ys.iter())
        .map(|(x, &y)| {
            let pred = x[0] * coef[0] + x[1] * coef[1] + x[2] * coef[2];
            (pred - y).powi(2)
        })
        .sum::<f64>()
        / xs.len() as f64;
    let rmse = mse.sqrt();

    let dataset_hash = dataset_dir
        .and_then(|d| hash_directory_tree(d).ok())
        .unwrap_or_else(|| sha256_file(&trial_dir.join("trajectory.json")).unwrap_or_default());

    let training = json!({
        "method": G1_REACH_METHOD,
        "robot": "G1",
        "model_hash": model_hash,
        "joint": joint,
        "delta_rad": delta_rad,
        "parent_controller_sha256": parent_ctrl_hash,
        "dataset_sha256": dataset_hash,
        "teacher_trial": trial_dir.file_name().and_then(|s| s.to_str()).unwrap_or(""),
        "frames": xs.len(),
        "ridge": ridge,
        "training_rmse_rad": rmse,
    });
    let training_path = out_dir.join("training.json");
    atomic_write_json(&training_path, &training)?;
    let training_sha = sha256_file(&training_path)?;

    let checkpoint = json!({
        "method": G1_REACH_METHOD,
        "robot": "G1",
        "model_hash": model_hash,
        "joint": joint,
        "delta_rad": delta_rad,
        "parent_controller_sha256": parent_ctrl_hash,
        "dataset_sha256": dataset_hash,
        "teacher_trial": trial_dir.file_name().and_then(|s| s.to_str()).unwrap_or(""),
        "frames": xs.len(),
        "weights": coef,
        "training_sha256": training_sha,
    });
    let ck_path = out_dir.join("reach-checkpoint.json");
    atomic_write_json(&ck_path, &checkpoint)?;
    let ck_sha = sha256_file(&ck_path)?;

    let mut revised = plan;
    revised["reach_checkpoint"] = json!(ck_sha);
    revised["training_dataset"] = json!(dataset_hash);
    revised["parent_controller_sha256"] = json!(parent_ctrl_hash);
    atomic_write_json(&out_dir.join("controller.json"), &revised)?;
    Ok(revised)
}

/// Pure-Rust replacement for `tools/aisle_workbench/nano_grasp_checkpoint.py::train`.
///
/// Trains a bounded 10-feature logistic regression carry estimator (`nano-wrist-carry-logistic-v1`)
/// from a recorded Nano pickup trial's wrist frames + joint samples (or explicit labeled rows in
/// `recording.json`), writing `training.json`, `grasp-checkpoint.json`, and revised `controller.json`.
pub fn train_nano_grasp_checkpoint(
    trial_dir: &Path,
    dataset_dir: Option<&Path>,
    out_dir: &Path,
) -> io::Result<Value> {
    fs::create_dir_all(out_dir)?;
    let plan_bytes = fs::read(trial_dir.join("controller.json"))?;
    let plan: Value = serde_json::from_slice(&plan_bytes)
        .map_err(|e| io::Error::other(format!("Invalid trial controller.json: {e}")))?;
    let result: Value = serde_json::from_slice(&fs::read(trial_dir.join("result.json"))?)
        .map_err(|e| io::Error::other(format!("Invalid trial result.json: {e}")))?;

    if result["task_success"].as_bool() != Some(true)
        || plan["robot"].as_str() != Some("Nano")
        || plan.get("grasp_checkpoint").is_some()
    {
        return Err(io::Error::other(
            "Select a successful Nano transfer teacher trial without an existing grasp checkpoint",
        ));
    }

    let model_hash = plan["model_hash"].as_str().unwrap_or_default().to_owned();
    let parent_ctrl_hash = sha256_bytes(&plan_bytes);
    let rec: Value = serde_json::from_slice(&fs::read(trial_dir.join("recording.json"))?)
        .map_err(|e| io::Error::other(format!("Invalid Nano recording.json: {e}")))?;
    let joints: Vec<String> = rec["joints"]
        .as_array()
        .map(|a| {
            a.iter()
                .filter_map(|v| v.as_str().map(str::to_owned))
                .collect()
        })
        .unwrap_or_default();
    let grip_idx = joints.iter().position(|n| n == "left_j6_gripper").unwrap_or(0);
    let roll_idx = joints.iter().position(|n| n == "left_j5_roll").unwrap_or(0);

    let rows = rec["samples"]
        .as_array()
        .ok_or_else(|| io::Error::other("Missing samples in Nano recording.json"))?;

    let color_str = plan["color_order"]
        .as_str()
        .unwrap_or("red")
        .split(',')
        .next()
        .unwrap_or("red");
    let primary_color = TargetColor::parse(color_str).unwrap_or(TargetColor::Red);

    let cam_dir = trial_dir.join("camera");
    let mut pngs: Vec<std::path::PathBuf> = fs::read_dir(&cam_dir)
        .ok()
        .into_iter()
        .flatten()
        .filter_map(|e| e.ok().map(|x| x.path()))
        .filter(|p| p.extension().and_then(|s| s.to_str()) == Some("png"))
        .collect();
    pngs.sort();

    let mut samples: Vec<[f64; 10]> = Vec::new();
    let mut labels: Vec<bool> = Vec::new();

    for (idx, row) in rows.iter().enumerate() {
        let state = row["state"].as_array();
        let grip = state
            .and_then(|s| s.get(grip_idx))
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let roll = state
            .and_then(|s| s.get(roll_idx))
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);

        let held = row["airborne_in_jaw"]
            .as_array()
            .and_then(|a| a.first())
            .and_then(|v| v.as_bool())
            .or_else(|| row["airborne_in_jaw"].as_bool())
            .unwrap_or_else(|| grip >= 0.30);

        let feat = if let Some(png_path) = pngs.get(idx) {
            if let Ok(img) = image::open(png_path) {
                let rgb = img.to_rgb8();
                wrist_carry_features(rgb.as_raw(), rgb.width(), rgb.height(), primary_color, grip, roll)
            } else {
                [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, grip, roll]
            }
        } else {
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, grip, roll]
        };
        samples.push(feat);
        labels.push(held);
    }

    let fit = train_grasp_logistic(&samples, &labels, 0.01)?;
    let dataset_hash = dataset_dir
        .and_then(|d| hash_directory_tree(d).ok())
        .unwrap_or_else(|| sha256_file(&trial_dir.join("recording.json")).unwrap_or_default());

    let positives = labels.iter().filter(|&&y| y).count();
    let negatives = labels.len() - positives;
    let training = json!({
        "method": GRASP_METHOD,
        "model_hash": model_hash,
        "teacher_controller_sha256": parent_ctrl_hash,
        "dataset_sha256": dataset_hash,
        "teacher_trial": trial_dir.file_name().and_then(|s| s.to_str()).unwrap_or(""),
        "frames": samples.len(),
        "positives": positives,
        "negatives": negatives,
        "features": GRASP_FEATURES,
        "ridge": 0.01,
        "training_confusion": {
            "tp": fit.tp,
            "fp": fit.fp,
            "tn": fit.tn,
            "fn": fit.fn_count,
        },
    });
    let training_path = out_dir.join("training.json");
    atomic_write_json(&training_path, &training)?;
    let training_sha = sha256_file(&training_path)?;

    let ck = GraspCheckpoint {
        method: GRASP_METHOD.to_owned(),
        model_hash: model_hash.clone(),
        teacher_controller_sha256: parent_ctrl_hash.clone(),
        dataset_sha256: dataset_hash.clone(),
        features: GRASP_FEATURES.iter().map(|s| (*s).to_owned()).collect(),
        mean: fit.mean,
        scale: fit.scale,
        weights: fit.weights,
        bias: fit.bias,
        training_sha256: training_sha,
    };
    let ck_path = out_dir.join("grasp-checkpoint.json");
    atomic_write_json(&ck_path, &serde_json::to_value(&ck).unwrap())?;
    let ck_sha = sha256_file(&ck_path)?;

    let mut revised = plan;
    revised["grasp_estimator"] = serde_json::to_value(&ck).unwrap();
    revised["grasp_checkpoint"] = json!(ck_sha);
    revised["training_dataset"] = json!(dataset_hash);
    revised["parent_controller_sha256"] = json!(parent_ctrl_hash);
    atomic_write_json(&out_dir.join("controller.json"), &revised)?;
    Ok(revised)
}

/// Pure-Rust replacement for `tools/aisle_workbench/camera_survey.py` (`calibrate` operation).
///
/// Validates a Nano 3-camera survey JSON (`head`, `left_wrist`, `right_wrist`), validates rigid
/// `link_from_camera_gl` transforms (or fits 6-DoF extrinsics from surveyed 3D-2D landmarks via
/// pure-Rust Gauss-Newton PnP), checks reprojection error `<= 2.0 px`, and writes `camera-profile.json`.
pub fn calibrate_nano_cameras(
    survey_path: &Path,
    model_hash: &str,
    out_dir: &Path,
) -> io::Result<Value> {
    fs::create_dir_all(out_dir)?;
    let raw = fs::read(survey_path)?;
    let survey: Value = serde_json::from_slice(&raw)
        .map_err(|e| io::Error::other(format!("Invalid camera survey JSON: {e}")))?;
    let cameras_in = survey["cameras"]
        .as_object()
        .ok_or_else(|| io::Error::other("Camera survey missing 'cameras' object"))?;

    let mut optics = serde_json::Map::new();
    let mut reports = serde_json::Map::new();

    for cam in OnboardCameraId::ALL {
        let name = cam.name();
        let row = cameras_in
            .get(name)
            .and_then(|v| v.as_object())
            .ok_or_else(|| io::Error::other(format!("Calibration requires camera '{name}'")))?;

        let parent = row.get("parent_link").and_then(|v| v.as_str()).unwrap_or("");
        if parent != cam.parent_link() {
            return Err(io::Error::other(format!(
                "Camera '{name}' parent_link '{parent}' differs from expected '{}'",
                cam.parent_link()
            )));
        }
        let res = row
            .get("resolution")
            .and_then(|v| v.as_array())
            .filter(|a| a.len() == 2)
            .ok_or_else(|| io::Error::other(format!("Camera '{name}' missing resolution [w,h]")))?;
        let w = res[0].as_f64().unwrap_or(0.0);
        let h = res[1].as_f64().unwrap_or(0.0);
        if w <= 0.0 || h <= 0.0 {
            return Err(io::Error::other(format!("Invalid resolution for '{name}'")));
        }

        let intr = row
            .get("intrinsics")
            .and_then(|v| v.as_array())
            .filter(|a| a.len() == 3)
            .ok_or_else(|| io::Error::other(format!("Camera '{name}' missing 3x3 intrinsics")))?;
        let fx = intr[0][0].as_f64().unwrap_or(0.0);
        let fy = intr[1][1].as_f64().unwrap_or(0.0);
        let cx = intr[0][2].as_f64().unwrap_or(0.0);
        let cy = intr[1][2].as_f64().unwrap_or(0.0);
        if !fx.is_finite()
            || !fy.is_finite()
            || fx <= 1.0
            || (fx - fy).abs() > 1e-3
            || (cx - w * 0.5).abs() > 1e-2
            || (cy - h * 0.5).abs() > 1e-2
        {
            return Err(io::Error::other(format!(
                "Camera '{name}' requires centered rectified pinhole intrinsics"
            )));
        }

        let has_pose = row.contains_key("link_from_camera_gl");
        let has_marks = row.contains_key("landmarks");
        if has_pose && has_marks {
            return Err(io::Error::other(format!(
                "{name} needs either a declared mount or surveyed landmarks"
            )));
        }

        let pose_mat = if has_pose {
            let mat = parse_mat4(&row["link_from_camera_gl"])?;
            validate_rigid_mat4(name, &mat)?;
            mat
        } else if has_marks {
            let marks = row["landmarks"]
                .as_array()
                .ok_or_else(|| io::Error::other(format!("{name} landmarks must be an array")))?;
            let (mat, rep) = fit_camera_pnp(name, marks, w, h, fx, cx, cy, cam)?;
            reports.insert(name.to_owned(), rep);
            mat
        } else {
            return Err(io::Error::other(format!(
                "{name} needs link_from_camera_gl or surveyed landmarks"
            )));
        };

        optics.insert(
            name.to_owned(),
            json!({
                "parent_link": parent,
                "resolution": [w as u32, h as u32],
                "intrinsics": row["intrinsics"],
                "link_from_camera_gl": pose_mat,
            }),
        );
    }

    let profile = json!({
        "robot": "Nano",
        "model_hash": model_hash,
        "survey_sha256": sha256_bytes(&raw),
        "calibration_source": "imported rectified camera calibration (native Rust)",
        "cameras": optics,
        "camera_mount_checks": reports,
    });
    atomic_write_json(&out_dir.join("camera-profile.json"), &profile)?;
    Ok(profile)
}

fn parse_mat4(v: &Value) -> io::Result<[[f64; 4]; 4]> {
    let rows = v
        .as_array()
        .filter(|a| a.len() == 4)
        .ok_or_else(|| io::Error::other("Expected 4x4 transform matrix"))?;
    let mut m = [[0.0f64; 4]; 4];
    for r in 0..4 {
        let cols = rows[r]
            .as_array()
            .filter(|a| a.len() == 4)
            .ok_or_else(|| io::Error::other("Expected 4 columns per transform row"))?;
        for c in 0..4 {
            let f = cols[c]
                .as_f64()
                .filter(|x| x.is_finite())
                .ok_or_else(|| io::Error::other("Non-finite transform matrix entry"))?;
            m[r][c] = f;
        }
    }
    Ok(m)
}

fn validate_rigid_mat4(name: &str, m: &[[f64; 4]; 4]) -> io::Result<()> {
    if (m[3][0]).abs() > 1e-6
        || (m[3][1]).abs() > 1e-6
        || (m[3][2]).abs() > 1e-6
        || (m[3][3] - 1.0).abs() > 1e-6
    {
        return Err(io::Error::other(format!("{name} bottom transform row must be [0,0,0,1]")));
    }
    for i in 0..3 {
        for j in 0..3 {
            let d = m[0][i] * m[0][j] + m[1][i] * m[1][j] + m[2][i] * m[2][j];
            let target = if i == j { 1.0 } else { 0.0 };
            if (d - target).abs() > 1e-4 {
                return Err(io::Error::other(format!("{name} rotation matrix is not orthonormal")));
            }
        }
    }
    let det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    if (det - 1.0).abs() > 1e-4 {
        return Err(io::Error::other(format!("{name} rotation matrix must have det = +1")));
    }
    Ok(())
}

/// Pure-Rust iterative Levenberg-Marquardt PnP camera extrinsic fitter starting from the nominal
/// Adora Nano camera mount (`camera_cv_from_link` -> `link_from_camera_gl`).
#[allow(clippy::too_many_arguments)]
fn fit_camera_pnp(
    name: &str,
    marks: &[Value],
    w: f64,
    h: f64,
    f: f64,
    cx: f64,
    cy: f64,
    cam: OnboardCameraId,
) -> io::Result<([[f64; 4]; 4], Value)> {
    let mut fit_pts = Vec::new();
    let mut check_pts = Vec::new();
    for m in marks {
        let use_kind = m["use"].as_str().unwrap_or("");
        let xyz = m["link_m"]
            .as_array()
            .filter(|a| a.len() == 3)
            .ok_or_else(|| io::Error::other(format!("{name} landmark missing link_m")))?;
        let uv = m["pixel"]
            .as_array()
            .filter(|a| a.len() == 2)
            .ok_or_else(|| io::Error::other(format!("{name} landmark missing pixel")))?;
        let p = [
            xyz[0].as_f64().unwrap_or(f64::NAN),
            xyz[1].as_f64().unwrap_or(f64::NAN),
            xyz[2].as_f64().unwrap_or(f64::NAN),
        ];
        let q = [
            uv[0].as_f64().unwrap_or(f64::NAN),
            uv[1].as_f64().unwrap_or(f64::NAN),
        ];
        if !p.iter().all(|v| v.is_finite())
            || !q.iter().all(|v| v.is_finite())
            || q[0] < 0.0
            || q[0] >= w
            || q[1] < 0.0
            || q[1] >= h
        {
            return Err(io::Error::other(format!(
                "{name} needs finite link-frame points and pixels inside the image"
            )));
        }
        match use_kind {
            "fit" => fit_pts.push((p, q)),
            "check" => check_pts.push((p, q)),
            _ => return Err(io::Error::other(format!("{name} invalid landmark use '{use_kind}'"))),
        }
    }
    if fit_pts.len() < 6 || check_pts.len() < 3 {
        return Err(io::Error::other(format!(
            "{name} needs at least six fit and three independent check landmarks"
        )));
    }

    // Initialize from nominal mount: convert link_from_camera_gl -> camera_cv_from_link.
    let nom = cam.link_from_camera_gl();
    // R_cv_from_link = diag(1,-1,-1) * R_gl^T
    let mut rot = [
        [nom.rot[0][0], nom.rot[1][0], nom.rot[2][0]],
        [-nom.rot[0][1], -nom.rot[1][1], -nom.rot[2][1]],
        [-nom.rot[0][2], -nom.rot[1][2], -nom.rot[2][2]],
    ];
    let mut tvec = [
        -(rot[0][0] * nom.pos[0] + rot[0][1] * nom.pos[1] + rot[0][2] * nom.pos[2]),
        -(rot[1][0] * nom.pos[0] + rot[1][1] * nom.pos[1] + rot[1][2] * nom.pos[2]),
        -(rot[2][0] * nom.pos[0] + rot[2][1] * nom.pos[1] + rot[2][2] * nom.pos[2]),
    ];

    let project = |r: &[[f64; 3]; 3], t: &[f64; 3], p: [f64; 3]| -> Option<[f64; 2]> {
        let xc = r[0][0] * p[0] + r[0][1] * p[1] + r[0][2] * p[2] + t[0];
        let yc = r[1][0] * p[0] + r[1][1] * p[1] + r[1][2] * p[2] + t[1];
        let zc = r[2][0] * p[0] + r[2][1] * p[1] + r[2][2] * p[2] + t[2];
        if zc <= 1e-4 {
            return None;
        }
        Some([cx + f * xc / zc, cy + f * yc / zc])
    };

    // Damped Gauss-Newton over 6-DoF left tangent perturbation `(wx, wy, wz, tx, ty, tz)`.
    let mut lambda = 1e-3f64;
    for _iter in 0..60 {
        let mut h_mat = [[0.0f64; 6]; 6];
        let mut g_vec = [0.0f64; 6];
        let mut cur_cost = 0.0;
        for &(p, uv) in &fit_pts {
            let xc = rot[0][0] * p[0] + rot[0][1] * p[1] + rot[0][2] * p[2] + tvec[0];
            let yc = rot[1][0] * p[0] + rot[1][1] * p[1] + rot[1][2] * p[2] + tvec[1];
            let zc = (rot[2][0] * p[0] + rot[2][1] * p[1] + rot[2][2] * p[2] + tvec[2]).max(0.02);
            let inv_z = 1.0 / zc;
            let inv_z2 = inv_z * inv_z;
            let eu = (cx + f * xc * inv_z) - uv[0];
            let ev = (cy + f * yc * inv_z) - uv[1];
            cur_cost += eu * eu + ev * ev;

            // d(xc,yc,zc)/d(w, dt) = [-[c]_x, I]
            let ju = [
                -f * xc * yc * inv_z2,
                f * (1.0 + xc * xc * inv_z2),
                -f * yc * inv_z,
                f * inv_z,
                0.0,
                -f * xc * inv_z2,
            ];
            let jv = [
                -f * (1.0 + yc * yc * inv_z2),
                f * xc * yc * inv_z2,
                f * xc * inv_z,
                0.0,
                f * inv_z,
                -f * yc * inv_z2,
            ];
            for a in 0..6 {
                g_vec[a] += ju[a] * eu + jv[a] * ev;
                for b in 0..6 {
                    h_mat[a][b] += ju[a] * ju[b] + jv[a] * jv[b];
                }
            }
        }
        for d in 0..6 {
            h_mat[d][d] += lambda;
        }
        let Some(delta) = solve_6x6_linear(h_mat, g_vec) else {
            break;
        };
        let dr = rodrigues([-delta[0], -delta[1], -delta[2]]);
        let cand_rot = mul_3x3(dr, rot);
        let cand_t = [tvec[0] - delta[3], tvec[1] - delta[4], tvec[2] - delta[5]];
        let mut next_cost = 0.0;
        let mut valid = true;
        for &(p, uv) in &fit_pts {
            let Some(proj) = project(&cand_rot, &cand_t, p) else {
                valid = false;
                break;
            };
            next_cost += (proj[0] - uv[0]).powi(2) + (proj[1] - uv[1]).powi(2);
        }
        if valid && next_cost < cur_cost {
            rot = cand_rot;
            tvec = cand_t;
            lambda = (lambda * 0.3).max(1e-8);
            if (cur_cost - next_cost) < 1e-10 {
                break;
            }
        } else {
            lambda = (lambda * 5.0).min(1e6);
        }
    }

    let max_err = |pts: &[([f64; 3], [f64; 2])]| -> io::Result<f64> {
        let mut worst = 0.0f64;
        for &(p, uv) in pts {
            let proj = project(&rot, &tvec, p).ok_or_else(|| {
                io::Error::other(format!("{name} landmarks must lie in front of the fitted camera"))
            })?;
            let e = ((proj[0] - uv[0]).powi(2) + (proj[1] - uv[1]).powi(2)).sqrt();
            worst = worst.max(e);
        }
        Ok(worst)
    };
    let max_fit_px = max_err(&fit_pts)?;
    let max_check_px = max_err(&check_pts)?;
    if max_fit_px > 2.0 || max_check_px > 2.0 {
        return Err(io::Error::other(format!(
            "{name} reprojection error (fit={max_fit_px:.2}px, check={max_check_px:.2}px) exceeds 2 px"
        )));
    }

    // Convert camera_cv_from_link -> link_from_camera_gl: R_gl = R_cv^T * diag(1,-1,-1), t = -R_cv^T * t_cv.
    let mut pose = [[0.0f64; 4]; 4];
    for r in 0..3 {
        pose[r][0] = rot[0][r];
        pose[r][1] = -rot[1][r];
        pose[r][2] = -rot[2][r];
        pose[r][3] = -(rot[0][r] * tvec[0] + rot[1][r] * tvec[1] + rot[2][r] * tvec[2]);
    }
    pose[3] = [0.0, 0.0, 0.0, 1.0];
    Ok((
        pose,
        json!({
            "fit_points": fit_pts.len(),
            "check_points": check_pts.len(),
            "max_fit_px": max_fit_px,
            "max_check_px": max_check_px,
        }),
    ))
}

fn rodrigues(w: [f64; 3]) -> [[f64; 3]; 3] {
    let theta = (w[0] * w[0] + w[1] * w[1] + w[2] * w[2]).sqrt();
    if theta < 1e-12 {
        return [[1.0, -w[2], w[1]], [w[2], 1.0, -w[0]], [-w[1], w[0], 1.0]];
    }
    let (kx, ky, kz) = (w[0] / theta, w[1] / theta, w[2] / theta);
    let (s, c) = theta.sin_cos();
    let v = 1.0 - c;
    [
        [kx * kx * v + c, kx * ky * v - kz * s, kx * kz * v + ky * s],
        [ky * kx * v + kz * s, ky * ky * v + c, ky * kz * v - kx * s],
        [kz * kx * v - ky * s, kz * ky * v + kx * s, kz * kz * v + c],
    ]
}

fn mul_3x3(a: [[f64; 3]; 3], b: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut out = [[0.0; 3]; 3];
    for r in 0..3 {
        for c in 0..3 {
            out[r][c] = a[r][0] * b[0][c] + a[r][1] * b[1][c] + a[r][2] * b[2][c];
        }
    }
    out
}

fn solve_3x3_linear(mut a: [[f64; 3]; 3], mut b: [f64; 3]) -> Option<[f64; 3]> {
    for col in 0..3 {
        let mut p = col;
        for r in (col + 1)..3 {
            if a[r][col].abs() > a[p][col].abs() {
                p = r;
            }
        }
        if a[p][col].abs() < 1e-14 {
            return None;
        }
        a.swap(col, p);
        b.swap(col, p);
        let d = a[col][col];
        for r in (col + 1)..3 {
            let f = a[r][col] / d;
            for c in col..3 {
                a[r][c] -= f * a[col][c];
            }
            b[r] -= f * b[col];
        }
    }
    let mut x = [0.0; 3];
    for r in (0..3).rev() {
        let mut s = b[r];
        for c in (r + 1)..3 {
            s -= a[r][c] * x[c];
        }
        x[r] = s / a[r][r];
    }
    Some(x)
}

fn solve_6x6_linear(mut a: [[f64; 6]; 6], mut b: [f64; 6]) -> Option<[f64; 6]> {
    for col in 0..6 {
        let mut p = col;
        for r in (col + 1)..6 {
            if a[r][col].abs() > a[p][col].abs() {
                p = r;
            }
        }
        if a[p][col].abs() < 1e-14 {
            return None;
        }
        a.swap(col, p);
        b.swap(col, p);
        let d = a[col][col];
        for r in (col + 1)..6 {
            let f = a[r][col] / d;
            for c in col..6 {
                a[r][c] -= f * a[col][c];
            }
            b[r] -= f * b[col];
        }
    }
    let mut x = [0.0; 6];
    for r in (0..6).rev() {
        let mut s = b[r];
        for c in (r + 1)..6 {
            s -= a[r][c] * x[c];
        }
        x[r] = s / a[r][r];
    }
    Some(x)
}

fn hash_directory_tree(dir: &Path) -> io::Result<String> {
    let mut files = BTreeMap::new();
    let mut stack = vec![dir.to_path_buf()];
    while let Some(cur) = stack.pop() {
        for entry in fs::read_dir(&cur)? {
            let entry = entry?;
            let path = entry.path();
            if path.is_dir() {
                stack.push(path);
            } else if path.is_file() {
                let rel = path
                    .strip_prefix(dir)
                    .unwrap_or(&path)
                    .to_string_lossy()
                    .replace('\\', "/");
                files.insert(rel, sha256_file(&path)?);
            }
        }
    }
    let serialized = serde_json::to_vec(&files)
        .map_err(|e| io::Error::other(format!("Failed to hash directory tree: {e}")))?;
    Ok(sha256_bytes(&serialized))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{SystemTime, UNIX_EPOCH};

    #[test]
    fn g1_reach_ridge_trainer_recovers_exact_linear_weights() {
        let tmp = std::env::temp_dir().join(format!(
            "g1_ridge_test_{}",
            SystemTime::now().duration_since(UNIX_EPOCH).unwrap().as_nanos()
        ));
        let trial = tmp.join("trial");
        let out = tmp.join("out");
        fs::create_dir_all(&trial).unwrap();
        let ctrl = json!({
            "kind": "standing-inspection",
            "robot": "G1",
            "joint": "left_shoulder_pitch_joint",
            "delta_rad": 0.10,
            "model_hash": "abc123",
        });
        atomic_write_json(&trial.join("controller.json"), &ctrl).unwrap();
        atomic_write_json(&trial.join("result.json"), &json!({"task_success": true})).unwrap();
        let mut pts = Vec::new();
        for i in 0..40 {
            let phase = ((i + 1) as f64 / 10.0).min(1.0);
            let reference = 0.10 * phase;
            let err = 0.008 * ((i as f64) * 0.43 + 0.2).sin();
            let q = reference - err;
            let corr = 0.002 + 0.005 * phase + 0.012 * (err / 0.04);
            pts.push(json!({
                "step": i,
                "phase": phase,
                "q_rad": q,
                "reference_rad": reference,
                "target_rad": reference + corr,
            }));
        }
        atomic_write_json(&trial.join("trajectory.json"), &json!({"points": pts})).unwrap();

        let revised = train_g1_reach_checkpoint(&trial, None, &out).expect("train g1 reach");
        assert!(revised["reach_checkpoint"].is_string());
        let ck: Value = serde_json::from_slice(&fs::read(out.join("reach-checkpoint.json")).unwrap()).unwrap();
        let w = ck["weights"].as_array().unwrap();
        assert!((w[0].as_f64().unwrap() - 0.002).abs() < 1e-3);
        assert!((w[1].as_f64().unwrap() - 0.005).abs() < 1e-3);
        assert!((w[2].as_f64().unwrap() - 0.012).abs() < 1e-3);
        let _ = fs::remove_dir_all(&tmp);
    }
}
