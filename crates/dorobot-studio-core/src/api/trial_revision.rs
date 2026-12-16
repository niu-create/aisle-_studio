//! Pure-Rust trial annotation, derived variant authoring, and rerun batch builder replacing
//! `tools/aisle_workbench/trial_revision.py` and `experiment_job.py` in Evidence.

use std::fs;
use std::io;
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

use serde_json::{json, Value};

fn read_json(path: &Path) -> io::Result<Value> {
    let bytes = fs::read(path)?;
    serde_json::from_slice(&bytes)
        .map_err(|e| io::Error::other(format!("Invalid JSON {}: {e}", path.display())))
}

fn write_atomic(path: &Path, val: &Value) -> io::Result<()> {
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent)?;
    }
    let tmp = path.with_extension("json.tmp");
    fs::write(&tmp, serde_json::to_vec_pretty(val)?)?;
    fs::rename(&tmp, path)?;
    Ok(())
}

fn now_unix_string() -> String {
    let secs = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_secs();
    format!("{secs}")
}

fn unique_id() -> String {
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos();
    let rnd: u64 = fastrand::u64(..);
    format!("{nanos:x}-{rnd:08x}")
}

fn locate_source_trial(batch_dir: &Path, run_id: &str) -> io::Result<(Value, Value, PathBuf)> {
    let job = read_json(&batch_dir.join("batch.json"))?;
    let row = job["repetitions"]
        .as_array()
        .and_then(|arr| arr.iter().find(|r| r["run_id"].as_str() == Some(run_id)))
        .cloned()
        .ok_or_else(|| io::Error::other(format!("Run '{run_id}' not found in batch.json")))?;
    let status = row["status"].as_str().unwrap_or("");
    if !matches!(status, "completed" | "failed" | "stopped" | "succeeded" | "passed") {
        return Err(io::Error::other("Select a finished trial"));
    }
    let trial_dir = row["trial_dir"]
        .as_str()
        .map(|rel| {
            let p = PathBuf::from(rel);
            if p.is_absolute() { p } else { batch_dir.join(p) }
        })
        .unwrap_or_else(|| batch_dir.join("trials").join(run_id));
    Ok((job, row, trial_dir))
}

/// Saves a versioned annotation JSON for a finished batch trial (replaces `trial_revision.py annotate`).
pub fn annotate(batch_dir: &Path, run_id: &str, data: &Value) -> io::Result<Value> {
    let (_, row, _) = locate_source_trial(batch_dir, run_id)?;
    let revision = data["revision"].as_u64().unwrap_or(0) as usize;
    let name = data["name"].as_str().unwrap_or("").trim();
    if name.is_empty() {
        return Err(io::Error::other("Enter a run name"));
    }
    let notes = data["notes"]
        .as_str()
        .ok_or_else(|| io::Error::other("Use text notes"))?;
    let fields = if data["fields"].is_object() {
        data["fields"].clone()
    } else {
        json!({})
    };
    let tags = data["tags"]
        .as_array()
        .filter(|a| a.iter().all(|v| v.is_string()))
        .cloned()
        .ok_or_else(|| io::Error::other("Enter text tags"))?;

    let ann_dir = batch_dir
        .join("annotations")
        .join(row["run_id"].as_str().unwrap_or(run_id));
    fs::create_dir_all(&ann_dir)?;
    let existing: usize = fs::read_dir(&ann_dir)?
        .filter_map(|e| e.ok())
        .filter(|e| {
            e.file_name()
                .to_str()
                .is_some_and(|n| n.ends_with(".json") && n.chars().next().is_some_and(|c| c.is_ascii_digit()))
        })
        .count();
    if revision != existing {
        return Err(io::Error::other(
            "Notes changed in another window. Refresh before editing",
        ));
    }
    let rev = revision + 1;
    let saved = json!({
        "name": name,
        "notes": notes,
        "tags": tags,
        "fields": fields,
        "revision": rev,
        "run_id": run_id,
        "updated": now_unix_string(),
    });
    write_atomic(&ann_dir.join(format!("{rev:08}.json")), &saved)?;
    Ok(saved)
}

/// Saves an edited derived variant for a finished trial (replaces `trial_revision.py variant`).
pub fn save_variant(batch_dir: &Path, run_id: &str, data: &Value) -> io::Result<Value> {
    let (job, row, _) = locate_source_trial(batch_dir, run_id)?;
    let name = data["name"].as_str().unwrap_or("").trim();
    if name.is_empty() {
        return Err(io::Error::other("Name the derived configuration"));
    }

    let mut cfg = job["configuration"].clone();
    cfg["name"] = json!(name);
    cfg["seed_mode"] = json!("explicit");
    let seed = data["seed"]
        .as_u64()
        .or_else(|| row["seed"].as_u64())
        .unwrap_or(0);
    let seeds: Vec<u64> = data["seeds"]
        .as_array()
        .map(|a| a.iter().filter_map(|v| v.as_u64()).collect())
        .filter(|v: &Vec<u64>| !v.is_empty())
        .unwrap_or_else(|| vec![seed]);
    cfg["seeds"] = json!(seeds);
    cfg["repeat_count"] = json!(seeds.len());
    if let Some(edits) = data["pose_edits"].as_object() {
        let mut pe = cfg["pose_edits"].as_object().cloned().unwrap_or_default();
        for (k, v) in edits {
            pe.insert(k.clone(), v.clone());
        }
        cfg["pose_edits"] = Value::Object(pe);
    }
    if let Some(params) = data["parameters"].as_array() {
        cfg["parameters"] = Value::Array(params.clone());
    }
    if let Some(rec) = data["recording"].as_object() {
        let mut r = cfg["recording"].as_object().cloned().unwrap_or_default();
        for (k, v) in rec {
            r.insert(k.clone(), v.clone());
        }
        cfg["recording"] = Value::Object(r);
    }
    if let Some(rc) = data["record_cameras"].as_bool() {
        cfg["record_cameras"] = json!(rc);
    }

    let inputs = batch_dir.join("controller");
    let ctrl_path = data["prepared_controller"]
        .as_str()
        .map(PathBuf::from)
        .unwrap_or_else(|| inputs.join("controller.json"));
    let ctrl_sha = dorobot_nexus_native::sha256_file(&ctrl_path)?;
    let task_path = ctrl_path.with_file_name("bound-task.json");
    let task_sha = if task_path.is_file() {
        dorobot_nexus_native::sha256_file(&task_path)?
    } else {
        row["task_sha256"].as_str().unwrap_or("").to_owned()
    };

    let vid = unique_id();
    let parent = json!({
        "batch_id": job["batch_id"],
        "run_id": run_id,
        "sample_sha256": row["sample_sha256"],
        "task_sha256": row["task_sha256"],
        "controller_sha256": row["controller_sha256"],
        "measured_result_sha256": row["outcome"]["result_sha256"],
    });
    let variant = json!({
        "id": vid,
        "name": name,
        "created": now_unix_string(),
        "parent": parent,
        "configuration": cfg,
        "controller_sha256": ctrl_sha,
        "task_sha256": task_sha,
        "sample_sha256": row["sample_sha256"],
        "samples_sha256": [row["sample_sha256"]],
    });

    let vdir = batch_dir.join("variants").join(run_id);
    fs::create_dir_all(&vdir)?;
    if ctrl_path != inputs.join("controller.json") {
        let frozen = vdir.join(&vid);
        fs::create_dir_all(&frozen)?;
        fs::copy(&ctrl_path, frozen.join("controller.json"))?;
        if task_path.is_file() {
            fs::copy(&task_path, frozen.join("bound-task.json"))?;
        }
    }
    write_atomic(&vdir.join(format!("{vid}.json")), &variant)?;
    Ok(variant)
}

/// Creates a new derived batch directory ready for pure-Rust native execution (replaces
/// `trial_revision.py original|edited` + `experiment_job.py`).
pub fn create_derived_batch(
    batch_dir: &Path,
    run_id: &str,
    variant_id: Option<&str>,
) -> io::Result<(PathBuf, PathBuf, Option<PathBuf>, Vec<(String, u64)>)> {
    let (job, row, _) = locate_source_trial(batch_dir, run_id)?;
    let mut cfg = job["configuration"].clone();
    let mut ctrl_src = batch_dir.join("controller/controller.json");
    let mut task_src = batch_dir.join("controller/bound-task.json");

    if let Some(vid) = variant_id {
        let vdoc = read_json(&batch_dir.join("variants").join(run_id).join(format!("{vid}.json")))?;
        cfg = vdoc["configuration"].clone();
        let alt_ctrl = batch_dir
            .join("variants")
            .join(run_id)
            .join(vid)
            .join("controller.json");
        if alt_ctrl.is_file() {
            ctrl_src = alt_ctrl;
            let alt_task = ctrl_src.with_file_name("bound-task.json");
            if alt_task.is_file() {
                task_src = alt_task;
            }
        }
    } else {
        let base_name = cfg["name"].as_str().unwrap_or("Derived");
        cfg["name"] = json!(format!("{base_name} · original rerun"));
        cfg["seeds"] = json!([row["seed"].as_u64().unwrap_or(0)]);
        cfg["repeat_count"] = json!(1);
    }

    let batches_root = batch_dir.parent().unwrap_or(batch_dir);
    let new_batch_id = format!("derived-{}", unique_id());
    let new_batch_dir = batches_root.join(&new_batch_id);
    let new_ctrl_dir = new_batch_dir.join("controller");
    let new_trials_dir = new_batch_dir.join("trials");
    fs::create_dir_all(&new_ctrl_dir)?;
    fs::create_dir_all(&new_trials_dir)?;

    let new_ctrl = new_ctrl_dir.join("controller.json");
    fs::copy(&ctrl_src, &new_ctrl)?;
    let new_task = if task_src.is_file() {
        let dst = new_ctrl_dir.join("bound-task.json");
        fs::copy(&task_src, &dst)?;
        Some(dst)
    } else {
        None
    };

    let ctrl_sha = dorobot_nexus_native::sha256_file(&new_ctrl)?;
    let task_sha = new_task
        .as_ref()
        .and_then(|p| dorobot_nexus_native::sha256_file(p).ok())
        .unwrap_or_default();

    let seeds: Vec<u64> = cfg["seeds"]
        .as_array()
        .map(|a| a.iter().filter_map(|v| v.as_u64()).collect())
        .filter(|v: &Vec<u64>| !v.is_empty())
        .unwrap_or_else(|| vec![row["seed"].as_u64().unwrap_or(0)]);

    let mut reps = Vec::new();
    let mut run_seeds = Vec::new();
    for (idx, seed) in seeds.into_iter().enumerate() {
        let rid = format!("r{:03}-{}", idx + 1, unique_id());
        let tdir = new_trials_dir.join(&rid);
        fs::create_dir_all(&tdir)?;
        let rep = json!({
            "run_id": rid,
            "index": idx + 1,
            "seed": seed,
            "status": "running",
            "trial_dir": format!("trials/{rid}"),
            "controller_sha256": ctrl_sha,
            "task_sha256": task_sha,
            "recording": cfg["recording"],
        });
        write_atomic(&tdir.join("manifest.json"), &rep)?;
        reps.push(rep);
        run_seeds.push((rid, seed));
    }

    let batch_doc = json!({
        "batch_id": new_batch_id,
        "created": now_unix_string(),
        "status": "running",
        "configuration": cfg,
        "parent": {
            "batch_id": job["batch_id"],
            "run_id": run_id,
            "variant_id": variant_id,
        },
        "repetitions": reps,
    });
    write_atomic(&new_batch_dir.join("batch.json"), &batch_doc)?;
    Ok((new_batch_dir, new_ctrl, new_task, run_seeds))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn notes_variant_and_derived_batch_round_trip_without_python() {
        let dir = tempfile::tempdir().expect("tempdir");
        let batch = dir.path().join("batch-1");
        fs::create_dir_all(batch.join("controller")).unwrap();
        fs::create_dir_all(batch.join("trials/r001")).unwrap();
        write_atomic(
            &batch.join("controller/controller.json"),
            &json!({"robot": "Nano", "kind": "joint-inspection", "joint": "left_j2_pitch", "delta_rad": 0.1}),
        )
        .unwrap();
        write_atomic(
            &batch.join("batch.json"),
            &json!({
                "batch_id": "batch-1",
                "configuration": {"name": "Base", "seeds": [7], "recording": {"robot_trace": false}},
                "repetitions": [{"run_id": "r001", "index": 1, "seed": 7, "status": "completed"}]
            }),
        )
        .unwrap();

        let rev = annotate(
            &batch,
            "r001",
            &json!({"revision": 0, "name": "Check 1", "notes": "Clean run", "tags": ["nano", "pass"], "fields": {"gain": 18}}),
        )
        .expect("annotate");
        assert_eq!(rev["name"], "Check 1");
        assert_eq!(rev["revision"], 1);

        let variant = save_variant(
            &batch,
            "r001",
            &json!({"name": "Seed 42", "seeds": [42, 43]}),
        )
        .expect("save_variant");
        let vid = variant["id"].as_str().expect("variant id");

        let (derived_dir, ctrl, _task, seeds) =
            create_derived_batch(&batch, "r001", Some(vid)).expect("create_derived_batch");
        assert!(derived_dir.join("batch.json").is_file());
        assert!(ctrl.is_file());
        assert_eq!(seeds.len(), 2);
        assert_eq!(seeds[0].1, 42);
        assert_eq!(seeds[1].1, 43);
    }
}
