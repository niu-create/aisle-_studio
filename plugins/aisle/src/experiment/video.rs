//! Batch video is independent of the trajectory and agent-history channels.
use dorobot_studio_core::i18n::tr;
use serde_json::{json, Value};
use std::path::Path;

pub(super) const CHOICES: [&str; 4] = [
    "Record all trials",
    "First N trials",
    "Until N successes",
    "Disable video",
];
const ALL: usize = 0;
pub(super) const FIRST: usize = 1;
pub(super) const SUCCESS: usize = 2;
const OFF: usize = 3;

pub(super) fn form(cfg: &Value) -> (usize, u64) {
    let policy = &cfg["video_policy"];
    let choice = match (cfg["record_cameras"].as_bool(), policy["mode"].as_str()) {
        (Some(false), _) => OFF,
        (_, Some("first")) => FIRST,
        (_, Some("success")) => SUCCESS,
        _ => ALL,
    };
    let default_limit = cfg["repeat_count"].as_u64().unwrap_or(3).clamp(1, 3);
    (choice, policy["limit"].as_u64().unwrap_or(default_limit))
}

pub(super) fn configure(cfg: &mut Value, choice: usize, input: &str) -> Result<(), String> {
    if matches!(choice, FIRST | SUCCESS) {
        let count = cfg["repeat_count"].as_u64().unwrap_or(0);
        let limit = input
            .trim()
            .parse::<u64>()
            .ok()
            .filter(|n| (1..=count).contains(n))
            .ok_or_else(|| tr("Enter a whole number from 1 to the repeat count for N"))?;
        let mode = if choice == FIRST { "first" } else { "success" };
        cfg["video_policy"] = json!({"mode":mode,"limit":limit});
    } else if let Some(fields) = cfg.as_object_mut() {
        fields.remove("video_policy");
    }
    cfg["record_cameras"] = json!(choice != OFF);
    Ok(())
}

// Use the persisted receipts so reopening a batch does not reset the quota.
// Native retries reuse their row; a requeued row is no longer completed.
fn successes(job: &Value) -> u64 {
    job["repetitions"]
        .as_array()
        .into_iter()
        .flatten()
        .filter(|r| {
            r["status"] == "completed"
                && r["outcome"]["passed"] == true
                && r["record_video"] == true
                && r["video_frames"].as_u64().unwrap_or(0) > 0
        })
        .count() as u64
}

pub(super) fn should_record(job: &Value, idx: usize) -> bool {
    match form(&job["configuration"]) {
        (OFF, _) => false,
        (FIRST, n) => {
            job["repetitions"][idx]["repetition"]
                .as_u64()
                .unwrap_or(idx as u64 + 1)
                <= n
        }
        (SUCCESS, n) => successes(job) < n,
        _ => true,
    }
}

// Check both ends of the native frame sequence before counting it. The simulation
// can finish successfully without producing video, e.g. if rendering is unavailable.
pub(super) fn recorded_frames(trial: &Path, result: Option<&Value>, requested: bool) -> u64 {
    let count = result.and_then(|r| r["video_frames"].as_u64()).unwrap_or(0);
    if !requested || count == 0 {
        return 0;
    }
    let floor_pair = result.is_some_and(|r| r["task_mode"] == "pair_transfer"
        && r["placement"] == "two_fixed_floor_targets");
    if floor_pair && !trial.join("simulation.mp4").metadata().is_ok_and(|m| m.is_file() && m.len() > 0) {
        return 0;
    }
    for idx in [0, count - 1] {
        let frame = if floor_pair { format!("{idx:05}.jpg") } else { format!("{idx:06}.png") };
        let file = trial.join("camera").join(frame);
        if !file.metadata().is_ok_and(|m| m.is_file() && m.len() > 0) {
            return 0;
        }
    }
    count
}

pub(super) fn progress(job: &Value) -> String {
    match form(&job["configuration"]) {
        (SUCCESS, n) => format!("   ·   {} {}/{n}", tr("Recorded successes"), successes(job)),
        (FIRST, n) => format!(
            "   ·   {}",
            tr("First N trials").replace('N', &n.to_string())
        ),
        (OFF, _) => format!("   ·   {}", tr("Video off")),
        _ => String::new(),
    }
}

pub(super) fn indicator(row: &Value) -> &'static str {
    match row["record_video"].as_bool() {
        Some(true) if row["video_frames"].as_u64().unwrap_or(0) > 0 => "   ·   3D ✓",
        Some(true) if row["status"] == "running" => "   ·   3D …",
        Some(_) => "   ·   3D —",
        None => "",
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn legacy_on_off_and_policy_round_trip() {
        let mut cfg = json!({"repeat_count": 6});
        assert_eq!(form(&cfg), (ALL, 3));
        assert!(should_record(&json!({"configuration":cfg}), 0));
        configure(&mut cfg, SUCCESS, "2").unwrap();
        assert_eq!(form(&cfg), (SUCCESS, 2));
        configure(&mut cfg, OFF, "").unwrap();
        assert_eq!(cfg, json!({"repeat_count":6, "record_cameras":false}));
        assert!(!should_record(&json!({"configuration":cfg}), 0));
        configure(&mut cfg, ALL, "invalid").unwrap();
        assert_eq!(form(&cfg), (ALL, 3));
        for invalid in ["", "0", "-1", "1.5", "7", "a"] {
            assert!(configure(&mut cfg, FIRST, invalid).is_err());
        }
    }

    #[test]
    fn first_n_uses_one_based_repetition_even_after_failure_or_retry() {
        let mut job = json!({"configuration":{"repeat_count":3}, "repetitions":[
            {"repetition":1,"status":"failed"}, {"repetition":2}, {"repetition":3}, {"repetition":1}
        ]});
        configure(&mut job["configuration"], FIRST, "2").unwrap();
        assert_eq!(
            (0..4).map(|i| should_record(&job, i)).collect::<Vec<_>>(),
            [true, true, false, true]
        );
    }

    #[test]
    fn only_recorded_successes_consume_quota_across_resume_and_retry() {
        let passed = json!({"status":"completed", "outcome":{"passed":true}, "record_video":true, "video_frames":3});
        let mut job = json!({"configuration":{"repeat_count":8}, "repetitions":[
            passed, passed, passed, passed, passed, passed, {"status":"planned"}, {"status":"planned"}
        ]});
        configure(&mut job["configuration"], SUCCESS, "2").unwrap();
        job["repetitions"][1]["status"] = json!("cancelled");
        job["repetitions"][2]["outcome"]["passed"] = json!(false);
        job["repetitions"][3]["record_video"] = json!(false);
        job["repetitions"][4]["video_frames"] = json!(0);
        job["repetitions"][5]["status"] = json!("failed");
        assert_eq!(successes(&job), 1);
        assert!(should_record(&job, 6));
        job["repetitions"][6] = passed;
        let mut resumed: Value = serde_json::from_str(&job.to_string()).unwrap();
        assert!(!should_record(&resumed, 7));
        resumed["repetitions"][0]["status"] = json!("planned");
        assert!(should_record(&resumed, 0));
    }

    #[test]
    fn result_without_camera_frames_does_not_count() {
        let dir = std::env::temp_dir().join(format!(
            "studio-video-test-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let cam = dir.join("camera");
        std::fs::create_dir_all(&cam).unwrap();
        let result = json!({"video_frames":2, "task_success":true});
        let count = || recorded_frames(&dir, Some(&result), true);
        assert_eq!(count(), 0);
        std::fs::write(cam.join("000000.png"), b"x").unwrap();
        assert_eq!(count(), 0);
        std::fs::write(cam.join("000001.png"), b"x").unwrap();
        assert_eq!(count(), 2);
        assert_eq!(recorded_frames(&dir, Some(&result), false), 0);
        assert_eq!(recorded_frames(&dir, None, true), 0);
        let pair = json!({"video_frames":2,"task_mode":"pair_transfer","placement":"two_fixed_floor_targets"});
        std::fs::write(cam.join("00000.jpg"), b"x").unwrap();
        std::fs::write(cam.join("00001.jpg"), b"x").unwrap();
        assert_eq!(recorded_frames(&dir, Some(&pair), true), 0);
        std::fs::write(dir.join("simulation.mp4"), b"x").unwrap();
        assert_eq!(recorded_frames(&dir, Some(&pair), true), 2);
        std::fs::remove_dir_all(dir).unwrap();
    }
}
