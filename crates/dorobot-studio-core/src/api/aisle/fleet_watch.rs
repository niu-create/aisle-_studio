//! Subscribe to the status and RGB preview of an existing local worker trial.
use super::{read, save_selection};
use dorobot_nexus_native::{sha256_bytes, SimCancel};
use serde_json::{json, Value};
use std::{fs, io, path::Path, process::Command, time::Duration};

pub(super) fn watch(
    node: &str,
    mut job: Value,
    trial: &Path,
    spool: &Path,
    out: &Path,
    stop: &SimCancel,
) -> io::Result<()> {
    if node != "local" {
        return Err(io::Error::other(format!(
            "Worker {node} requires the configured remote worker transport"
        )));
    }

    let mut frame = Value::Null;
    while !stop.is_cancelled() {
        let lease = spool.join("leases.sqlite");
        if lease.is_file() && trial.starts_with(spool) {
            let query=format!("SELECT CASE WHEN state IN ('reserved','running','stopping') AND deadline < unixepoch() THEN 'lost' ELSE state END FROM jobs WHERE id='{}'",job["id"].as_str().unwrap());
            let row = Command::new("sqlite3")
                .arg("-readonly")
                .arg(&lease)
                .arg(query)
                .output()?;
            if !row.status.success() {
                return Err(io::Error::other("Cannot read local worker lease"));
            }
            let state = String::from_utf8_lossy(&row.stdout).trim().to_owned();
            if state.is_empty() {
                return Err(io::Error::other("Unknown local worker job"));
            }
            job["state"] = state.into();
        } else if trial.join("result.json").is_file() {
            job["state"] = "completed".into();
        } else if trial.join("error.json").is_file() {
            job["state"] = "failed".into();
        } else if !trial.is_dir() {
            return Err(io::Error::other("Local worker trial is unavailable"));
        } else if trial.join("progress.json").exists() {
            job["state"] = "running".into();
        }
        job["progress"] = read(trial, "progress.json").unwrap_or_default();
        job["result"] = read(trial, "result.json").unwrap_or_default();
        if let Ok(bytes) = fs::read(trial.join("preview.rgb")) {
            let (width, height) = match bytes.len().checked_sub(4) {
                Some(768000) => (640, 400),
                Some(460800) => (480, 320),
                Some(518400) => (480, 360),
                _ => return Err(io::Error::other("Incomplete worker preview")),
            };
            let tick = u32::from_be_bytes(bytes[..4].try_into().unwrap());
            if frame["tick"] != tick {
                frame = json!({"tick":tick,"width":width,"height":height,"sha256":sha256_bytes(&bytes[4..])});
                fs::write(out.join("preview.tmp"), bytes)?;
                fs::rename(out.join("preview.tmp"), out.join("preview.rgb"))?;
            }
        }
        save_selection(out, "watch.json", &json!({"job":job,"frame":frame}))?;
        if !matches!(
            job["state"].as_str(),
            Some("reserved" | "running" | "stopping")
        ) {
            break;
        }
        std::thread::sleep(Duration::from_millis(160));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn native_worker_reports_terminal_result_and_matching_frame() {
        let dir = tempfile::tempdir().unwrap();
        let trial = dir.path().join("trial");
        let out = dir.path().join("watch");
        fs::create_dir(&trial).unwrap();
        fs::create_dir(&out).unwrap();
        fs::write(trial.join("result.json"), r#"{"task_success":true}"#).unwrap();
        let mut preview = vec![17; 4 + 640 * 400 * 3];
        preview[..4].copy_from_slice(&71u32.to_be_bytes());
        fs::write(trial.join("preview.rgb"), &preview).unwrap();
        watch(
            "local",
            json!({"id":"worker1","state":"running"}),
            &trial,
            &dir.path().join("local-worker"),
            &out,
            &SimCancel::default(),
        )
        .unwrap();
        let report = read(&out, "watch.json").unwrap();
        assert_eq!(report["job"]["state"], "completed");
        assert_eq!(report["frame"]["tick"], 71);
        assert_eq!(report["frame"]["sha256"], sha256_bytes(&preview[4..]));
        assert_eq!(fs::read(out.join("preview.rgb")).unwrap(), preview);
    }
}
