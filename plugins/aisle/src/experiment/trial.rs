//! Route each frozen batch layout through the same simulator as its task.
use super::{bound_task_source, json_file, Workbench};
use dorobot_nexus_native::NativeSimRequest;
use std::{fs, io, path::Path, process::Stdio, thread, time::Duration};

pub(super) struct Outcome {
    pub task_success: bool,
    pub backend: String,
    pub reason: String,
}

pub(super) fn run(req: &NativeSimRequest, digest: Option<&str>) -> io::Result<Outcome> {
    if req.robot == "Nano" && req.bound_scene_path.is_some() {
        let plan = json_file(&req.controller_path)?;
        let task = bound_task_source(&req.controller_path).map_err(io::Error::other)?;
        if let Some(cmd) = Workbench::floor_pair_command(
            &plan, &req.out_dir, task.as_deref(), &req.controller_path, digest,
            if req.record_video { req.record_fps } else { 0 },
        )? {
            return floor_pair(req, cmd);
        }
    }
    let o = dorobot_nexus_native::run_native_simulation(req)?;
    let reason = format!(
        "{} · measured {:+.4} rad (err {:+.4} rad, {} steps, {})",
        if o.task_success { "Passed" } else { "Failed" },
        o.measured_delta, o.measured_delta - o.requested_delta, o.steps, o.backend
    );
    Ok(Outcome { task_success: o.task_success, backend: o.backend, reason })
}

// The contact simulator creates a new frame directory. Keep an earlier
// attempt's files out of this attempt, including when video is now disabled.
fn archive_replay(out: &Path) -> io::Result<()> {
    let old = out.join(format!("previous-{}", std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH).unwrap_or_default().as_nanos()));
    for name in ["camera", "simulation.mp4", "preview.rgb", "error.json", "progress.json",
                 "observations.json", "mission.json", "worker.log", "scene-task.json"] {
        let path = out.join(name);
        if path.try_exists()? {
            fs::create_dir_all(&old)?;
            fs::rename(path, old.join(name))?;
        }
    }
    Ok(())
}

fn floor_pair(req: &NativeSimRequest, mut cmd: std::process::Command) -> io::Result<Outcome> {
    let out = &req.out_dir;
    let layout = req.bound_scene_path.as_ref().ok_or_else(|| io::Error::other("Missing batch layout"))?;
    archive_replay(out)?;
    cmd.arg("--layout").arg(layout);
    if req.robot_trace {
        cmd.arg("--robot-trace");
    }
    let log = fs::File::create(out.join("worker.log"))?;
    let mut child = cmd.stdin(Stdio::null()).stdout(log.try_clone()?).stderr(log).spawn()?;
    let status = loop {
        if let Some(status) = child.try_wait()? {
            break status;
        }
        if req.cancel.as_ref().is_some_and(|stop| stop.is_cancelled()) {
            let _ = child.kill();
            child.wait()?;
            let _ = fs::remove_file(out.join("result.json"));
            return Err(io::ErrorKind::Interrupted.into());
        }
        thread::sleep(Duration::from_millis(80));
    };
    if !status.success() {
        let report = json_file(&out.join("error.json")).unwrap_or_default();
        return Err(io::Error::other(report["message"].as_str()
            .unwrap_or("Floor simulation failed. See worker.log.").to_owned()));
    }
    let result = json_file(&out.join("result.json"))?;
    let task_success = result["task_success"].as_bool()
        .ok_or_else(|| io::Error::other("Missing floor simulation verdict"))?;
    let reason = format!(
        "{} · {}/2 · {} steps",
        result["error"].as_str().unwrap_or(if task_success { "Passed" } else { "Failed" }),
        result["cubes_placed"], result["steps"]
    );
    Ok(Outcome { task_success, backend: "Nexus3D · floor pair".into(), reason })
}
