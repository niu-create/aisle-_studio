//! The CPU fallback backend (every machine without Metal) has to give the same physics as the GPU
//! backend. A build setting can break it without touching the GPU path (see the profile note for
//! `nexus_rbd_shaders3d` in the root Cargo.toml), so this test forces it. It is a test binary of
//! its own because the backend is chosen once per process.

use std::{fs, path::PathBuf};

use dorobot_nexus_native::{prepare_controller, run_native_simulation, NativeSimRequest};

#[test]
fn the_cpu_backend_keeps_the_robot_state_and_moves_the_commanded_joint() {
    std::env::set_var("DOROBOT_NEXUS_FORCE_CPU", "1");

    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let urdf = root.join("data/adora_nano/adora_nano.urdf");
    assert!(urdf.is_file(), "missing {}", urdf.display());
    let out_dir = std::env::temp_dir().join(format!("dorobot-nexus-cpu-test-{}", std::process::id()));
    let _ = fs::remove_dir_all(&out_dir);
    let prep_dir = out_dir.join("prepare");

    prepare_controller(
        "Nano",
        &urdf,
        "Inspect the left shoulder with a small positive joint movement.",
        "reference",
        &prep_dir,
        None,
        Some(0.1),
        None,
        None,
        None,
    )
    .expect("prepare_controller succeeded");

    // The shortest run the engine wrapper accepts: the CPU backend takes about half a second
    // per physics step.
    let controller_path = prep_dir.join("controller.json");
    let mut controller: serde_json::Value =
        serde_json::from_slice(&fs::read(&controller_path).unwrap()).unwrap();
    controller["steps"] = 61.into();
    fs::write(&controller_path, serde_json::to_vec_pretty(&controller).unwrap()).unwrap();

    // A lost robot state (NaN joint velocities) comes back as an error here.
    let outcome = run_native_simulation(&NativeSimRequest {
        robot: "Nano".into(),
        urdf_path: urdf,
        controller_path,
        fixture: "standard".into(),
        out_dir: out_dir.join("run"),
        bound_scene_path: None,
        env_path: None,
        record_video: false,
        record_fps: 20,
        live_view: None,
        cancel: None,
        robot_trace: false,
    })
    .expect("the CPU backend finished the run with a valid robot state");

    assert_eq!(outcome.backend, "cpu");
    assert_eq!(outcome.steps, 61);
    assert!(outcome.task_success, "expected Passed on the CPU backend: {outcome:?}");
    // Metal measures +0.0859 rad for the same 61 steps.
    assert!(
        (outcome.measured_delta - 0.0859).abs() < 0.002,
        "the CPU backend measured {:+.5} rad, Metal measures +0.0859",
        outcome.measured_delta
    );
    let _ = fs::remove_dir_all(&out_dir);
}
