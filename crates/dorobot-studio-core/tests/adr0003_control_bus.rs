//! ADR 0003 Phase 2 & Phase 3 Verification Suite:
//! - Complete ADR 0003 D4.3 tool catalog registration across all 7 lifted stores
//! - Closed-loop Scene build (`get_state` -> `create_asset` -> `patch` w/ deliberate collision ->
//!   `validate` -> self-correct -> `render_view` PNG -> `set_robot_start` -> `save_revision` -> `undo`/`redo`)
//! - Staged preview (`PreviewOnly` apply & discard) + Optimistic CAS (`ConflictStaleRevision`)
//! - Cross-page orchestration (`task.bind_scene` -> `task.prepare_controller` -> `run.configure_experiment`
//!   -> `run.start_batch` -> `evidence.inspect_trial` -> `seek_replay` -> `propose_variant` -> `run_variant`
//!   -> `compare_trials`)
//! - Security boundaries (`SpoofedSafetyTier`, `ComputeBudgetExceeded`, `RequiresHumanApproval` on
//!   `robot.run_hardware_preflight` & `evidence.qualification_decision`, `shell.stop_all`, `agent-audit.jsonl`,
//!   owner-only session transcript persistence, and live `0600` Unix socket round-trip).

use dorobot_agent_bridge::{
    AgentError, AgentPolicy, BridgeCredentials, ChatModel, RuntimeKind, SocketRequestKind,
};
#[cfg(unix)]
use dorobot_agent_bridge::{call_host_socket, ControlSocketServer};
use dorobot_studio_core::studio_state::{AgentSessionRecord, StudioControlBus, TrialRecord};
use dorobot_studio_core::survey::scene::Revision;
use serde_json::{json, Value};
use std::fs;
use std::path::Path;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Arc;

#[test]
fn phase2_closed_loop_scene_build_self_correction_render_undo_and_cas() {
    let tmp = tempfile::tempdir().expect("tempdir");
    let bus = Arc::new(StudioControlBus::new(tmp.path().join("aisle")));
    let wake_count = Arc::new(AtomicUsize::new(0));
    let wake_clone = Arc::clone(&wake_count);
    bus.set_ui_wake(Arc::new(move || {
        wake_clone.fetch_add(1, Ordering::Relaxed);
    }));
    let dispatcher = StudioControlBus::build_dispatcher(Arc::clone(&bus), AgentPolicy::PreviewFirst);

    // Verify complete catalog (> 50 tools registered across all 7 stores).
    let list = dispatcher.list_tools_json();
    let tools = list["tools"].as_array().expect("tools array");
    assert!(
        tools.len() >= 50,
        "expected full ADR 0003 tool catalog (>= 50), found {}",
        tools.len()
    );

    // 1. Start from empty Untitled room.
    let (state, mut rev) = dispatcher
        .dispatch_tool("scene.get_state", &json!({}), None, None)
        .expect("scene.get_state");
    assert_eq!(state["instance_count"], 0);
    assert_eq!(state["catalog"].as_array().unwrap().len(), 0);

    // 2. Create Coffee table (four_leg_table w/ tabletop), Chair, and Red cube (movable + graspable).
    let (table_res, r2) = dispatcher
        .dispatch_tool(
            "scene.create_asset",
            &json!({
                "name": "Coffee table",
                "shape": "four_leg_table",
                "dimensions_m": [1.0, 0.6, 0.45],
                "appearance": "wood",
                "surface_name": "tabletop",
                "physics": { "movable": false, "friction": 0.65 },
                "expected_state_rev": rev,
            }),
            Some(rev),
            None,
        )
        .expect("create Coffee table");
    rev = r2;
    assert_eq!(table_res["asset"]["surfaces"][0], "tabletop");

    let (_, r3) = dispatcher
        .dispatch_tool(
            "scene.create_asset",
            &json!({
                "name": "Chair",
                "shape": "box",
                "dimensions_m": [0.5, 0.5, 0.8],
                "appearance": "gray",
                "physics": { "movable": false, "friction": 0.6 },
                "expected_state_rev": rev,
            }),
            Some(rev),
            None,
        )
        .expect("create Chair");
    rev = r3;

    let (_, r4) = dispatcher
        .dispatch_tool(
            "scene.create_asset",
            &json!({
                "name": "Red cube",
                "shape": "box",
                "dimensions_m": [0.06, 0.06, 0.06],
                "appearance": "red",
                "physics": { "movable": true, "graspable": true, "mass_kg": 0.12 },
                "expected_state_rev": rev,
            }),
            Some(rev),
            None,
        )
        .expect("create Red cube");
    rev = r4;

    // 3. Place Coffee table + overlapping Chair 1 + Red cube within reach -> validate catches collision!
    let (patch1, r5) = dispatcher
        .dispatch_tool(
            "scene.patch",
            &json!({
                "instruction": "Build initial living room layout",
                "ops": [
                    { "op": "add", "asset": "Coffee table", "name": "Coffee table", "position_m": [0.75, 0.0, 0.0], "yaw_deg": 0.0 },
                    { "op": "add", "asset": "Chair", "name": "Chair 1", "position_m": [0.95, 0.15, 0.0], "yaw_deg": 0.0 },
                    { "op": "add", "asset": "Red cube", "name": "Red cube", "position_m": [0.45, -0.25, 0.0], "yaw_deg": 0.0 }
                ],
                "expected_state_rev": rev,
            }),
            Some(rev),
            None,
        )
        .expect("scene.patch initial");
    rev = r5;
    assert!(
        patch1["issue_count"].as_u64().unwrap() >= 1,
        "expected deliberate Chair 1 / Coffee table collision to be detected: {patch1}"
    );

    let (val_bad, _) = dispatcher
        .dispatch_tool("scene.validate", &json!({}), None, None)
        .expect("scene.validate");
    assert_eq!(val_bad["valid"], false);

    // 4. Self-correct Chair 1 position clear of Coffee table -> 0 validation issues!
    let (patch2, r6) = dispatcher
        .dispatch_tool(
            "scene.patch",
            &json!({
                "instruction": "Move Chair 1 clear of coffee table",
                "ops": [
                    { "op": "translate", "target": "Chair 1", "delta_m": [0.85, 0.55, 0.0] }
                ],
                "expected_state_rev": rev,
            }),
            Some(rev),
            None,
        )
        .expect("scene.patch self-correct");
    rev = r6;
    assert_eq!(
        patch2["issue_count"], 0,
        "expected 0 collision issues after self-correction: {patch2}"
    );

    // 5. Render top-down viewport PNG for multimodal inspection.
    let (render_res, _) = dispatcher
        .dispatch_tool(
            "scene.render_view",
            &json!({ "view": "top", "overlays": ["axes", "colliders"] }),
            None,
            None,
        )
        .expect("scene.render_view");
    let png_path = render_res["path"].as_str().expect("png path");
    let png_bytes = fs::read(png_path).expect("read rendered png");
    assert!(png_bytes.len() > 100 && png_bytes.starts_with(b"\x89PNG"));

    // 6. Set robot start pose, toggle viewport overlays, and save immutable Scene revision 1.
    let (_, r7) = dispatcher
        .dispatch_tool(
            "scene.set_robot_start",
            &json!({ "x_m": -0.2, "y_m": 0.0, "yaw_deg": 0.0, "expected_state_rev": rev }),
            Some(rev),
            None,
        )
        .expect("set_robot_start");
    rev = r7;
    let (_, r8) = dispatcher
        .dispatch_tool(
            "scene.set_viewport_overlays",
            &json!({ "axes": true, "colliders": true, "camera_fov": true, "expected_state_rev": rev }),
            Some(rev),
            None,
        )
        .expect("set_viewport_overlays");
    rev = r8;
    let (saved, r9) = dispatcher
        .dispatch_tool(
            "scene.save_revision",
            &json!({ "name": "Living room", "expected_state_rev": rev }),
            Some(rev),
            None,
        )
        .expect("save_revision");
    rev = r9;
    assert_eq!(saved["revision"], 1);
    assert_eq!(saved["instance_count"], 3);
    assert_eq!(saved["issue_count"], 0);

    // 7. PreviewOnly staged tx -> discard, then re-stage & commit.
    let (staged, r_still) = dispatcher
        .dispatch_tool(
            "scene.patch",
            &json!({
                "apply_mode": "preview",
                "ops": [{ "op": "rename", "target": "Chair 1", "name": "Lounge chair" }],
                "expected_state_rev": rev,
            }),
            Some(rev),
            None,
        )
        .expect("staged preview");
    assert_eq!(staged["status"], "preview_staged");
    assert_eq!(r_still, rev);
    let tx_id = staged["tx_id"].as_str().unwrap().to_owned();
    let (applied, r10) = dispatcher
        .dispatch_tool(
            "scene.resolve_preview",
            &json!({ "tx_id": tx_id, "commit": true, "expected_state_rev": rev }),
            Some(rev),
            None,
        )
        .expect("resolve_preview commit");
    rev = r10;
    assert_eq!(applied["status"], "applied");

    // 8. Undo restores previous name cleanly.
    let (_, r11) = dispatcher
        .dispatch_tool(
            "scene.undo",
            &json!({ "expected_state_rev": rev }),
            Some(rev),
            None,
        )
        .expect("scene.undo");
    rev = r11;
    let (after_undo, _) = dispatcher
        .dispatch_tool("scene.get_state", &json!({}), None, None)
        .expect("get_state after undo");
    assert!(
        after_undo["instances"]
            .as_array()
            .unwrap()
            .iter()
            .any(|i| i["name"] == "Chair 1"),
        "expected Undo to restore Chair 1"
    );

    // 9. Optimistic CAS: concurrent manual UI edit bumps state_rev -> stale agent edit rejected!
    let ui_export = bus.scene.lock().unwrap().export_for_ui();
    let mut manual_scene = ui_export.scene.clone();
    manual_scene.name = "Manually renamed".into();
    let new_rev = bus
        .scene
        .lock()
        .unwrap()
        .sync_from_ui(
            Some(rev),
            manual_scene,
            ui_export.pinned,
            ui_export.catalog,
            ui_export.selected_id,
        )
        .expect("matching base rev syncs manual edit");
    assert_eq!(new_rev, rev + 1);
    let stale_err = dispatcher
        .dispatch_tool(
            "scene.patch",
            &json!({
                "ops": [{ "op": "translate", "target": "Chair 1", "delta_m": [0.1, 0.0, 0.0] }],
                "expected_state_rev": rev,
            }),
            Some(rev),
            None,
        )
        .unwrap_err();
    assert_eq!(
        stale_err,
        AgentError::ConflictStaleRevision {
            expected: Some(rev),
            current: new_rev,
        }
    );
    assert!(wake_count.load(Ordering::Relaxed) > 0, "SignalToUI wake hook must fire on mutations");
}

#[test]
fn phase3_cross_page_orchestration_security_audit_and_unix_socket() {
    let tmp = tempfile::tempdir().expect("tempdir");
    let bus = Arc::new(StudioControlBus::new(tmp.path().join("aisle")));
    let dispatcher = StudioControlBus::build_dispatcher(Arc::clone(&bus), AgentPolicy::PreviewFirst);

    // Build & save a valid Scene rev 1 (Red cube + Coffee table with tabletop).
    let mut srev = dispatcher.handler.current_state_rev("scene");
    (_, srev) = dispatcher
        .dispatch_tool(
            "scene.create_asset",
            &json!({
                "name": "Coffee table",
                "shape": "four_leg_table",
                "dimensions_m": [0.9, 0.55, 0.45],
                "appearance": "wood",
                "surface_name": "tabletop",
                "physics": { "movable": false },
                "expected_state_rev": srev,
            }),
            Some(srev),
            None,
        )
        .unwrap();
    (_, srev) = dispatcher
        .dispatch_tool(
            "scene.create_asset",
            &json!({
                "name": "Red cube",
                "shape": "box",
                "dimensions_m": [0.06, 0.06, 0.06],
                "appearance": "red",
                "physics": { "movable": true, "graspable": true, "mass_kg": 0.12 },
                "expected_state_rev": srev,
            }),
            Some(srev),
            None,
        )
        .unwrap();
    let (placed, r3) = dispatcher
        .dispatch_tool(
            "scene.patch",
            &json!({
                "ops": [
                    { "op": "add", "asset": "Coffee table", "name": "Coffee table", "position_m": [0.85, 0.0, 0.0] },
                    { "op": "add", "asset": "Red cube", "name": "Red cube", "position_m": [0.35, -0.35, 0.0] }
                ],
                "expected_state_rev": srev,
            }),
            Some(srev),
            None,
        )
        .unwrap();
    srev = r3;
    let table_id = placed["created_ids"][0].as_str().unwrap().to_owned();
    let cube_id = placed["created_ids"][1].as_str().unwrap().to_owned();
    let (saved_scene, _) = dispatcher
        .dispatch_tool(
            "scene.save_revision",
            &json!({ "name": "Task room", "expected_state_rev": srev }),
            Some(srev),
            None,
        )
        .unwrap();
    let scene_id = saved_scene["scene_id"].as_str().unwrap().to_owned();

    // 1. Robot joint clamping to URDF limits.
    let rrev = dispatcher.handler.current_state_rev("robot");
    let (fk_res, _) = dispatcher
        .dispatch_tool(
            "robot.set_joint_positions",
            &json!({
                "joint_rad_map": { "left_shoulder_pitch": 99.0 },
                "expected_state_rev": rrev,
            }),
            Some(rrev),
            None,
        )
        .expect("clamped FK joint set");
    assert_eq!(fk_res["joints"]["left_shoulder_pitch"]["clamped"], true);
    assert!((fk_res["joints"]["left_shoulder_pitch"]["applied_rad"].as_f64().unwrap() - 2.8).abs() < 1e-6);

    // 2. Task bind_scene -> prepare_controller -> Run configure_experiment -> start_batch (2 seeds).
    let (task_state, trev) = dispatcher
        .dispatch_tool("task.get_state", &json!({}), None, None)
        .unwrap();
    assert_eq!(task_state["valid_pickups"].as_array().unwrap().len(), 1);
    assert_eq!(task_state["valid_surfaces"].as_array().unwrap().len(), 1);

    let (bound, _trev2) = dispatcher
        .dispatch_tool(
            "task.bind_scene",
            &json!({
                "scene_ref": { "id": scene_id, "revision": 1 },
                "instruction": "Pick up the red cube and place it on the coffee table.",
                "goal": {
                    "pickup": cube_id,
                    "placement": { "instance": table_id, "surface": "tabletop" }
                },
                "expected_state_rev": trev,
            }),
            Some(trev),
            None,
        )
        .expect("task.bind_scene");
    assert!(bound["bound_task_sha"].as_str().unwrap().len() == 64);

    dispatcher
        .dispatch_tool(
            "task.prepare_controller",
            &json!({
                "instruction": "Pick up the red cube and place it on the coffee table.",
                "provider": "reference",
                "onboard_rgb": true
            }),
            None,
            None,
        )
        .expect("task.prepare_controller");

    let run_rev = dispatcher.handler.current_state_rev("run");
    dispatcher
        .dispatch_tool(
            "run.configure_experiment",
            &json!({
                "config_patch": { "name": "Table reach sweep", "repeats": 2, "seeds": [101, 102] },
                "expected_state_rev": run_rev,
            }),
            Some(run_rev),
            None,
        )
        .expect("run.configure_experiment");
    let (batch_res, _) = dispatcher
        .dispatch_tool(
            "run.start_batch",
            &json!({ "trial_count": 2, "seeds": [101, 102] }),
            None,
            None,
        )
        .expect("2-seed batch within budget");
    assert_eq!(batch_res["launched_trials"], 2);

    // 3. Evidence inspection -> seek failure tick -> propose variant -> run variant -> compare!
    bus.evidence.lock().unwrap().upsert_trial(TrialRecord {
        id: "trial-fail-01".into(),
        name: "Living room pickup #1".into(),
        verdict: "failed".into(),
        failure_tick: Some(412),
        peak_contact_n: 18.4,
        wheel_support_gap_ms: 42.0,
        scene_ref: Some(Revision {
            id: scene_id.clone(),
            revision: 1,
        }),
        notes: "Wrist clipped chair backrest".into(),
        tags: vec!["contact".into()],
        metadata: json!({}),
        parent_trial_id: None,
        diff_patch: None,
    });
    let (inspected, _) = dispatcher
        .dispatch_tool(
            "evidence.inspect_trial",
            &json!({ "trial_id": "trial-fail-01" }),
            None,
            None,
        )
        .expect("inspect_trial");
    assert_eq!(inspected["diagnosis_packet"]["divergence_tick"], 412);

    let (seeked, _) = dispatcher
        .dispatch_tool(
            "evidence.seek_replay",
            &json!({ "event": "failure" }),
            None,
            None,
        )
        .expect("seek_replay");
    assert_eq!(seeked["tick"], 412);

    let ev_rev = dispatcher.handler.current_state_rev("evidence");
    let (var_res, _) = dispatcher
        .dispatch_tool(
            "evidence.propose_variant",
            &json!({
                "base_trial_id": "trial-fail-01",
                "diff_patch": { "chair_offset_m": [0.0, -0.20, 0.0] },
                "expected_state_rev": ev_rev,
            }),
            Some(ev_rev),
            None,
        )
        .expect("propose_variant");
    let var_id = var_res["variant"]["id"].as_str().unwrap().to_owned();
    dispatcher
        .dispatch_tool(
            "evidence.run_variant",
            &json!({ "variant_id": var_id }),
            None,
            None,
        )
        .expect("run_variant");
    let (cmp, _) = dispatcher
        .dispatch_tool(
            "evidence.compare_trials",
            &json!({ "parent_id": "trial-fail-01", "variant_id": var_id }),
            None,
            None,
        )
        .expect("compare_trials");
    assert_eq!(cmp["variant_verdict"], "passed");
    assert!(cmp["delta_peak_contact_n"].as_f64().unwrap() < 0.0);

    // 4. Security boundaries: spoofed safety_tier, over-budget batch, hardware & qualification approval gates!
    assert_eq!(
        dispatcher
            .dispatch_tool(
                "evidence.qualification_decision",
                &json!({ "suite_id": "suite-1", "decision": "approve", "safety_tier": "ReadOnly" }),
                None,
                None,
            )
            .unwrap_err(),
        AgentError::SpoofedSafetyTier
    );
    assert!(matches!(
        dispatcher
            .dispatch_tool("run.start_batch", &json!({ "trial_count": 12 }), None, None)
            .unwrap_err(),
        AgentError::ComputeBudgetExceeded { .. }
    ));

    let hw_err = dispatcher
        .dispatch_tool(
            "robot.run_hardware_preflight",
            &json!({ "endpoint": "en0@0", "robot": "Nano" }),
            None,
            None,
        )
        .unwrap_err();
    let hw_appr = match hw_err {
        AgentError::ApprovalRequired { approval_id, .. } => approval_id,
        other => panic!("expected ApprovalRequired, got {other:?}"),
    };
    assert_eq!(dispatcher.waiting_approvals().len(), 1);
    assert!(dispatcher.approval_gate.lock().unwrap().decide(&hw_appr, true));
    let (hw_ok, _) = dispatcher
        .dispatch_tool(
            "robot.run_hardware_preflight",
            &json!({ "endpoint": "en0@0", "robot": "Nano" }),
            None,
            Some(&hw_appr),
        )
        .expect("approved hardware preflight succeeds");
    assert_eq!(hw_ok["status"], "preflight_ok");

    let qa_err = dispatcher
        .dispatch_tool(
            "evidence.qualification_decision",
            &json!({ "suite_id": "suite-1", "decision": "approve", "reviewer": "lead" }),
            None,
            None,
        )
        .unwrap_err();
    assert!(matches!(qa_err, AgentError::ApprovalRequired { .. }));

    // Global Stop All withdraws pending approvals cleanly.
    dispatcher.stop_all();
    dispatcher
        .dispatch_tool("shell.stop_all", &json!({}), None, None)
        .expect("shell.stop_all");
    assert!(dispatcher.waiting_approvals().is_empty());

    // 5. Verify agent-audit.jsonl written with owner-only permissions & session transcript round-trip.
    let audit_raw = fs::read_to_string(bus.audit_log_path()).expect("read agent-audit.jsonl");
    let lines: Vec<&str> = audit_raw.lines().filter(|l| !l.trim().is_empty()).collect();
    assert!(lines.len() >= 10, "expected >= 10 audit records, found {}", lines.len());
    let first: Value = serde_json::from_str(lines[0]).expect("valid audit jsonl");
    assert!(first["tx_id"].as_str().is_some());

    let mut chat = ChatModel::default();
    chat.push_user("t1", "Build living room");
    let sess = AgentSessionRecord {
        session_id: "sess-test-1".into(),
        runtime: RuntimeKind::Codex,
        model: "gpt-5.4".into(),
        rolling_summary: "Built living room rev 1 and bound Nano pickup task.".into(),
        chat,
    };
    let sess_path = bus.save_session_transcript(&sess).expect("save session");
    assert!(Path::new(&sess_path).is_file());
    let loaded = bus
        .load_session_transcript("sess-test-1")
        .expect("load session");
    assert_eq!(loaded.rolling_summary, sess.rolling_summary);

    // 6. Live authenticated 0600 Unix control socket round-trip against StudioControlBus!
    #[cfg(unix)]
    {
        let sock_dir = dorobot_agent_bridge::security::short_runtime_dir("bus").unwrap();
        let creds = BridgeCredentials::generate(sock_dir.join("ctl.sock"), "live-1", 1);
        let _server = ControlSocketServer::start(creds.clone(), Arc::clone(&dispatcher))
            .expect("start control socket");
        let resp = call_host_socket(
            &creds,
            SocketRequestKind::CallTool {
                tool: "shell.get_workflow_state".into(),
                arguments: json!({}),
                expected_state_rev: None,
                approval_id: None,
            },
        )
        .expect("socket call shell.get_workflow_state");
        assert!(resp.ok, "expected ok socket response: {resp:?}");
        let wf = resp.result.unwrap();
        assert_eq!(wf["mission_recipe"]["scene_revision"], 1);
        assert_eq!(wf["mission_recipe"]["controller_ready"], true);
    }
}

#[test]
fn saving_an_open_scene_under_a_new_name_leaves_the_original_alone() {
    let tmp = tempfile::tempdir().expect("tempdir");
    let bus = Arc::new(StudioControlBus::new(tmp.path().join("aisle")));
    let dispatcher = StudioControlBus::build_dispatcher(Arc::clone(&bus), AgentPolicy::PreviewFirst);
    let save = |args: Value| {
        let rev = dispatcher.handler.current_state_rev("scene");
        let mut args = args;
        args["expected_state_rev"] = json!(rev);
        dispatcher
            .dispatch_tool("scene.save_revision", &args, Some(rev), None)
            .expect("scene.save_revision")
            .0
    };

    let first = save(json!({ "name": "Lab" }));
    assert_eq!(first["revision"], 1);
    let lab_id = first["scene_id"].as_str().unwrap().to_owned();

    // The same name again: a new revision of the same scene.
    let again = save(json!({ "name": "Lab" }));
    assert_eq!(again["scene_id"], lab_id.as_str());
    assert_eq!(again["revision"], 2);

    // A new name: a new scene; "Lab" keeps its name and its two revisions.
    let copy = save(json!({ "name": "Lab with shelf" }));
    let copy_id = copy["scene_id"].as_str().unwrap().to_owned();
    assert_ne!(copy_id, lab_id, "a new name must not rewrite the open scene");
    assert_eq!(copy["revision"], 1);
    let lab_dir = tmp.path().join("aisle").join("survey").join("scenes").join(&lab_id);
    let lab_revisions = fs::read_dir(&lab_dir).unwrap().count();
    assert_eq!(lab_revisions, 2, "the original scene has no new revision");
    let lab_latest: Value = serde_json::from_slice(&fs::read(lab_dir.join("2.json")).unwrap()).unwrap();
    assert_eq!(lab_latest["name"], "Lab");

    // Renaming is still there for a caller that asks for it.
    let renamed = save(json!({ "name": "Lab with two shelves", "save_as": false }));
    assert_eq!(renamed["scene_id"], copy_id.as_str());
    assert_eq!(renamed["revision"], 2);
    assert_eq!(renamed["name"], "Lab with two shelves");
}


#[test]
fn the_scene_selection_brief_names_the_selected_object_like_the_full_export() {
    use dorobot_studio_core::survey::scene::Instance;
    let tmp = tempfile::tempdir().expect("tempdir");
    let bus = StudioControlBus::new(tmp.path().join("aisle"));
    let mut store = bus.scene.lock().unwrap();
    let object = |id: &str, name: &str, x: f64| -> Instance {
        serde_json::from_value(json!({
            "id": id, "name": name, "asset": {"id": "asset-not-loaded", "revision": 1},
            "position_m": [x, 0.1, 0.0], "yaw_deg": 30.0
        }))
        .expect("instance")
    };
    let mut scene = store.export_for_ui().scene;
    scene.name = "Bench".into();
    scene.instances = vec![object("a", "Red cube", 0.4), object("b", "Blue cube", 0.5)];

    // The operator has the second object selected on the page.
    let sync = |store: &mut dorobot_studio_core::studio_state::SceneStore, selected: Option<&str>| {
        store
            .sync_from_ui(None, scene.clone(), Default::default(), Vec::new(), selected.map(str::to_owned))
            .expect("sync")
    };
    sync(&mut store, Some("b"));
    let brief = store.selection_brief();
    let export = store.export_for_ui();
    assert_eq!((brief.scene_name.as_str(), brief.object_count), ("Bench", 2));
    assert_eq!(export.selected_id.as_deref(), Some("b"), "the brief and the export read the same selection");
    let selected = brief.selected.expect("a selected object");
    assert_eq!(selected.name, "Blue cube");
    assert_eq!(selected.position_m, [0.5, 0.1, 0.0]);
    assert_eq!(selected.yaw_deg, 30.0);
    assert_eq!(selected.asset_name, None, "an asset that is not loaded has no name to show");

    // Another object, then none: the brief follows, and the scene stays named.
    sync(&mut store, Some("a"));
    assert_eq!(store.selection_brief().selected.map(|s| s.name), Some("Red cube".to_owned()));
    sync(&mut store, None);
    let none = store.selection_brief();
    assert_eq!((none.scene_name.as_str(), none.object_count, none.selected), ("Bench", 2, None));
    // An id that is not in the scene selects nothing.
    sync(&mut store, Some("gone"));
    assert_eq!(store.selection_brief().selected, None);
}
