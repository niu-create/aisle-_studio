//! Pure-Rust catalog, scenario builder, arena health probe, and process runner
//! for the Dora 0.4.1 Atomic Skill Factory (`tools/dora_skill_factory/`).

use std::fs;
use std::io::{self, Read, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::time::Duration;

use serde_json::{json, Value};

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct JudgeCheckSummary {
    pub name: String,
    pub kind: String,
    pub passed: bool,
    pub detail: String,
}

#[derive(Clone, Debug)]
pub struct FrozenDoraSkill {
    pub skill_dir: PathBuf,
    pub local_replay: bool,
    pub outer_agent: String,
    pub solved_on_round: u64,
    pub ticks: u64,
    pub sim_time_s: f64,
    pub wall_time_s: f64,
    pub video_frames: usize,
    pub passed: bool,
    pub tilt_deg: Option<f64>,
    pub contacts_count: usize,
    pub checks: Vec<JudgeCheckSummary>,
    pub skill_code_path: PathBuf,
    pub dataflow_path: PathBuf,
    pub mp4_path: Option<PathBuf>,
    pub frames: Vec<PathBuf>,
    pub keyframes: Vec<(String, PathBuf)>,
}

#[derive(Clone, Debug)]
pub struct DoraScenarioSummary {
    pub id: String,
    pub title: String,
    pub instruction: String,
    pub scenario_path: PathBuf,
    pub object_count: usize,
    pub dynamic_objects: Vec<String>,
    pub predicate_names: Vec<String>,
    pub frozen: Option<FrozenDoraSkill>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ScenarioTemplate {
    SlalomInspect,
    PushCrate,
    ColorPickToTable,
    HybridSort,
}

impl ScenarioTemplate {
    pub const ALL: [Self; 4] = [
        Self::SlalomInspect,
        Self::PushCrate,
        Self::ColorPickToTable,
        Self::HybridSort,
    ];

    pub fn from_index(idx: usize) -> Self {
        Self::ALL.get(idx).copied().unwrap_or(Self::SlalomInspect)
    }

    pub fn label(self, zh: bool) -> &'static str {
        match (self, zh) {
            (Self::SlalomInspect, false) => "Slalom & Beacon Inspect",
            (Self::SlalomInspect, true) => "绕障导航 + 信标巡检",
            (Self::PushCrate, false) => "Heavy Crate Push",
            (Self::PushCrate, true) => "超宽重箱非抓持推箱",
            (Self::ColorPickToTable, false) => "Color Pick-and-Place to Table",
            (Self::ColorPickToTable, true) => "指定颜色抓放上桌",
            (Self::HybridSort, false) => "Hybrid Pick + Push Sort",
            (Self::HybridSort, true) => "混合抓放 + 推箱分拣",
        }
    }
}

#[derive(Clone, Debug)]
pub struct NewScenarioRequest {
    pub id: String,
    pub title: String,
    pub template: ScenarioTemplate,
    pub target_color: String,
    pub instruction: String,
}

pub fn factory_dir(studio_root: &Path) -> PathBuf {
    studio_root.join("tools/dora_skill_factory")
}

pub fn scenarios_dir(studio_root: &Path) -> PathBuf {
    factory_dir(studio_root).join("scenarios")
}

pub fn skills_dir(studio_root: &Path) -> PathBuf {
    factory_dir(studio_root).join("skills")
}

pub fn videos_dir(studio_root: &Path) -> PathBuf {
    factory_dir(studio_root).join("videos")
}

fn read_json(path: &Path) -> Option<Value> {
    let bytes = fs::read(path).ok()?;
    serde_json::from_slice(&bytes).ok()
}

fn collect_pngs_sorted(dir: &Path) -> Vec<PathBuf> {
    let mut frames = Vec::new();
    if let Ok(entries) = fs::read_dir(dir) {
        for entry in entries.flatten() {
            let p = entry.path();
            if p.extension()
                .and_then(|s| s.to_str())
                .is_some_and(|e| e.eq_ignore_ascii_case("png") || e.eq_ignore_ascii_case("jpg"))
            {
                frames.push(p);
            }
        }
    }
    frames.sort();
    frames
}

fn collect_keyframes(skill_dir: &Path) -> Vec<(String, PathBuf)> {
    let kf_dir = skill_dir.join("keyframes");
    let specs = [
        ("Start", "start.png"),
        ("Mid", "mid.png"),
        ("Final", "final.png"),
        ("Top-down", "topdown_final.png"),
        ("Robot Head", "head_final.png"),
    ];
    let mut out = Vec::new();
    for (label, file) in specs {
        let p = kf_dir.join(file);
        if p.is_file() {
            out.push((label.to_owned(), p));
        }
    }
    if out.is_empty() {
        let fallback = skill_dir.join("frame.png");
        if fallback.is_file() {
            out.push(("Final".to_owned(), fallback));
        }
    }
    out
}

fn find_mp4_for_skill(studio_root: &Path, skill_id: &str, skill_dir: &Path) -> Option<PathBuf> {
    let candidates = [
        videos_dir(studio_root).join(format!("{skill_id}_2x.mp4")),
        skill_dir.join(format!("{skill_id}_2x.mp4")),
        skill_dir.join("video_2x.mp4"),
    ];
    candidates.into_iter().find(|p| p.is_file())
}

fn load_frozen_skill(studio_root: &Path, skill_id: &str) -> Option<FrozenDoraSkill> {
    let dir = skills_dir(studio_root).join(skill_id);
    if !dir.is_dir() {
        return None;
    }
    let skill_json = read_json(&dir.join("skill.json"))?;
    let replay = factory_dir(studio_root).join("runs").join(format!("_replay_{skill_id}"));
    let latest = read_json(&replay.join("verdict.json"))
        .filter(|v| v["passed"].is_boolean() && v["dora_rc"].is_number());
    let local_replay = latest.is_some();
    let recording_dir = if local_replay { &replay } else { &dir };
    let verdict_json = latest.unwrap_or_else(|| read_json(&dir.join("verdict.json")).unwrap_or(Value::Null));

    let outer_agent = skill_json["outer_agent"]
        .as_str()
        .unwrap_or("codex")
        .to_owned();
    let solved_on_round = skill_json["solved_on_round"].as_u64().unwrap_or(1);
    let metrics = if local_replay { &verdict_json } else { &skill_json };
    let ticks = metrics["ticks"]
        .as_u64()
        .or_else(|| verdict_json["tick"].as_u64())
        .unwrap_or(0);
    let sim_time_s = metrics["sim_time_s"]
        .as_f64()
        .or_else(|| verdict_json["sim_time_s"].as_f64())
        .unwrap_or(ticks as f64 * 0.01);
    let wall_time_s = metrics["wall_time_s"]
        .as_f64()
        .or_else(|| verdict_json["wall_time_s"].as_f64())
        .unwrap_or(0.0);
    let passed = metrics["passed"]
        .as_bool()
        .or_else(|| verdict_json["passed"].as_bool())
        .unwrap_or(false);

    let checks_src = metrics["checks"]
        .as_array()
        .or_else(|| verdict_json["checks"].as_array());
    let mut checks = Vec::new();
    let mut tilt_deg = verdict_json["eval"]["wheel_guard"]["tilt_deg"].as_f64();
    let mut contacts_count = verdict_json["eval"]["contacts"]
        .as_object()
        .map_or(0, |m| m.len());
    if let Some(arr) = checks_src {
        for item in arr {
            let kind = item["type"].as_str().unwrap_or("").to_owned();
            if kind == "wheel_guard_ok" && tilt_deg.is_none() {
                tilt_deg = item["measured"]["tilt_deg"].as_f64();
            }
            if kind == "zero_contacts" {
                if let Some(obj) = item["measured"]["forbidden_contacts"].as_object() {
                    contacts_count = obj.len();
                }
            }
            checks.push(JudgeCheckSummary {
                name: item["name"].as_str().unwrap_or("check").to_owned(),
                kind,
                passed: item["passed"].as_bool().unwrap_or(false),
                detail: item["detail"].as_str().unwrap_or("").to_owned(),
            });
        }
    }

    let keyframes = collect_keyframes(recording_dir);
    let cam_frames = collect_pngs_sorted(&recording_dir.join("camera"));
    let frames = if !cam_frames.is_empty() {
        cam_frames
    } else {
        keyframes.iter().map(|(_, p)| p.clone()).collect()
    };
    let video_frames = metrics["video_frames"]
        .as_u64()
        .map(|n| n as usize)
        .unwrap_or(frames.len());

    Some(FrozenDoraSkill {
        local_replay,
        skill_code_path: dir.join("skill_node.py"),
        dataflow_path: dir.join("dataflow.yml"),
        mp4_path: find_mp4_for_skill(studio_root, skill_id, &dir),
        skill_dir: dir,
        outer_agent,
        solved_on_round,
        ticks,
        sim_time_s,
        wall_time_s,
        video_frames,
        passed,
        tilt_deg,
        contacts_count,
        checks,
        frames,
        keyframes,
    })
}

/// Scans `tools/dora_skill_factory/scenarios/*.json` and pairs each with its frozen Dora skill.
pub fn list_scenarios(studio_root: &Path) -> io::Result<Vec<DoraScenarioSummary>> {
    let dir = scenarios_dir(studio_root);
    if !dir.is_dir() {
        return Ok(Vec::new());
    }
    let mut paths: Vec<PathBuf> = fs::read_dir(&dir)?
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.extension().and_then(|s| s.to_str()) == Some("json"))
        .collect();
    paths.sort();

    let mut out = Vec::new();
    for path in paths {
        let Some(v) = read_json(&path) else { continue };
        let id = v["id"]
            .as_str()
            .map(str::to_owned)
            .or_else(|| path.file_stem().and_then(|s| s.to_str()).map(str::to_owned))
            .unwrap_or_default();
        if id.is_empty() {
            continue;
        }
        let title = v["title"].as_str().unwrap_or(&id).to_owned();
        let instruction = v["instruction"].as_str().unwrap_or("").to_owned();
        let object_count = v["scene"]["objects"].as_array().map_or(0, Vec::len);
        let dynamic_objects = v["dynamic_objects"]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(|x| x.as_str().map(str::to_owned))
            .collect();
        let predicate_names = v["judge_predicates"]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(|p| p["name"].as_str().map(str::to_owned))
            .collect();
        let frozen = load_frozen_skill(studio_root, &id);
        out.push(DoraScenarioSummary {
            id,
            title,
            instruction,
            scenario_path: path,
            object_count,
            dynamic_objects,
            predicate_names,
            frozen,
        });
    }
    Ok(out)
}

pub fn read_skill_source_bundle(skill: &FrozenDoraSkill) -> String {
    let mut out = String::new();
    out.push_str("# === dataflow.yml (4-node Dora 0.4.1 Arrow IPC graph) ===\n");
    match fs::read_to_string(&skill.dataflow_path) {
        Ok(s) => out.push_str(&s),
        Err(_) => out.push_str("(dataflow.yml not found)\n"),
    }
    out.push_str("\n# === skill_node.py (AST anti-cheat verified · zero /debug/*) ===\n");
    match fs::read_to_string(&skill.skill_code_path) {
        Ok(s) => out.push_str(&s),
        Err(_) => out.push_str("(skill_node.py not found)\n"),
    }
    out
}

fn color_hex(name: &str) -> (&'static str, &'static str) {
    match name.trim().to_ascii_lowercase().as_str() {
        "green" => ("Green", "#1CC844"),
        "blue" => ("Blue", "#1C56EE"),
        "yellow" => ("Yellow", "#F5D818"),
        "cyan" => ("Cyan", "#10D8E8"),
        "purple" => ("Purple", "#B838E8"),
        "orange" => ("Orange", "#F07818"),
        _ => ("Red", "#EE221C"),
    }
}

pub fn sanitize_scenario_id(raw: &str) -> String {
    let mut out = String::new();
    for ch in raw.trim().chars() {
        if ch.is_ascii_alphanumeric() || ch == '_' || ch == '-' {
            out.push(ch.to_ascii_lowercase());
        } else if ch.is_whitespace() && !out.ends_with('_') {
            out.push('_');
        }
    }
    out.trim_matches('_').to_owned()
}

/// Generates and writes a new self-contained scenario JSON with inline scene & judge predicates.
pub fn create_custom_scenario(studio_root: &Path, req: &NewScenarioRequest) -> io::Result<PathBuf> {
    let id = sanitize_scenario_id(&req.id);
    if id.is_empty() {
        return Err(io::Error::other(
            "Scenario ID must contain letters or digits (e.g. 07_custom_task)",
        ));
    }
    let (color_cap, hex) = color_hex(&req.target_color);
    let color_low = color_cap.to_ascii_lowercase();
    let title = if req.title.trim().is_empty() {
        format!("{color_cap} · {}", req.template.label(false))
    } else {
        req.title.trim().to_owned()
    };

    let (timeout_s, dyn_objs, objects, default_instruction, predicates) = match req.template {
        ScenarioTemplate::SlalomInspect => {
            let beacon_name = format!("{color_cap} Beacon");
            (
                200,
                json!([]),
                json!([
                    {
                        "id": "barrier_wall",
                        "name": "Barrier Wall",
                        "position_m": [0.78, 0.18, 0.0],
                        "dimensions_m": [0.14, 0.86, 0.52],
                        "yaw_deg": 0.0,
                        "movable": false,
                        "friction": 0.9,
                        "color": "#526075"
                    },
                    {
                        "id": "target_beacon",
                        "name": beacon_name,
                        "position_m": [1.62, 0.22, 0.0],
                        "dimensions_m": [0.12, 0.12, 0.18],
                        "yaw_deg": 0.0,
                        "movable": false,
                        "friction": 0.9,
                        "color": hex
                    }
                ]),
                format!(
                    "Slalom around Barrier Wall (center=[0.78, 0.18], half=[0.07, 0.43]) via skill.nav_plan + skill.follow_waypoints, then locate the {color_cap} Beacon via onboard RGB (colors=['{color_low}']) and stop 0.30-0.52 m in front facing it with zero wall contacts."
                ),
                json!([
                    {
                        "name": "inspect_target_beacon",
                        "type": "robot_near_object",
                        "object": format!("{color_cap} Beacon"),
                        "min_dist_m": 0.25,
                        "max_dist_m": 0.58,
                        "max_bearing_deg": 25.0
                    },
                    { "name": "zero_wall_contacts", "type": "zero_contacts", "allow": [] },
                    { "name": "upright_supported", "type": "wheel_guard_ok" }
                ]),
            )
        }
        ScenarioTemplate::PushCrate => {
            let crate_name = format!("{color_cap} Crate");
            (
                200,
                json!([crate_name]),
                json!([
                    {
                        "id": "guide_wall",
                        "name": "North Guide Wall",
                        "position_m": [0.95, 0.58, 0.0],
                        "dimensions_m": [0.95, 0.10, 0.45],
                        "yaw_deg": 0.0,
                        "movable": false,
                        "friction": 0.9,
                        "color": "#526075"
                    },
                    {
                        "id": "target_crate",
                        "name": format!("{color_cap} Crate"),
                        "position_m": [0.64, 0.02, 0.0],
                        "dimensions_m": [0.12, 0.12, 0.10],
                        "yaw_deg": 0.0,
                        "movable": true,
                        "friction": 0.75,
                        "color": hex
                    }
                ]),
                format!(
                    "Detect the wide non-graspable {color_cap} Crate (12 cm) using onboard RGB (colors=['{color_low}']) and push it forward >= 0.32 m into the East Zone X in [0.98, 1.70], Y in [-0.38, 0.38] via skill.push_sweep with zero wall contacts."
                ),
                json!([
                    {
                        "name": "crate_moved_forward",
                        "type": "object_moved_by",
                        "object": format!("{color_cap} Crate"),
                        "min_distance_m": 0.32,
                        "min_dx_m": 0.28
                    },
                    {
                        "name": "crate_in_target_zone",
                        "type": "object_in_zone",
                        "object": format!("{color_cap} Crate"),
                        "x_range": [0.98, 1.70],
                        "y_range": [-0.38, 0.38]
                    },
                    { "name": "zero_wall_contacts", "type": "zero_contacts", "allow": [] },
                    { "name": "upright_supported", "type": "wheel_guard_ok" }
                ]),
            )
        }
        ScenarioTemplate::ColorPickToTable => {
            let cube_name = format!("{color_cap} Cube");
            (
                360,
                json!([cube_name]),
                json!([
                    {
                        "id": "wood_table",
                        "name": "Wood Table",
                        "position_m": [0.22, 0.98, 0.0],
                        "dimensions_m": [0.76, 0.50, 0.44],
                        "yaw_deg": 0.0,
                        "movable": false,
                        "friction": 0.9,
                        "color": "#C89B6E"
                    },
                    {
                        "id": "target_cube",
                        "name": format!("{color_cap} Cube"),
                        "position_m": [0.58, 0.14, 0.0],
                        "dimensions_m": [0.04, 0.04, 0.04],
                        "yaw_deg": 0.0,
                        "movable": true,
                        "friction": 0.9,
                        "color": hex
                    }
                ]),
                format!(
                    "Locate the 4 cm {color_cap} Cube via onboard RGB (colors=['{color_low}']), grasp and cradle it via skill.grasp_floor_object, dock to the Wood Table via head-RGB table_edge detection with zero contacts, and place it via skill.cradle_place_on_surface."
                ),
                json!([
                    {
                        "name": "cube_on_wood_table",
                        "type": "object_on_surface",
                        "object": format!("{color_cap} Cube"),
                        "surface": "Wood Table",
                        "min_lift_m": 0.15
                    },
                    { "name": "zero_table_contacts", "type": "zero_contacts", "allow": [] },
                    { "name": "upright_supported", "type": "wheel_guard_ok" }
                ]),
            )
        }
        ScenarioTemplate::HybridSort => {
            let cube_name = format!("{color_cap} Cube");
            (
                600,
                json!([cube_name, "Yellow Crate"]),
                json!([
                    {
                        "id": "wood_table",
                        "name": "Wood Table",
                        "position_m": [0.22, 0.98, 0.0],
                        "dimensions_m": [0.76, 0.50, 0.44],
                        "yaw_deg": 0.0,
                        "movable": false,
                        "friction": 0.9,
                        "color": "#C89B6E"
                    },
                    {
                        "id": "target_cube",
                        "name": format!("{color_cap} Cube"),
                        "position_m": [0.56, 0.20, 0.0],
                        "dimensions_m": [0.04, 0.04, 0.04],
                        "yaw_deg": 0.0,
                        "movable": true,
                        "friction": 0.9,
                        "color": hex
                    },
                    {
                        "id": "yellow_crate",
                        "name": "Yellow Crate",
                        "position_m": [0.72, -0.34, 0.0],
                        "dimensions_m": [0.11, 0.11, 0.10],
                        "yaw_deg": 0.0,
                        "movable": true,
                        "friction": 0.75,
                        "color": "#F5D818"
                    }
                ]),
                format!(
                    "1) Grasp the 4 cm {color_cap} Cube (colors=['{color_low}']) and place it onto the Wood Table with zero contacts.\n2) Push the 11 cm Yellow Crate east >= 0.28 m into X in [0.92, 1.80], Y in [-0.75, 0.20] via skill.push_sweep."
                ),
                json!([
                    {
                        "name": "cube_on_wood_table",
                        "type": "object_on_surface",
                        "object": format!("{color_cap} Cube"),
                        "surface": "Wood Table",
                        "min_lift_m": 0.15
                    },
                    {
                        "name": "yellow_crate_moved",
                        "type": "object_moved_by",
                        "object": "Yellow Crate",
                        "min_distance_m": 0.28,
                        "min_dx_m": 0.25
                    },
                    {
                        "name": "yellow_crate_in_east_zone",
                        "type": "object_in_zone",
                        "object": "Yellow Crate",
                        "x_range": [0.92, 1.80],
                        "y_range": [-0.75, 0.20]
                    },
                    { "name": "zero_table_contacts", "type": "zero_contacts", "allow": [] },
                    { "name": "upright_supported", "type": "wheel_guard_ok" }
                ]),
            )
        }
    };

    let instruction = if req.instruction.trim().is_empty() {
        default_instruction
    } else {
        req.instruction.trim().to_owned()
    };

    let doc = json!({
        "id": id,
        "title": title,
        "max_rounds": 4,
        "timeout_s": timeout_s,
        "robot_start": [0.0, 0.0, 0.0],
        "dynamic_objects": dyn_objs,
        "scene": {
            "gravity_z": -9.81,
            "friction": 0.9,
            "objects": objects
        },
        "instruction": instruction,
        "judge_predicates": predicates
    });

    let dir = scenarios_dir(studio_root);
    fs::create_dir_all(&dir)?;
    let dest = dir.join(format!("{id}.json"));
    let tmp = dir.join(format!(".{id}.json.tmp"));
    fs::write(&tmp, serde_json::to_vec_pretty(&doc).map_err(io::Error::other)?)?;
    fs::rename(&tmp, &dest)?;
    Ok(dest)
}

/// Lightweight zero-dependency HTTP GET `/health` probe against `nano_sim_server`.
pub fn probe_arena_health(arena_url: &str) -> Result<String, String> {
    let stripped = arena_url
        .trim()
        .trim_start_matches("http://")
        .trim_start_matches("https://")
        .trim_end_matches('/');
    let host_port = stripped.split('/').next().unwrap_or("127.0.0.1:8766");
    let addr = host_port
        .to_socket_addrs()
        .map_err(|e| format!("Invalid arena address '{host_port}': {e}"))?
        .next()
        .ok_or_else(|| format!("Cannot resolve '{host_port}'"))?;
    let mut stream = TcpStream::connect_timeout(&addr, Duration::from_millis(450))
        .map_err(|e| format!("Arena offline at {host_port} ({e})"))?;
    let _ = stream.set_read_timeout(Some(Duration::from_millis(600)));
    let _ = stream.set_write_timeout(Some(Duration::from_millis(600)));
    let req = format!("GET /health HTTP/1.1\r\nHost: {host_port}\r\nConnection: close\r\n\r\n");
    stream
        .write_all(req.as_bytes())
        .map_err(|e| format!("Health request failed: {e}"))?;
    let mut raw = String::new();
    let _ = stream.read_to_string(&mut raw);
    let body = raw.split("\r\n\r\n").nth(1).unwrap_or(raw.as_str()).trim();
    let v: Value =
        serde_json::from_str(body).map_err(|_| format!("Non-JSON health response from {host_port}"))?;
    let backend = v["backend"].as_str().unwrap_or("unknown");
    let robot = v["robot"].as_str().unwrap_or("Adora Nano");
    let tick = v["tick"].as_u64().unwrap_or(0);
    Ok(format!("Online · {backend} · {robot} · tick {tick}"))
}

pub fn find_python_bin() -> PathBuf {
    if let Some(p) = std::env::var_os("DOROBOT_DORA_PYTHON").or_else(|| std::env::var_os("DOROBOT_AISLE_PYTHON")) {
        let pb = PathBuf::from(p);
        if pb.is_file() {
            return pb;
        }
    }
    if let Some(home) = std::env::var_os("HOME") {
        for rel in ["miniconda3/bin/python", "anaconda3/bin/python", ".venv/bin/python"] {
            let cand = PathBuf::from(&home).join(rel);
            if cand.is_file() {
                return cand;
            }
        }
    }
    let py = crate::runtime::root().join(".venv-aisle/Scripts/python.exe");
    if py.is_file() { py } else { PathBuf::from("python3") }
}

pub fn find_dora_bin() -> PathBuf {
    if let Some(p) = std::env::var_os("DOROBOT_DORA_BIN") {
        let pb = PathBuf::from(p);
        if pb.is_file() {
            return pb;
        }
    }
    if let Some(home) = std::env::var_os("HOME") {
        let cargo_dora = PathBuf::from(home).join(".cargo/bin/dora");
        if cargo_dora.is_file() {
            return cargo_dora;
        }
    }
    let cli = find_python_bin().with_file_name(if cfg!(windows) { "dora.exe" } else { "dora" });
    if cli.is_file() { cli } else { PathBuf::from("dora") }
}

pub fn find_arena_bin(studio_root: &Path) -> Option<PathBuf> {
    let name = format!("nano_sim_server{}", std::env::consts::EXE_SUFFIX);
    ["app", "target/release", "target/debug"].iter()
        .map(|dir| studio_root.join(dir).join(&name))
        .chain(std::env::current_exe().ok().map(|p| p.with_file_name(&name)))
        .find(|p| p.is_file())
}

fn configure_runner_env(cmd: &mut Command) {
    cmd.env("PYTHONUTF8","1").env("PYTHONUNBUFFERED","1");
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        cmd.creation_flags(0x08000000);
    }
    let mut paths: Vec<PathBuf> = Vec::new();
    if let Some(bin) = find_python_bin().parent().filter(|p| p.is_dir()) {
        paths.push(bin.to_owned());
    }
    if let Some(home) = std::env::var_os("HOME") {
        let h = PathBuf::from(home);
        paths.push(h.join(".local/bin"));
        paths.push(h.join(".cargo/bin"));
        paths.push(h.join("miniconda3/bin"));
    }
    paths.push(PathBuf::from("/opt/homebrew/bin"));
    if let Some(existing) = std::env::var_os("PATH") {
        paths.extend(std::env::split_paths(&existing));
    }
    paths.retain(|p| p.is_dir());
    if let Ok(joined) = std::env::join_paths(paths) {
        cmd.env("PATH", joined);
    }
}

pub fn build_orchestrate_command(
    studio_root: &Path,
    arena_url: &str,
    extra_args: &[&str],
) -> Command {
    let py = find_python_bin();
    let dora = find_dora_bin();
    let script = factory_dir(studio_root).join("orchestrate.py");
    let mut cmd = Command::new(&py);
    configure_runner_env(&mut cmd);
    cmd.current_dir(studio_root)
        .arg(script)
        .arg("--arena")
        .arg(arena_url.trim())
        .arg("--dora-bin")
        .arg(&dora)
        .arg("--python-bin")
        .arg(&py)
        .args(extra_args)
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    cmd
}

pub fn build_start_arena_command(studio_root: &Path, arena_url: &str) -> io::Result<Command> {
    let bin = find_arena_bin(studio_root).ok_or_else(|| {
        io::Error::other(
            "Missing nano_sim_server binary (build with cargo build -p dorobot-nexus-native --release --bin nano_sim_server)",
        )
    })?;
    let bind = arena_url
        .trim()
        .trim_start_matches("http://")
        .trim_start_matches("https://")
        .trim_end_matches('/');
    if !bind.parse::<std::net::SocketAddr>().is_ok_and(|a| a.ip().is_loopback()) {
        return Err(io::Error::other("Start a local arena at 127.0.0.1:8766. Use Check for a remote server."));
    }
    let mut cmd = Command::new(bin);
    configure_runner_env(&mut cmd);
    cmd.current_dir(studio_root)
        .arg("--bind")
        .arg(bind)
        .stdout(Stdio::null())
        .stderr(Stdio::null());
    Ok(cmd)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn custom_scenarios_round_trip_all_templates() {
        let tmp = tempfile::tempdir().unwrap();
        for (idx, tpl) in ScenarioTemplate::ALL.iter().enumerate() {
            let req = NewScenarioRequest {
                id: format!("9{idx}_Test Scenario!"),
                title: format!("Custom {idx}"),
                template: *tpl,
                target_color: "cyan".into(),
                instruction: String::new(),
            };
            let saved = create_custom_scenario(tmp.path(), &req).unwrap();
            assert!(saved.is_file());
        }
        let listed = list_scenarios(tmp.path()).unwrap();
        assert_eq!(listed.len(), 4);
        assert_eq!(listed[0].id, "90_test_scenario");
        assert!(listed[0].object_count >= 2);
        assert!(!listed[0].predicate_names.is_empty());
        assert!(listed[0].frozen.is_none());
    }

    #[test]
    fn frozen_skill_pairs_with_scenario_and_keyframes() {
        let tmp = tempfile::tempdir().unwrap();
        let req = NewScenarioRequest {
            id: "01_demo".into(),
            title: "Demo".into(),
            template: ScenarioTemplate::SlalomInspect,
            target_color: "yellow".into(),
            instruction: "Go".into(),
        };
        create_custom_scenario(tmp.path(), &req).unwrap();
        let sk = skills_dir(tmp.path()).join("01_demo");
        fs::create_dir_all(sk.join("keyframes")).unwrap();
        fs::write(
            sk.join("skill.json"),
            serde_json::to_vec(&json!({
                "id": "01_demo",
                "outer_agent": "codex",
                "passed": true,
                "solved_on_round": 2,
                "ticks": 3000,
                "sim_time_s": 30.0,
                "wall_time_s": 120.5,
                "video_frames": 150,
                "checks": [
                    { "name": "zero_wall_contacts", "type": "zero_contacts", "passed": true, "detail": "0 contacts", "measured": { "forbidden_contacts": {} } },
                    { "name": "upright", "type": "wheel_guard_ok", "passed": true, "detail": "ok", "measured": { "tilt_deg": 0.11 } }
                ]
            }))
            .unwrap(),
        )
        .unwrap();
        fs::write(sk.join("skill_node.py"), "print(\"hi\")\n").unwrap();
        fs::write(sk.join("dataflow.yml"), "nodes: []\n").unwrap();
        fs::write(sk.join("keyframes/start.png"), b"png").unwrap();
        fs::write(sk.join("keyframes/final.png"), b"png").unwrap();
        fs::create_dir_all(videos_dir(tmp.path())).unwrap();
        fs::write(videos_dir(tmp.path()).join("01_demo_2x.mp4"), b"mp4").unwrap();

        let listed = list_scenarios(tmp.path()).unwrap();
        assert_eq!(listed.len(), 1);
        let frozen = listed[0].frozen.as_ref().expect("paired frozen skill");
        assert_eq!(frozen.outer_agent, "codex");
        assert_eq!(frozen.ticks, 3000);
        assert_eq!(frozen.frames.len(), 2);
        assert_eq!(frozen.keyframes.len(), 2);
        assert!(frozen.mp4_path.is_some());
        assert!((frozen.tilt_deg.unwrap() - 0.11).abs() < 1e-6);
        let src = read_skill_source_bundle(frozen);
        assert!(src.contains("dataflow.yml") && src.contains("skill_node.py"));
        assert!(!frozen.local_replay);
        let replay = factory_dir(tmp.path()).join("runs/_replay_01_demo");
        fs::create_dir_all(replay.join("camera")).unwrap();
        fs::write(replay.join("camera/000001.png"), b"png").unwrap();
        fs::write(replay.join("verdict.json"), r#"{"passed":false,"dora_rc":1,"tick":55,"checks":[]}"#).unwrap();
        let trial = load_frozen_skill(tmp.path(),"01_demo").unwrap();
        assert!(trial.local_replay && !trial.passed);
        assert_eq!(trial.ticks,55);
        assert_eq!(trial.frames.len(),1);
        assert!(trial.checks.is_empty());
    }
}
