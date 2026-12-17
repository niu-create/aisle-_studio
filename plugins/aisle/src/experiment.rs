use dorobot_studio_core::{api::aisle::Workbench, runtime, survey::task::BoundTask};
use dorobot_studio_plugin::*;
use serde_json::{json, Value};
use std::{
    fs, io,
    path::{Path, PathBuf},
    process::{Child, Command, Stdio},
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};

mod preview;
mod video;
mod worker;
use preview::LayoutPreview;
use worker::WorkerSelection;

script_mod! {
    use mod.prelude.widgets.*
    use mod.widgets.*
    mod.widgets.ExperimentPaneBase = #(ExperimentPane::register_widget(vm))
    let Line=View{width:Fill height:Fit flow:Right spacing:5 align:Align{y:0.5}}
    let Text=Label{width:Fill max_lines:4}
    let Field=TextInput{width:Fill height:32}
    let Tool=mod.widgets.ux.ToolButton{}
    let RowButton=mod.widgets.ux.ToolButton{
        width:Fill height:36 min_height:36 align:Align{x:0.0 y:0.5}
        padding:Inset{left:10 right:10 top:0 bottom:0}
        draw_bg +:{pixel:fn(){
            let sdf=Sdf2d.viewport(self.pos*self.rect_size)
            sdf.box(0.5,1.0,self.rect_size.x-1.0,self.rect_size.y-2.0,4.0)
            let idle=mix(#x23252A,#xFFFFFF,self.light)
            let sel=mix(#x19334D,#xE8F1FD,self.light)
            let hov=mix(#x2C2F37,#xF2F6FC,self.light)
            let base=mix(idle,sel,self.on)
            let face=mix(base,hov,self.hover*(1.0-self.on))
            let edge=mix(mix(#x363942,#xE2E5EC,self.light),mix(#x0A84FF,#x007AFF,self.light),self.on)
            sdf.fill_keep(face)
            sdf.stroke(edge,1.0)
            return sdf.result
        }}
    }
    mod.widgets.ExperimentPane=set_type_default() do mod.widgets.ExperimentPaneBase{
        width:Fill height:Fill flow:Down spacing:7
        exp_context := Text{}
        Line{exp_configs := AisleChoice{width:Fill} exp_load := Tool{text:"Open configuration"} exp_save := Tool{text:"Save configuration"} exp_start := mod.widgets.ux.PrimaryButton{text:"Start batch"}}
        View{width:Fill height:Fill flow:Right spacing:12
            View{width:Fill height:Fill flow:Down spacing:6
              Line{exp_history_title := Text{text:"Batch history"} exp_preview := Tool{text:"Preview layout"}}
              exp_batch_history := View{width:Fill height:Fill flow:Down spacing:6
                Line{exp_batches := AisleChoice{width:Fill} exp_refresh := Tool{text:"Refresh batches"}}
                exp_summary := Text{text:"No batch selected"}
                View{width:Fill height:Fill flow:Overlay
                    exp_rows := Label{width:Fill max_lines:0 text:"Start a batch to see its repetitions."}
                    exp_row_list_wrap := View{visible:false width:Fill height:Fill
                        exp_row_list := PortalList{width:Fill height:Fill
                            TrialRow := View{width:Fill height:44 flow:Right spacing:8 align:Align{y:0.5} padding:Inset{top:3 bottom:3}
                                row_btn := RowButton{width:Fill text:""}
                                status_chip := mod.widgets.ux.Chip{width:92 draw_bg +:{light:mod.widgets.ux.LIGHT} label +:{draw_text +:{light:mod.widgets.ux.LIGHT}}}
                            }
                        }
                    }
                }
                Line{exp_prev := Tool{text:"Previous" a11y_name:"Previous trial"} exp_next := Tool{text:"Next" a11y_name:"Next trial"} exp_cancel := Tool{text:"Cancel trial"} exp_retry := Tool{text:"Retry" a11y_name:"Retry trial"}}
                exp_detail := Text{}
              }
              exp_preview_panel := View{visible:false width:Fill height:Fill flow:Down spacing:5
                exp_preview_status := Text{}
                exp_preview_image := VideoPlayer{width:Fill height:Fill}
                exp_preview_values := Text{}
                Line{exp_preview_prev := Tool{text:"Previous layout"} exp_preview_next := Tool{text:"Next layout"}}
              }
            }
            exp_form := ScrollYView{width:354 height:Fill flow:Down spacing:7 padding:Inset{bottom:16}
                Label{text:"Run configuration"}
                Line{Label{text:"Name"} exp_name := Field{empty_text:"Experiment name"}}
                Line{Label{text:"Worker"} exp_worker := AisleChoice{width:Fill} exp_check_worker := Tool{text:"Check worker"}}
                exp_worker_info := Text{}
                Line{Label{text:"Repeats"} exp_count := Field{text:"4"} exp_seed_mode := AisleChoice{width:175}}
                Line{Label{text:"Seeds"} exp_seed := Field{text:"42" empty_text:"Base seed or comma-separated seeds"}}
                exp_areas := View{visible:false width:Fill height:Fit flow:Down spacing:5
                    Text{text:"Scene start areas"}
                    Line{exp_area := AisleChoice{width:Fill} exp_area_toggle := Tool{text:"Enable area"}}
                }
                exp_rules := View{visible:false width:Fill height:Fit flow:Down spacing:5
                    Text{text:"Scene experiment ranges"}
                    Line{exp_rule := AisleChoice{width:Fill} exp_rule_toggle := Tool{text:"Enable range"}}
                    exp_rule_info := Text{}
                }
                Line{Label{text:"3D video"} exp_cameras := AisleChoice{width:Fill} exp_video_limit := Field{visible:false width:68 text:"3" empty_text:"N"}}
                exp_video_hint := Text{visible:false text:"Failed trials keep their video and do not count toward N. Later trials still run without video."}
                Line{Text{text:"Recording channels"} exp_inherit := Tool{text:"Use batch defaults"}}
                exp_scope := AisleChoice{width:Fill}
                Line{exp_trace := Tool{text:"Robot trace · off"} exp_history := Tool{text:"Agent history · off"}}
                Text{text:"Custom feature and runtime binding"}
                exp_features := AisleChoice{width:Fill}
                Line{Label{text:"Name"} exp_feature := Field{empty_text:"Parameter name"}}
                Line{exp_type := AisleChoice{width:Fill} exp_units := Field{empty_text:"Units"}}
                exp_binding := AisleChoice{width:Fill}
                Line{exp_a := AisleChoice{width:Fill} exp_b := AisleChoice{width:Fill}}
                Line{exp_axis := AisleChoice{width:90} exp_default := Field{empty_text:"Default"}}
                Line{exp_low := Field{empty_text:"Minimum"} exp_high := Field{empty_text:"Maximum"}}
                exp_choices := Field{empty_text:"Allowed enum values, comma separated"}
                Line{exp_feature_save := Tool{text:"Apply feature"} exp_feature_delete := Tool{text:"Remove feature"}}
            }
        }
        exp_feedback := Text{}
    }
}
#[derive(Script, ScriptHook, Widget)]
pub struct ExperimentPane {
    #[deref]
    view: View,
    #[rust]
    loaded: bool,
    #[rust]
    controller: Option<PathBuf>,
    #[rust]
    controller_sha: String,
    #[rust]
    task: Option<BoundTask>,
    #[rust]
    config: Value,
    #[rust]
    configs: Vec<PathBuf>,
    #[rust]
    batches: Vec<PathBuf>,
    #[rust]
    batch: Option<PathBuf>,
    #[rust]
    job: Value,
    #[rust]
    selected: usize,
    #[rust]
    last: Option<Instant>,
    #[rust]
    children: Vec<Child>,
    #[rust]
    preview: LayoutPreview,
    #[rust]
    workers: WorkerSelection,
    #[rust]
    robot_name: String,
    #[rust]
    robot_urdf: Option<PathBuf>,
    #[rust]
    compliant: bool,
}
fn root() -> PathBuf {
    runtime::user_data().join("aisle")
}
fn json_file(p: &Path) -> io::Result<Value> {
    serde_json::from_slice(&fs::read(p)?).map_err(io::Error::other)
}
fn names(values: &[&str]) -> Vec<String> {
    values.iter().map(|s| s.to_string()).collect()
}
fn placement_labels(placements: &Value) -> Vec<String> {
    let mut values = Vec::new();
    for placement in placements.as_object().into_iter().flatten().map(|(_, v)| v) {
        let pos = &placement["position_m"];
        let coords: Vec<_> = (0..3)
            .filter_map(|i| pos[i].as_f64().map(|n| format!("{n:.3}")))
            .collect();
        let support = placement["support"]["surface"].as_str().unwrap_or("floor");
        values.push(format!(
            "{} on {support} · ({}) m",
            placement["name"].as_str().unwrap_or("Object"),
            coords.join(", ")
        ));
    }
    values
}
fn repetition_seed(cfg: &Value, index: usize) -> u64 {
    let mode = cfg["seed_mode"].as_str().unwrap_or("sequence");
    let base = cfg["base_seed"].as_u64().unwrap_or(42);
    match mode {
        "explicit" => cfg["seeds"]
            .as_array()
            .and_then(|arr| arr.get(index))
            .and_then(Value::as_u64)
            .unwrap_or(base + index as u64),
        "identical" => base,
        _ => base + index as u64,
    }
}

/// The scene task a prepared controller is bound to: the copy stored beside the controller, or the
/// task revision its `bound_task_sha256` names. An error when it names a task that is gone.
fn bound_task_source(controller: &Path) -> Result<Option<PathBuf>, String> {
    let beside = controller.with_file_name("bound-task.json");
    if beside.is_file() {
        return Ok(Some(beside));
    }
    match json_file(controller).unwrap_or_default()["bound_task_sha256"].as_str() {
        Some(sha) => dorobot_studio_core::api::aisle::bound_task_file(&root(), sha)
            .map(Some)
            .ok_or_else(|| MISSING_TASK.to_owned()),
        None => Ok(None),
    }
}
const MISSING_TASK: &str = "The scene task this controller was prepared for is missing or was changed. Prepare a new controller in Task.";

/// One sampled feature as the trial detail shows it. A value the native simulation has no model
/// for is marked, so the list does not read as if it had been applied.
fn sampled_label(name: &str, sample: &Value) -> String {
    let value = sample["value"]
        .as_f64()
        .map(|n| format!("{n:.4}"))
        .unwrap_or_else(|| sample["value"].to_string());
    let text = format!("{name} {value} {}", sample["unit"].as_str().unwrap_or(""));
    if sample["applied"] == false {
        format!("{} ({})", text.trim_end(), dorobot_studio_core::i18n::tr("recorded, not simulated"))
    } else {
        text
    }
}

/// What a finished native trial leaves in its batch row for Evidence: the measured outcome and
/// which optional recordings exist.
fn native_trial_record(row: &mut Value, trial: &Path, finished: bool) {
    let result = json_file(&trial.join("result.json")).ok().filter(|_| finished);
    row["video_frames"] = json!(video::recorded_frames(trial, result.as_ref(), row["record_video"] == true));
    if let Some(result) = &result {
        row["outcome"] = json!({
            "passed": result["task_success"] == true,
            "physics_ticks": result["steps"],
        });
    } else if let Some(fields) = row.as_object_mut() {
        fields.remove("outcome");
    }
    for (key, name) in [("robot_trace", "robot-trace.jsonl"), ("agent_history", "agent-history.jsonl")] {
        let requested = row["recording"][key] == true;
        let present = trial.join(name).is_file();
        let status = match (requested, present) {
            (false, _) => "disabled",
            (true, false) => "missing",
            (true, true) => "complete",
        };
        row["channels"][key] = json!({"requested": requested, "present": present, "status": status});
    }
}

/// Native batches whose queued trials a thread of this process is simulating. One thread per
/// batch: a second one would simulate the same queued trial at the same time.
static SUPERVISED: std::sync::Mutex<Vec<PathBuf>> = std::sync::Mutex::new(Vec::new());

fn atomic_write_batch(path: &Path, doc: &Value) -> Result<(), String> {
    let tmp = path.with_extension("json.tmp");
    let bytes = serde_json::to_vec_pretty(doc).map_err(|e| e.to_string())?;
    fs::write(&tmp, bytes).map_err(|e| e.to_string())?;
    fs::rename(&tmp, path).map_err(|e| e.to_string())
}

const MODES: [&str; 3] = ["sequence", "explicit", "identical"];
const TYPES: [&str; 4] = ["number", "integer", "boolean", "enum"];
const BINDINGS: [&str; 5] = [
    "spacing",
    "position",
    "yaw",
    "friction",
    "ambient",
];

impl ExperimentPane {
    fn note(&self, cx: &mut Cx, s: &str) {
        self.view.label(cx, ids!(exp_feedback)).set_text(cx, s);
    }
    fn field(&self, cx: &Cx, id: &[LiveId]) -> String {
        self.view.text_input(cx, id).text().trim().into()
    }
    fn set(&self, cx: &mut Cx, id: &[LiveId], v: &str) {
        self.view.text_input(cx, id).set_text(cx, v);
    }
    fn sel(&self, cx: &Cx, id: &[LiveId]) -> usize {
        self.view.drop_down(cx, id).selected_item()
    }
    fn toggle_scene_option(&mut self, cx: &mut Cx, setting: &str, choice: Value) {
        let mut active = self.config[setting].as_array().cloned().unwrap_or_default();
        if let Some(index) = active.iter().position(|v| v == &choice) {
            active.remove(index);
        } else {
            active.push(choice);
        }
        self.config[setting] = Value::Array(active);
        self.close_preview(cx);
    }
    fn initialize(&mut self, cx: &mut Cx) {
        if self.loaded {
            return;
        }
        self.loaded = true;
        if let Err(error) = self.load_workers(cx) {
            self.note(cx, &error);
        }
        self.config = json!({"name":"Experiment batch","repeat_count":4,"base_seed":42,"seed_mode":"sequence","parameters":[],"recording":{"robot_trace":false,"agent_history":false},"overrides":{},"record_cameras":true});
        for (id, labels) in [
            (
                ids!(exp_seed_mode) as &[LiveId],
                names(&["Sequential seeds", "Explicit seed list", "Identical inputs"]),
            ),
            (ids!(exp_type), names(&TYPES)),
            (
                ids!(exp_binding),
                names(&[
                    "Pair spacing",
                    "Object position",
                    "Object yaw",
                    "Object friction",
                    "Ambient light",
                ]),
            ),
            (ids!(exp_axis), names(&["X", "Y", "Z"])),
        ] {
            self.view.drop_down(cx, id).set_labels(cx, labels);
        }
        self.form(cx);
        if let Err(e) = self.archives(cx) {
            self.note(cx, &e.to_string());
        } else {
            for folder in self.batches.clone() {
                if let Err(error) = self.resume_unfinished(&folder) {
                    self.note(cx, &error);
                }
            }
        }
    }
    fn resume_unfinished(&mut self, folder: &Path) -> Result<(), String> {
        let job = json_file(&folder.join("batch.json")).map_err(|e| e.to_string())?;
        let rows = job["repetitions"]
            .as_array()
            .ok_or("Missing batch repetitions")?;
        let pending = rows
            .iter()
            .any(|r| matches!(r["status"].as_str(), Some("planned" | "running")));
        let retry_pending = fs::read_dir(folder.join("requests"))
            .map_err(|e| e.to_string())?
            .filter_map(Result::ok)
            .map(|e| e.path())
            .filter(|p| p.extension().is_some_and(|ext| ext == "retry"))
            .any(|p| {
                !rows
                    .iter()
                    .any(|row| row["run_id"].as_str() == p.file_stem().and_then(|id| id.to_str()))
            });
        if pending || retry_pending {
            self.supervise(folder)?;
        }
        Ok(())
    }
    fn context(&mut self, cx: &mut Cx, w: &Workbench) {
        let opening = !self.loaded;
        self.robot_name = w.robot.name().to_owned();
        self.robot_urdf = Some(w.robot.model());
        self.compliant = w.compliant;
        self.initialize(cx);
        if self.controller != w.prepared
            || self.controller_sha != w.prepared_digest().unwrap_or_default()
        {
            self.close_preview(cx);
            self.controller = w.prepared.clone();
            self.controller_sha = w.prepared_digest().unwrap_or_default().to_string();
            self.task = self
                .controller
                .as_ref()
                .and_then(|p| bound_task_source(p).ok().flatten())
                .and_then(|p| fs::read(p).ok())
                .and_then(|d| serde_json::from_slice(&d).ok());
            if let Some(config) = self.config.as_object_mut() {
                config.remove("active_start_areas");
                config.remove("active_scene_rules");
            }
            self.area_choices(cx);
            self.rule_choices(cx);
            let rows = self
                .task
                .as_ref()
                .map(|t| {
                    t.scene
                        .instances
                        .iter()
                        .map(|i| i.name.clone())
                        .collect::<Vec<_>>()
                })
                .unwrap_or_default();
            for id in [ids!(exp_a) as &[LiveId], ids!(exp_b)] {
                self.view.drop_down(cx, id).set_labels(cx, rows.clone());
            }
        }
        if opening && !self.controller_sha.is_empty() {
            if let Some((i, cfg)) = self
                .configs
                .iter()
                .enumerate()
                .rev()
                .filter_map(|(i, p)| json_file(p).ok().map(|v| (i, v)))
                .find(|(_, v)| {
                    v["controller_sha256"].as_str() == Some(self.controller_sha.as_str())
                })
            {
                self.config = cfg;
                self.form(cx);
                self.view
                    .drop_down(cx, ids!(exp_configs))
                    .set_selected_item(cx, i);
            }
        }
        self.update_worker(cx);
        let text = if let Some(t) = &self.task {
            // A native controller is a joint plan: name its target, as for an unbound controller.
            let ctrl = self.controller.as_ref().and_then(|p| json_file(p).ok()).unwrap_or_default();
            let target = match (ctrl["joint"].as_str(), ctrl["delta_rad"].as_f64()) {
                (Some(joint), Some(delta)) => format!("{joint} ({delta:+.2} rad)   /   "),
                _ => String::new(),
            };
            format!(
                "{} · scene v{}   /   {}   /   {target}{}   /   controller {}   /   {}",
                t.scene.name,
                t.scene.revision,
                t.robot,
                t.instruction,
                self.controller_sha.get(..10).unwrap_or(""),
                self.worker_alias()
            )
        } else if let Some(ctrl_path) = &self.controller {
            let ctrl = json_file(ctrl_path).unwrap_or_default();
            let robot = ctrl["robot"].as_str().unwrap_or(self.robot_name.as_str());
            let joint = ctrl["joint"].as_str().unwrap_or("left_j2_pitch");
            let delta = ctrl["delta_rad"].as_f64().unwrap_or(0.1);
            format!(
                "Active workspace   /   {robot}   /   {joint} ({delta:+.2} rad)   /   controller {}   /   {}",
                self.controller_sha.get(..10).unwrap_or(""),
                self.worker_alias()
            )
        } else {
            "Prepare a controller in Task first".into()
        };
        let has_runnable = self.task.is_some() || self.controller.is_some();
        self.view.label(cx, ids!(exp_context)).set_text(cx, &text);
        dorobot_studio_core::ui::frame::set_button_enabled(
            cx,
            &self.view.widget(cx, ids!(exp_start)),
            has_runnable && self.workers.ready && self.workers.start.is_none(),
        );
        dorobot_studio_core::ui::frame::set_button_enabled(
            cx,
            &self.view.widget(cx, ids!(exp_preview)),
            has_runnable,
        );
        let rep_count = self.job["repetitions"].as_array().map_or(0, Vec::len);
        let has_reps = rep_count > 0;
        let active_rep = self.job["repetitions"]
            .get(self.selected)
            .and_then(|r| r["status"].as_str())
            .is_some_and(|s| matches!(s, "planned" | "running"));
        for (id, on) in [
            (ids!(exp_prev) as &[LiveId], rep_count > 1),
            (ids!(exp_next), rep_count > 1),
            (ids!(exp_cancel), has_reps && active_rep),
            (ids!(exp_retry), has_reps && !active_rep),
        ] {
            dorobot_studio_core::ui::frame::set_button_enabled(cx, &self.view.widget(cx, id), on);
        }
        self.poll_preview(cx);
        self.children
            .retain_mut(|p| p.try_wait().ok().flatten().is_none());
        if self
            .last
            .is_none_or(|v| v.elapsed() > Duration::from_millis(500))
        {
            self.last = Some(Instant::now());
            self.poll(cx);
        }
    }
    fn form(&self, cx: &mut Cx) {
        let cfg = &self.config;
        self.show_worker_choice(cx);
        self.set(cx, ids!(exp_name), cfg["name"].as_str().unwrap_or(""));
        self.set(cx, ids!(exp_count), &cfg["repeat_count"].to_string());
        let mode = MODES
            .iter()
            .position(|m| Some(*m) == cfg["seed_mode"].as_str())
            .unwrap_or(0);
        self.view
            .drop_down(cx, ids!(exp_seed_mode))
            .set_selected_item(cx, mode);
        let seed = if mode == 1 {
            cfg["seeds"]
                .as_array()
                .into_iter()
                .flatten()
                .map(Value::to_string)
                .collect::<Vec<_>>()
                .join(", ")
        } else {
            cfg["base_seed"].to_string()
        };
        self.set(cx, ids!(exp_seed), &seed);
        let (choice, limit) = video::form(cfg);
        let videos = self.view.drop_down(cx, ids!(exp_cameras));
        videos.set_labels(cx, dorobot_studio_core::i18n::tr_list(&video::CHOICES));
        videos.set_selected_item(cx, choice);
        self.set(cx, ids!(exp_video_limit), &limit.to_string());
        self.show_video_limit(cx, choice);
        self.scopes(cx);
        self.channels(cx);
        self.feature_names(cx);
        self.area_choices(cx);
        self.rule_choices(cx);
    }
    fn rule_choices(&self, cx: &mut Cx) {
        let rules = self
            .task
            .as_ref()
            .map(|t| t.scene.rules.as_slice())
            .unwrap_or_default();
        self.view
            .widget(cx, ids!(exp_rules))
            .set_visible(cx, !rules.is_empty());
        let choices = self.view.drop_down(cx, ids!(exp_rule));
        choices.set_labels(cx, rules.iter().map(|r| r.name.clone()).collect());
        if choices.selected_item() >= rules.len() {
            choices.set_selected_item(cx, 0);
        }
        self.rule_button(cx);
    }
    fn rule_button(&self, cx: &mut Cx) {
        let Some(task) = &self.task else {
            return;
        };
        let Some(rule) = task.scene.rules.get(self.sel(cx, ids!(exp_rule))) else {
            return;
        };
        let enabled = self.config["active_scene_rules"]
            .as_array()
            .is_some_and(|rules| rules.iter().any(|n| n.as_str() == Some(&rule.name)));
        self.view.button(cx, ids!(exp_rule_toggle)).set_text(
            cx,
            if enabled {
                "Disable range"
            } else {
                "Enable range"
            },
        );
        let target = rule
            .instance
            .as_ref()
            .and_then(|id| task.scene.instances.iter().find(|i| &i.id == id))
            .map_or("Room", |i| &i.name);
        self.view.label(cx, ids!(exp_rule_info)).set_text(
            cx,
            &format!(
                "{} · {} · {} to {}",
                target,
                rule.property.label(),
                rule.range[0],
                rule.range[1]
            ),
        );
    }
    fn area_instances(
        &self,
    ) -> impl Iterator<Item = &dorobot_studio_core::survey::scene::Instance> {
        self.task
            .iter()
            .flat_map(|t| t.scene.instances.iter())
            .filter(|i| i.start_area.is_some())
    }
    fn area_choices(&self, cx: &mut Cx) {
        let names = self
            .area_instances()
            .map(|i| i.name.clone())
            .collect::<Vec<_>>();
        self.view
            .widget(cx, ids!(exp_areas))
            .set_visible(cx, !names.is_empty());
        self.view
            .drop_down(cx, ids!(exp_area))
            .set_labels(cx, names);
        self.area_button(cx);
    }
    fn area_button(&self, cx: &mut Cx) {
        let choice = self.area_instances().nth(self.sel(cx, ids!(exp_area)));
        let active = choice.is_some_and(|i| {
            self.config["active_start_areas"]
                .as_array()
                .is_some_and(|v| v.iter().any(|id| id.as_str() == Some(&i.id)))
        });
        self.view.button(cx, ids!(exp_area_toggle)).set_text(
            cx,
            if active {
                "Disable area"
            } else {
                "Enable area"
            },
        );
    }
    fn scopes(&self, cx: &mut Cx) {
        let count = self
            .field(cx, ids!(exp_count))
            .parse::<usize>()
            .unwrap_or(0)
            .min(10000);
        self.view.drop_down(cx, ids!(exp_scope)).set_labels(
            cx,
            std::iter::once("Batch defaults".into())
                .chain((1..=count).map(|i| format!("Repetition {i}")))
                .collect(),
        );
    }
    fn channels(&self, cx: &mut Cx) {
        let i = self.sel(cx, ids!(exp_scope)).to_string();
        for (key, id, label) in [
            ("robot_trace", ids!(exp_trace) as &[LiveId], "Robot trace"),
            ("agent_history", ids!(exp_history), "Agent history"),
        ] {
            let v = self.config["overrides"][&i][key]
                .as_bool()
                .or_else(|| self.config["recording"][key].as_bool())
                .unwrap_or(false);
            self.view
                .button(cx, id)
                .set_text(cx, &format!("{label} · {}", if v { "on" } else { "off" }));
        }
    }
    fn show_video_limit(&self, cx: &mut Cx, choice: usize) {
        self.view.widget(cx, ids!(exp_video_limit)).set_visible(cx, matches!(choice, video::FIRST | video::SUCCESS));
        self.view.widget(cx, ids!(exp_video_hint)).set_visible(cx, choice == video::SUCCESS);
    }
    fn feature_names(&self, cx: &mut Cx) {
        let items = std::iter::once("New feature".to_string())
            .chain(
                self.config["parameters"]
                    .as_array()
                    .into_iter()
                    .flatten()
                    .filter_map(|v| v["name"].as_str().map(String::from)),
            )
            .collect();
        self.view
            .drop_down(cx, ids!(exp_features))
            .set_labels(cx, items);
    }
    fn config_input(&self, cx: &Cx) -> Result<Value, String> {
        let mut cfg = self.config.clone();
        let name = self.field(cx, ids!(exp_name));
        if name.is_empty() {
            return Err("Name the experiment".into());
        }
        cfg["name"] = name.into();
        let count = self
            .field(cx, ids!(exp_count))
            .parse::<u64>()
            .ok()
            .filter(|n| (1..=10000).contains(n))
            .ok_or("Enter 1–10000 repetitions")?;
        cfg["repeat_count"] = count.into();
        video::configure(&mut cfg, self.sel(cx, ids!(exp_cameras)), &self.field(cx, ids!(exp_video_limit)))?;
        let mode = MODES[self.sel(cx, ids!(exp_seed_mode))];
        cfg["seed_mode"] = mode.into();
        let raw = self.field(cx, ids!(exp_seed));
        if mode == "explicit" {
            let seeds = raw
                .split([',', ' '])
                .filter(|v| !v.is_empty())
                .map(str::parse::<u32>)
                .collect::<Result<Vec<_>, _>>()
                .map_err(|_| "Enter unsigned 32-bit seeds")?;
            if seeds.len() != count as usize {
                return Err("Enter one seed per repetition".into());
            }
            cfg["seeds"] = json!(seeds);
        } else {
            cfg["base_seed"] = raw
                .parse::<u32>()
                .map_err(|_| "Enter an unsigned 32-bit base seed")?
                .into();
        }
        Ok(cfg)
    }
    fn archives(&mut self, cx: &mut Cx) -> io::Result<()> {
        let store = root();
        let files = |path: PathBuf| -> io::Result<Vec<PathBuf>> {
            if !path.exists() {
                return Ok(vec![]);
            }
            let mut list = fs::read_dir(path)?
                .map(|r| r.map(|e| e.path()))
                .collect::<Result<Vec<_>, _>>()?;
            list.sort();
            Ok(list)
        };
        self.configs = files(store.join("experiment-configs"))?
            .into_iter()
            .filter(|p| p.extension().is_some_and(|x| x == "json"))
            .collect();
        let configs_dd = self.view.drop_down(cx, ids!(exp_configs));
        if self.configs.is_empty() {
            configs_dd.set_labels(cx, vec!["No saved configurations".into()]);
            configs_dd.set_selected_item(cx, 0);
            configs_dd.set_disabled(cx, true);
        } else {
            configs_dd.set_labels(
                cx,
                self.configs
                    .iter()
                    .map(|p| {
                        json_file(p)
                            .ok()
                            .and_then(|v| v["name"].as_str().map(String::from))
                            .unwrap_or_else(|| "Unavailable configuration".into())
                    })
                    .collect(),
            );
            configs_dd.set_disabled(cx, false);
        }
        self.batches = files(store.join("experiments"))?
            .into_iter()
            .filter(|p| p.join("batch.json").is_file())
            .collect();
        self.batches.sort_by_cached_key(|p| {
            json_file(&p.join("batch.json"))
                .ok()
                .and_then(|v| v["created"].as_str().map(String::from))
                .unwrap_or_default()
        });
        let batches_dd = self.view.drop_down(cx, ids!(exp_batches));
        if self.batches.is_empty() {
            batches_dd.set_labels(cx, vec!["No batches yet".into()]);
            batches_dd.set_selected_item(cx, 0);
            batches_dd.set_disabled(cx, true);
        } else {
            batches_dd.set_labels(
                cx,
                self.batches
                    .iter()
                    .map(|p| {
                        json_file(&p.join("batch.json"))
                            .ok()
                            .map(|v| {
                                format!(
                                    "{} · {}",
                                    v["configuration"]["name"].as_str().unwrap_or("Batch"),
                                    v["created"].as_str().unwrap_or("").get(..19).unwrap_or("")
                                )
                            })
                            .unwrap_or_else(|| "Unavailable batch".into())
                    })
                    .collect(),
            );
            batches_dd.set_disabled(cx, false);
        }
        if self.batch.is_none() {
            self.batch = self.batches.last().cloned();
        }
        if let Some(i) = self
            .batches
            .iter()
            .position(|p| Some(p) == self.batch.as_ref())
        {
            self.view
                .drop_down(cx, ids!(exp_batches))
                .set_selected_item(cx, i);
        }
        self.poll(cx);
        Ok(())
    }
    fn poll(&mut self, cx: &mut Cx) {
        let Some(p) = &self.batch else { return };
        match json_file(&p.join("batch.json")) {
            Ok(v) if v != self.job => {
                self.job = v;
                self.rows(cx);
            }
            Err(e) => self.note(cx, &e.to_string()),
            _ => {}
        }
    }
    fn rows(&mut self, cx: &mut Cx) {
        let rows = self.job["repetitions"].as_array().map(Vec::as_slice).unwrap_or_default();
        self.view
            .widget(cx, ids!(exp_row_list_wrap))
            .set_visible(cx, !rows.is_empty());
        self.view
            .widget(cx, ids!(exp_rows))
            .set_visible(cx, rows.is_empty());
        if rows.is_empty() {
            self.view
                .label(cx, ids!(exp_rows))
                .set_text(cx, "Start a batch to see its repetitions.");
            return;
        }
        self.selected = self.selected.min(rows.len().saturating_sub(1));
        let Some(selected) = rows.get(self.selected) else {
            return;
        };
        let s = |r: &Value, key: &str| {
            if r["recording"][key] == true {
                "on"
            } else {
                "off"
            }
        };
        self.view.label(cx, ids!(exp_summary)).set_text(
            cx,
            &format!(
                "{}   ·   {} repetitions{}",
                self.job["configuration"]["name"].as_str().unwrap_or(""),
                rows.len(),
                video::progress(&self.job)
            ),
        );
        let lines = rows
            .iter()
            .enumerate()
            .map(|(i, r)| {
                format!(
                    "{}  {:>2}     Seed {}     {}     Trace {}    History {}",
                    if i == self.selected { "›" } else { " " },
                    r["repetition"],
                    r["seed"],
                    r["status"].as_str().unwrap_or(""),
                    s(r, "robot_trace"),
                    s(r, "agent_history")
                )
            })
            .collect::<Vec<_>>();
        self.view
            .label(cx, ids!(exp_rows))
            .set_text(cx, &lines.join("\n"));
        self.view.redraw(cx);
        let sampled = selected["sampled_values"]
            .as_object()
            .into_iter()
            .flatten()
            .map(|(k, v)| sampled_label(k, v))
            .chain(placement_labels(&selected["placements"]))
            .collect::<Vec<_>>()
            .join(" · ");
        self.view.label(cx, ids!(exp_detail)).set_text(
            cx,
            &format!(
                "Trial {} · {} · {}\n{sampled}\n{}",
                selected["run_id"].as_str().unwrap_or(""),
                selected["status"].as_str().unwrap_or(""),
                self.job["configuration"]["worker"]
                    .as_str()
                    .unwrap_or("local"),
                selected["reason"].as_str().unwrap_or("")
            ),
        );
        let active = matches!(selected["status"].as_str(), Some("planned" | "running"));
        self.view
            .button(cx, ids!(exp_cancel))
            .set_enabled(cx, active);
        self.view
            .button(cx, ids!(exp_retry))
            .set_enabled(cx, !active);
    }
    fn load_feature(&self, cx: &mut Cx, index: usize) {
        let p = index
            .checked_sub(1)
            .and_then(|i| self.config["parameters"].get(i))
            .unwrap_or(&Value::Null);
        let scalar = |v: &Value| {
            v.as_str().map(String::from).unwrap_or_else(|| {
                if v.is_null() {
                    String::new()
                } else {
                    v.to_string()
                }
            })
        };
        for (id, text) in [
            (ids!(exp_feature) as &[LiveId], scalar(&p["name"])),
            (ids!(exp_units), scalar(&p["unit"])),
            (ids!(exp_default), scalar(&p["default"])),
            (ids!(exp_low), scalar(&p["range"][0])),
            (ids!(exp_high), scalar(&p["range"][1])),
            (
                ids!(exp_choices),
                p["allowed_values"]
                    .as_array()
                    .into_iter()
                    .flatten()
                    .filter_map(Value::as_str)
                    .collect::<Vec<_>>()
                    .join(", "),
            ),
        ] {
            self.set(cx, id, &text);
        }
        let binding = &p["binding"];
        for (id, i) in [
            (
                ids!(exp_type) as &[LiveId],
                TYPES.iter().position(|v| Some(*v) == p["type"].as_str()),
            ),
            (
                ids!(exp_binding),
                BINDINGS
                    .iter()
                    .position(|v| Some(*v) == binding["kind"].as_str()),
            ),
            (
                ids!(exp_axis),
                ["x", "y", "z"]
                    .iter()
                    .position(|v| Some(*v) == binding["axis"].as_str()),
            ),
        ] {
            self.view
                .drop_down(cx, id)
                .set_selected_item(cx, i.unwrap_or(0));
        }
        if let Some(t) = &self.task {
            for (id, value) in [
                (
                    ids!(exp_a) as &[LiveId],
                    binding["instance"]
                        .as_str()
                        .or(binding["instances"][0].as_str()),
                ),
                (ids!(exp_b), binding["instances"][1].as_str()),
            ] {
                let i = t
                    .scene
                    .instances
                    .iter()
                    .position(|obj| Some(obj.id.as_str()) == value)
                    .unwrap_or(0);
                self.view.drop_down(cx, id).set_selected_item(cx, i);
            }
        }
    }
    fn feature(&self, cx: &Cx) -> Result<Value, String> {
        let name = self.field(cx, ids!(exp_feature));
        if name.is_empty() {
            return Err("Name the custom feature".into());
        }
        let kind = TYPES[self.sel(cx, ids!(exp_type))];
        let convert = |text: String| -> Result<Value, String> {
            match kind {
                "number" => text
                    .parse::<f64>()
                    .ok()
                    .filter(|v| v.is_finite())
                    .map(Value::from)
                    .ok_or("Enter a finite number".into()),
                "integer" => text
                    .parse::<i64>()
                    .map(Value::from)
                    .map_err(|_| "Enter an integer".into()),
                "boolean" => text
                    .parse::<bool>()
                    .map(Value::from)
                    .map_err(|_| "Use true or false".into()),
                _ => Ok(text.into()),
            }
        };
        let binding = BINDINGS
            .get(self.sel(cx, ids!(exp_binding)))
            .copied()
            .unwrap_or("spacing");
        let target = |id: &[LiveId]| {
            self.task
                .as_ref()
                .and_then(|t| t.scene.instances.get(self.sel(cx, id)))
                .map(|o| o.id.clone())
                .ok_or("Choose a scene instance")
        };
        let axis = ["x", "y", "z"][self.sel(cx, ids!(exp_axis))];
        let binds = match binding {
            "spacing" => {
                json!({"kind":binding,"axis":axis,"instances":[target(ids!(exp_a))?,target(ids!(exp_b))?]})
            }
            "position" | "yaw" | "friction" => {
                json!({"kind":binding,"axis":axis,"instance":target(ids!(exp_a))?})
            }
            _ => json!({"kind":binding}),
        };
        let mut p = json!({"name":name,"type":kind,"unit":self.field(cx,ids!(exp_units)),"default":convert(self.field(cx,ids!(exp_default)))?,"binding":binds});
        let low = self.field(cx, ids!(exp_low));
        let high = self.field(cx, ids!(exp_high));
        if matches!(kind, "number" | "integer") && (!low.is_empty() || !high.is_empty()) {
            p["range"] = json!([convert(low)?, convert(high)?]);
        }
        if kind == "enum" {
            p["allowed_values"] = json!(self
                .field(cx, ids!(exp_choices))
                .split(',')
                .map(str::trim)
                .filter(|s| !s.is_empty())
                .collect::<Vec<_>>());
        }
        Ok(p)
    }
    fn save_config(&mut self, cx: &mut Cx) -> Result<PathBuf, String> {
        self.config = self.config_input(cx)?;
        if self.worker_alias() != "local" {
            if !self.workers.ready {
                return Err("Check the selected worker before saving this configuration".into());
            }
            self.config["worker_id"] = self.workers.identity.clone().into();
        }
        let mut cfg = self.config.clone();
        if let Some(task) = &self.task {
            cfg["scene"] = json!({"id":task.scene.id,"revision":task.scene.revision});
        }
        cfg["controller_sha256"] = self.controller_sha.clone().into();
        if let Some((index, path)) = self
            .configs
            .iter()
            .enumerate()
            .find(|(_, path)| json_file(path).is_ok_and(|old| old == cfg))
        {
            self.view
                .drop_down(cx, ids!(exp_configs))
                .set_selected_item(cx, index);
            return Ok(path.clone());
        }
        let dir = root().join("experiment-configs");
        fs::create_dir_all(&dir).map_err(|e| e.to_string())?;
        let tick = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_err(|e| e.to_string())?
            .as_nanos();
        let p = dir.join(format!("{tick}.json"));
        fs::write(
            &p,
            serde_json::to_vec_pretty(&cfg).map_err(|e| e.to_string())?,
        )
        .map_err(|e| e.to_string())?;
        self.archives(cx).map_err(|e| e.to_string())?;
        self.view
            .drop_down(cx, ids!(exp_configs))
            .set_selected_item(cx, self.configs.len().saturating_sub(1));
        Ok(p)
    }
    pub(super) fn use_native(&self) -> bool {
        std::env::var_os("DOROBOT_USE_PYTHON_WORKER").is_none() && self.worker_alias() == "local"
    }
    fn command(&self) -> Result<Command, String> {
        let repo = runtime::root();
        let mut cmd =
            dorobot_studio_core::api::aisle::python_command(&repo).map_err(|e| e.to_string())?;
        cmd.arg(repo.join("tools/aisle_workbench/experiment_job.py"))
            .stdin(Stdio::null());
        Ok(cmd)
    }
    fn output(&self, cmd: &mut Command) -> Result<String, String> {
        let p = cmd.output().map_err(|e| e.to_string())?;
        if !p.status.success() {
            let msg = String::from_utf8_lossy(&p.stderr);
            return Err(msg
                .lines()
                .last()
                .unwrap_or("Experiment command failed")
                .into());
        }
        Ok(String::from_utf8_lossy(&p.stdout).trim().into())
    }
    fn supervise(&mut self, folder: &Path) -> Result<(), String> {
        if self.use_native() {
            let batch_dir = folder.to_path_buf();
            let fallback_robot = if self.robot_name.is_empty() {
                "Nano".to_owned()
            } else {
                self.robot_name.clone()
            };
            let fallback_urdf = self
                .robot_urdf
                .clone()
                .unwrap_or_else(|| dorobot_studio_core::api::aisle::Robot::Nano.model());
            let fallback_fixture = if self.compliant {
                "compliant".to_owned()
            } else {
                "standard".to_owned()
            };
            {
                let mut active = SUPERVISED.lock().unwrap_or_else(|e| e.into_inner());
                if active.contains(&batch_dir) {
                    // The thread already simulating this batch takes the newly queued trial.
                    return Ok(());
                }
                active.push(batch_dir.clone());
            }
            let registered = batch_dir.clone();
            std::thread::Builder::new()
                .name("aisle-native-batch".into())
                .spawn(move || {
                    let batch_file = batch_dir.join("batch.json");
                    // Outer loop: until nothing is queued any more. Inner loop: one trial a turn.
                    loop {
                    loop {
                        let Ok(mut doc) = json_file(&batch_file) else {
                            break;
                        };
                        let next_idx = doc["repetitions"].as_array().and_then(|rows| {
                            rows.iter()
                                .position(|r| r["status"].as_str() == Some("planned"))
                        });
                        let Some(idx) = next_idx else {
                            break;
                        };
                        let run_id = doc["repetitions"][idx]["run_id"]
                            .as_str()
                            .unwrap_or("rep-1")
                            .to_owned();
                        let cancel_path = batch_dir.join("requests").join(format!("{run_id}.cancel"));
                        if cancel_path.exists() {
                            doc["repetitions"][idx]["status"] = json!("cancelled");
                            doc["repetitions"][idx]["reason"] = json!("Cancelled by operator");
                            let _ = atomic_write_batch(&batch_file, &doc);
                            SignalToUI::set_ui_signal();
                            continue;
                        }
                        let record_video = video::should_record(&doc, idx);
                        doc["repetitions"][idx]["record_video"] = json!(record_video);
                        doc["repetitions"][idx]["video_frames"] = json!(0);
                        doc["repetitions"][idx]["status"] = json!("running");
                        let _ = atomic_write_batch(&batch_file, &doc);
                        SignalToUI::set_ui_signal();
                        // A retried trial is simulated again: what an earlier attempt published
                        // no longer describes it.
                        for published in ["result.json", "recording.json", "trajectory.json", "source.json", "robot-trace.jsonl", "sampled-layout.json"] {
                            let _ = fs::remove_file(batch_dir.join(&run_id).join(published));
                        }

                        let robot = doc["robot"]
                            .as_str()
                            .unwrap_or(&fallback_robot)
                            .to_owned();
                        let urdf_path = doc["urdf_path"]
                            .as_str()
                            .map(PathBuf::from)
                            .filter(|p| p.is_file())
                            .unwrap_or_else(|| fallback_urdf.clone());
                        let fixture = doc["fixture"]
                            .as_str()
                            .unwrap_or(&fallback_fixture)
                            .to_owned();
                        let controller_path = batch_dir.join("controller.json");
                        let out_dir = batch_dir.join(&run_id);
                        // The trial simulates the scene of the bound task (the batch's own copy,
                        // else the revision its controller names) with the values drawn for this
                        // repetition's seed; with no bound task, the editor layout.
                        let seed = doc["repetitions"][idx]["seed"].as_u64().unwrap_or(0);
                        let layout_path = out_dir.join("sampled-layout.json");
                        let layout = bound_task_source(&controller_path)
                            .and_then(|source| match source {
                                Some(path) => json_file(&path).map(Some).map_err(|e| e.to_string()),
                                None => Ok(None),
                            })
                            .and_then(|task| {
                                let layout = dorobot_nexus_native::sample_trial_layout(task.as_ref(), &doc["configuration"], seed)?;
                                fs::create_dir_all(&out_dir).map_err(|e| e.to_string())?;
                                atomic_write_batch(&layout_path, &layout)?;
                                Ok((layout, task.is_some()))
                            });
                        let (layout, bound) = match layout {
                            Ok(layout) => layout,
                            Err(reason) => {
                                doc["repetitions"][idx]["status"] = json!("failed");
                                doc["repetitions"][idx]["task_success"] = json!(false);
                                doc["repetitions"][idx]["reason"] = json!(reason);
                                native_trial_record(&mut doc["repetitions"][idx], &out_dir, false);
                                let _ = atomic_write_batch(&batch_file, &doc);
                                SignalToUI::set_ui_signal();
                                continue;
                            }
                        };
                        if doc["repetitions"][idx]["sampled_values"] != layout["values"]
                            || doc["repetitions"][idx]["placements"] != layout["placements"]
                        {
                            doc["repetitions"][idx]["sampled_values"] = layout["values"].clone();
                            doc["repetitions"][idx]["placements"] = layout["placements"].clone();
                            let _ = atomic_write_batch(&batch_file, &doc);
                        }
                        let bound_scene_path = bound.then_some(layout_path);
                        let robot_trace = doc["repetitions"][idx]["recording"]["robot_trace"] == true;

                        let env_path = {
                            let p = root().join("nexus-env.json");
                            p.is_file().then_some(p)
                        };
                        let stop = std::sync::Arc::new(dorobot_nexus_native::SimCancel::default());
                        let req = dorobot_nexus_native::NativeSimRequest {
                            robot,
                            urdf_path,
                            controller_path,
                            fixture,
                            out_dir,
                            bound_scene_path,
                            env_path,
                            record_video,
                            record_fps: 20,
                            live_view: None,
                            cancel: Some(stop.clone()),
                            robot_trace,
                        };
                        // "Cancel trial" leaves `requests/<run id>.cancel`. Watch for it while this
                        // trial simulates, so a running trial is stopped and not only a queued one.
                        let finished = std::sync::atomic::AtomicBool::new(false);
                        let sim = std::thread::scope(|scope| {
                            scope.spawn(|| {
                                while !finished.load(std::sync::atomic::Ordering::Acquire) {
                                    if cancel_path.exists() {
                                        stop.cancel();
                                        break;
                                    }
                                    std::thread::sleep(Duration::from_millis(100));
                                }
                            });
                            let sim = dorobot_nexus_native::run_native_simulation(&req);
                            finished.store(true, std::sync::atomic::Ordering::Release);
                            sim
                        });
                        let Ok(mut doc) = json_file(&batch_file) else {
                            break;
                        };
                        let finished = sim.is_ok();
                        match sim {
                            Ok(outcome) => {
                                let err_rad = outcome.measured_delta - outcome.requested_delta;
                                doc["repetitions"][idx]["status"] = if outcome.task_success {
                                    json!("completed")
                                } else {
                                    json!("failed")
                                };
                                doc["repetitions"][idx]["task_success"] = json!(outcome.task_success);
                                doc["repetitions"][idx]["backend"] = json!(outcome.backend);
                                doc["repetitions"][idx]["reason"] = json!(format!(
                                    "{} · measured {:+.4} rad (err {:+.4} rad, {} steps, {})",
                                    if outcome.task_success { "Passed" } else { "Failed" },
                                    outcome.measured_delta,
                                    err_rad,
                                    outcome.steps,
                                    outcome.backend
                                ));
                            }
                            Err(err) if err.kind() == io::ErrorKind::Interrupted => {
                                // Stopped part-way: the trial has no outcome and no result file.
                                if let Some(row) = doc["repetitions"][idx].as_object_mut() {
                                    row.remove("task_success");
                                    row.remove("backend");
                                }
                                doc["repetitions"][idx]["status"] = json!("cancelled");
                                doc["repetitions"][idx]["reason"] = json!("Cancelled by operator");
                            }
                            Err(err) => {
                                doc["repetitions"][idx]["status"] = json!("failed");
                                doc["repetitions"][idx]["task_success"] = json!(false);
                                doc["repetitions"][idx]["reason"] = json!(err.to_string());
                            }
                        }
                        native_trial_record(&mut doc["repetitions"][idx], &req.out_dir, finished);
                        let _ = atomic_write_batch(&batch_file, &doc);
                        SignalToUI::set_ui_signal();
                    }
                    // Leave only when nothing was queued in the meantime: a Retry that found this
                    // thread registered relies on it to run the trial.
                    let mut active = SUPERVISED.lock().unwrap_or_else(|e| e.into_inner());
                    let queued = json_file(&batch_file).is_ok_and(|doc| {
                        doc["repetitions"]
                            .as_array()
                            .is_some_and(|rows| rows.iter().any(|r| r["status"] == "planned"))
                    });
                    if !queued {
                        active.retain(|batch| batch != &batch_dir);
                        break;
                    }
                    }
                })
                .map_err(|e| {
                    SUPERVISED.lock().unwrap_or_else(|e| e.into_inner()).retain(|batch| batch != &registered);
                    e.to_string()
                })?;
            return Ok(());
        }
        let log = fs::OpenOptions::new()
            .append(true)
            .create(true)
            .open(folder.join("supervisor.log"))
            .map_err(|e| e.to_string())?;
        self.children.push(
            self.command()?
                .arg("run")
                .arg(folder)
                .stdout(log.try_clone().map_err(|e| e.to_string())?)
                .stderr(log)
                .spawn()
                .map_err(|e| e.to_string())?,
        );
        Ok(())
    }
    fn actions(&mut self, cx: &mut Cx, a: &Actions) -> Result<(), String> {
        macro_rules! clicked {
            ($id:expr) => {
                self.view.button(cx, $id).clicked(a)
            };
        }
        if let Some(i) = self.view.drop_down(cx, ids!(exp_worker)).selected(a) {
            if let Some(alias) = self.workers.aliases.get(i) {
                self.config["worker"] = alias.clone().into();
                self.config.as_object_mut().unwrap().remove("worker_id");
                self.workers.key = None;
                self.update_worker(cx);
            }
        }
        if clicked!(ids!(exp_check_worker)) {
            self.load_workers(cx)?;
            self.show_worker_choice(cx);
            self.workers.key = None;
            self.update_worker(cx);
            return Ok(());
        }
        if clicked!(ids!(exp_preview)) {
            if self.preview.repetition == 0 {
                self.request_preview(cx, 1)?;
            } else {
                self.close_preview(cx);
            }
            return Ok(());
        }
        if self
            .view
            .drop_down(cx, ids!(exp_area))
            .selected(a)
            .is_some()
        {
            self.area_button(cx);
        }
        if self
            .view
            .drop_down(cx, ids!(exp_rule))
            .selected(a)
            .is_some()
        {
            self.rule_button(cx);
        }
        if clicked!(ids!(exp_rule_toggle)) {
            let rule = self
                .task
                .as_ref()
                .and_then(|t| t.scene.rules.get(self.sel(cx, ids!(exp_rule))))
                .ok_or("Select a scene range")?;
            let key = json!(rule.name);
            self.toggle_scene_option(cx, "active_scene_rules", key);
            self.rule_button(cx);
            return Ok(());
        }
        if clicked!(ids!(exp_area_toggle)) {
            let id = self
                .area_instances()
                .nth(self.sel(cx, ids!(exp_area)))
                .map(|i| json!(i.id))
                .ok_or("Select a scene start area")?;
            self.toggle_scene_option(cx, "active_start_areas", id);
            self.area_button(cx);
            return Ok(());
        }
        if clicked!(ids!(exp_preview_prev)) || clicked!(ids!(exp_preview_next)) {
            let i = self.preview.repetition;
            let next = if clicked!(ids!(exp_preview_next)) {
                i + 1
            } else {
                i.saturating_sub(1)
            };
            self.request_preview(cx, next)?;
            return Ok(());
        }
        if self.preview.repetition > 0
            && (self
                .view
                .text_input(cx, ids!(exp_seed))
                .changed(a)
                .is_some()
                || self
                    .view
                    .text_input(cx, ids!(exp_count))
                    .changed(a)
                    .is_some()
                || self
                    .view
                    .drop_down(cx, ids!(exp_seed_mode))
                    .selected(a)
                    .is_some()
                || clicked!(ids!(exp_feature_save))
                || clicked!(ids!(exp_feature_delete))
                || clicked!(ids!(exp_load))
                || clicked!(ids!(exp_start)))
        {
            self.close_preview(cx);
        }
        if clicked!(ids!(exp_refresh)) {
            self.archives(cx).map_err(|e| e.to_string())?;
            return Ok(());
        }
        if self
            .view
            .text_input(cx, ids!(exp_count))
            .changed(a)
            .is_some()
        {
            self.scopes(cx);
        }
        if self
            .view
            .drop_down(cx, ids!(exp_scope))
            .selected(a)
            .is_some()
        {
            self.channels(cx);
        }
        if let Some(i) = self.view.drop_down(cx, ids!(exp_features)).selected(a) {
            self.load_feature(cx, i);
        }
        if let Some(i) = self.view.drop_down(cx, ids!(exp_batches)).selected(a) {
            self.batch = self.batches.get(i).cloned();
            self.selected = 0;
            self.job = Value::Null;
            self.poll(cx);
        }
        if clicked!(ids!(exp_feature_save)) || clicked!(ids!(exp_feature_delete)) {
            let i = self.sel(cx, ids!(exp_features));
            let save = clicked!(ids!(exp_feature_save));
            let p = if save { Some(self.feature(cx)?) } else { None };
            let items = self.config["parameters"]
                .as_array_mut()
                .ok_or("Invalid feature list")?;
            let index = if let Some(p) = p {
                if i == 0 {
                    if items.iter().any(|x| x["name"] == p["name"]) {
                        return Err("That feature name already exists".into());
                    }
                    items.push(p);
                    items.len()
                } else {
                    items[i - 1] = p;
                    i
                }
            } else {
                if i > 0 {
                    items.remove(i - 1);
                }
                0
            };
            self.feature_names(cx);
            self.view
                .drop_down(cx, ids!(exp_features))
                .set_selected_item(cx, index);
            self.load_feature(cx, index);
            self.note(cx, "Updated runtime features");
            return Ok(());
        }
        if let Some(choice) = self.view.drop_down(cx, ids!(exp_cameras)).selected(a) {
            self.show_video_limit(cx, choice);
            self.view.redraw(cx);
            return Ok(());
        }
        for (button, key) in [
            (ids!(exp_trace) as &[LiveId], "robot_trace"),
            (ids!(exp_history), "agent_history"),
        ] {
            if clicked!(button) {
                let i = self.sel(cx, ids!(exp_scope));
                let default = self.config["recording"][key].as_bool().unwrap_or(false);
                if i == 0 {
                    self.config["recording"][key] = (!default).into();
                } else {
                    let j = i.to_string();
                    let on = self.config["overrides"][&j][key]
                        .as_bool()
                        .unwrap_or(default);
                    self.config["overrides"][&j][key] = (!on).into();
                }
                self.channels(cx);
                return Ok(());
            }
        }
        if clicked!(ids!(exp_inherit)) {
            let i = self.sel(cx, ids!(exp_scope)).to_string();
            if let Some(v) = self.config["overrides"].as_object_mut() {
                v.remove(&i);
            }
            self.channels(cx);
            return Ok(());
        }
        if clicked!(ids!(exp_load)) {
            let p = self
                .configs
                .get(self.sel(cx, ids!(exp_configs)))
                .ok_or("Save a configuration first")?;
            let cfg = json_file(p).map_err(|e| e.to_string())?;
            if cfg["controller_sha256"].as_str() != Some(&self.controller_sha) {
                return Err("Select the controller pinned by this configuration in Task".into());
            }
            self.config = cfg;
            self.form(cx);
            self.note(cx, "Configuration opened");
            return Ok(());
        }
        if clicked!(ids!(exp_save)) {
            self.save_config(cx)?;
            self.note(cx, "Configuration saved");
            return Ok(());
        }
        if clicked!(ids!(exp_start)) {
            let config = self.save_config(cx)?;
            let controller = self
                .controller
                .as_ref()
                .ok_or("Prepare a controller in Task first")?
                .clone();
            if self.use_native() {
                let cfg = json_file(&config).map_err(|e| e.to_string())?;
                let count = cfg["repeat_count"].as_u64().unwrap_or(1).max(1) as usize;
                let now_ns = SystemTime::now()
                    .duration_since(UNIX_EPOCH)
                    .map_err(|e| e.to_string())?
                    .as_nanos();
                let folder = root().join("experiments").join(format!("{now_ns}-native-batch"));
                // Every repetition is drawn before anything is written: a configuration that
                // cannot be realized in the bound scene starts no batch.
                let bound_src = bound_task_source(&controller)?;
                let task_doc = match &bound_src {
                    Some(path) => Some(json_file(path).map_err(|e| e.to_string())?),
                    None => None,
                };
                let layouts = (0..count)
                    .map(|idx| dorobot_nexus_native::sample_trial_layout(task_doc.as_ref(), &cfg, repetition_seed(&cfg, idx)))
                    .collect::<Result<Vec<_>, _>>()?;
                fs::create_dir_all(folder.join("requests")).map_err(|e| e.to_string())?;
                fs::copy(&controller, folder.join("controller.json")).map_err(|e| e.to_string())?;
                if let Some(bound_src) = &bound_src {
                    fs::copy(bound_src, folder.join("bound-task.json")).map_err(|e| e.to_string())?;
                }
                let ctrl_doc = json_file(&controller).unwrap_or_default();
                let robot = ctrl_doc["robot"]
                    .as_str()
                    .unwrap_or(if self.robot_name.is_empty() {
                        "Nano"
                    } else {
                        self.robot_name.as_str()
                    })
                    .to_owned();
                let urdf_path = self
                    .robot_urdf
                    .clone()
                    .unwrap_or_else(|| dorobot_studio_core::api::aisle::Robot::Nano.model());
                let fixture = if self.compliant { "compliant" } else { "standard" };
                let default_rec = &cfg["recording"];
                let mut reps = Vec::with_capacity(count);
                for idx in 0..count {
                    let rep_num = idx + 1;
                    let seed = repetition_seed(&cfg, idx);
                    let ov = &cfg["overrides"][&rep_num.to_string()];
                    let trace = ov["robot_trace"]
                        .as_bool()
                        .or_else(|| default_rec["robot_trace"].as_bool())
                        .unwrap_or(false);
                    let hist = ov["agent_history"]
                        .as_bool()
                        .or_else(|| default_rec["agent_history"].as_bool())
                        .unwrap_or(false);
                    let mut row = json!({
                        "repetition": rep_num,
                        "run_id": format!("rep-{rep_num:04}"),
                        "seed": seed,
                        "status": "planned",
                        "robot": robot,
                        "created": format!("{now_ns}"),
                        "recording": {
                            "robot_trace": trace,
                            "agent_history": hist,
                        },
                        "sampled_values": layouts[idx]["values"],
                        "placements": layouts[idx]["placements"],
                        "reason": "",
                    });
                    if let Some(task) = &task_doc {
                        row["scene"] = json!({"id": task["scene"]["id"], "revision": task["scene"]["revision"]});
                    }
                    reps.push(row);
                }
                let created = format!("{now_ns}");
                let batch_doc = json!({
                    "created": created,
                    "engine": "nexus3d-native",
                    "robot": robot,
                    "urdf_path": urdf_path.to_string_lossy(),
                    "fixture": fixture,
                    "controller_sha256": self.controller_sha,
                    "configuration": cfg,
                    "repetitions": reps,
                });
                atomic_write_batch(&folder.join("batch.json"), &batch_doc)?;
                self.batch = Some(folder.clone());
                self.selected = 0;
                self.job = Value::Null;
                self.archives(cx).map_err(|e| e.to_string())?;
                self.supervise(&folder)?;
                self.note(cx, "Native batch started");
                return Ok(());
            }
            let mut command = self.command()?;
            command
                .arg("create")
                .arg(root().join("experiments"))
                .arg(config)
                .arg(controller)
                .arg("--controller-sha256")
                .arg(&self.controller_sha);
            self.workers.start = Some(worker::background(command));
            self.note(cx, "Preparing batch");
            return Ok(());
        }
        let row_list = self.view.portal_list(cx, ids!(exp_row_list));
        for (item_id, item) in row_list.items_with_actions(a) {
            if item.button(cx, ids!(row_btn)).clicked(a) {
                let n = self.job["repetitions"].as_array().map_or(0, Vec::len);
                if item_id < n {
                    self.selected = item_id;
                    self.rows(cx);
                    return Ok(());
                }
            }
        }
        if clicked!(ids!(exp_prev)) || clicked!(ids!(exp_next)) {
            let n = self.job["repetitions"].as_array().map_or(0, Vec::len);
            if n > 0 {
                self.selected = if clicked!(ids!(exp_prev)) {
                    (self.selected + n - 1) % n
                } else {
                    (self.selected + 1) % n
                };
                self.rows(cx);
            }
        } else if clicked!(ids!(exp_cancel)) || clicked!(ids!(exp_retry)) {
            let retry = clicked!(ids!(exp_retry));
            let folder = self.batch.clone().ok_or("Select a batch")?;
            let id = self.job["repetitions"][self.selected]["run_id"]
                .as_str()
                .ok_or("Select a trial")?
                .to_owned();
            if self.use_native() {
                let req_dir = folder.join("requests");
                let _ = fs::create_dir_all(&req_dir);
                let cancel_file = req_dir.join(format!("{id}.cancel"));
                let batch_file = folder.join("batch.json");
                let mut doc = json_file(&batch_file).map_err(|e| e.to_string())?;
                if retry {
                    let _ = fs::remove_file(&cancel_file);
                    if let Some(row) = doc["repetitions"].get_mut(self.selected) {
                        row["status"] = json!("planned");
                        row["reason"] = json!("Queued for retry");
                        if let Some(fields) = row.as_object_mut() {
                            for key in ["record_video", "video_frames", "outcome", "task_success", "backend"] {
                                fields.remove(key);
                            }
                        }
                    }
                    atomic_write_batch(&batch_file, &doc)?;
                    self.supervise(&folder)?;
                } else {
                    let _ = fs::write(&cancel_file, b"cancel");
                    if let Some(row) = doc["repetitions"].get_mut(self.selected) {
                        if row["status"].as_str() == Some("planned") {
                            row["status"] = json!("cancelled");
                            row["reason"] = json!("Cancelled by operator");
                            atomic_write_batch(&batch_file, &doc)?;
                        }
                    }
                }
                self.poll(cx);
            } else {
                self.output(
                    self.command()?
                        .arg(if retry { "retry" } else { "cancel" })
                        .arg(&folder)
                        .arg(&id),
                )?;
                self.supervise(&folder)?;
            }
            self.note(
                cx,
                if retry {
                    "Retry requested"
                } else {
                    "Cancellation requested"
                },
            );
        }
        Ok(())
    }
}
impl ExperimentPaneRef {
    pub fn update(&self, cx: &mut Cx, w: &Workbench) {
        if let Some(mut p) = self.borrow_mut() {
            p.context(cx, w);
        }
    }
}
impl Widget for ExperimentPane {
    fn handle_event(&mut self, cx: &mut Cx, event: &Event, scope: &mut Scope) {
        if !self.view.visible {
            return;
        }
        let actions = cx.capture_actions(|cx| self.view.handle_event(cx, event, scope));
        if let Err(e) = self.actions(cx, &actions) {
            self.note(cx, &e);
        }
    }
    fn draw_walk(&mut self, cx: &mut Cx2d, scope: &mut Scope, walk: Walk) -> DrawStep {
        while let Some(item) = self.view.draw_walk(cx, scope, walk).step() {
            if let Some(mut list) = item.as_portal_list().borrow_mut() {
                let rows = self.job["repetitions"]
                    .as_array()
                    .map(Vec::as_slice)
                    .unwrap_or_default();
                list.set_item_range(cx, 0, rows.len());
                while let Some(item_id) = list.next_visible_item(cx) {
                    let Some(r) = rows.get(item_id) else { continue };
                    let row = list.item(cx, item_id, id!(TrialRow));
                    let on = if item_id == self.selected { 1.0 } else { 0.0 };
                    let trace = if r["recording"]["robot_trace"] == true { "on" } else { "off" };
                    let hist = if r["recording"]["agent_history"] == true { "on" } else { "off" };
                    let label = format!(
                        "#{}   ·   Seed {}{}   ·   Trace {}   ·   History {}",
                        r["repetition"], r["seed"], video::indicator(r), trace, hist
                    );
                    let light = dorobot_studio_core::ui::frame::light_mode();
                    let mut btn = row.widget(cx, ids!(row_btn));
                    btn.set_text(cx, &label);
                    script_apply_eval!(cx, btn, {draw_bg +: {on: #(on) light: #(light)} draw_text +: {on: #(on) light: #(light)}});
                    let status = r["status"].as_str().unwrap_or("planned");
                    let tone: f64 = match status {
                        "completed" => 1.0,
                        "failed" => 2.0,
                        "running" => 3.0,
                        "cancelled" => 4.0,
                        _ => 0.0,
                    };
                    let mut chip = row.widget(cx, ids!(status_chip));
                    chip.label(cx, ids!(label))
                        .set_text(cx, &dorobot_studio_core::i18n::tr(status));
                    script_apply_eval!(cx, chip, {
                        draw_bg +: {tone: #(tone) light: #(light)}
                        label +: {draw_text +: {tone: #(tone) light: #(light)}}
                    });
                    row.draw_all(cx, scope);
                }
            }
        }
        DrawStep::done()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_sampled_value_the_simulation_did_not_apply_is_marked_in_the_trial_detail() {
        let applied = json!({"value": 0.3717, "unit": "m", "applied": true});
        let recorded = json!({"value": 0.76768, "unit": "lux", "applied": false});
        let worker = json!({"value": true, "unit": ""}); // a worker batch has no `applied` field
        assert_eq!(sampled_label("tablex", &applied), "tablex 0.3717 m");
        assert_eq!(sampled_label("light", &recorded), "light 0.7677 lux (recorded, not simulated)");
        assert_eq!(sampled_label("guard", &worker), "guard true ");
    }

    #[test]
    fn a_native_trial_row_says_what_was_measured_and_which_recordings_exist() {
        let trial = std::env::temp_dir().join(format!("aisle-native-trial-row-{}", std::process::id()));
        let _ = fs::remove_dir_all(&trial);
        fs::create_dir_all(&trial).unwrap();
        fs::write(trial.join("result.json"), r#"{"task_success":false,"steps":121}"#).unwrap();
        fs::write(trial.join("robot-trace.jsonl"), "{}\n").unwrap();
        let mut row = json!({"recording": {"robot_trace": true, "agent_history": true}});
        native_trial_record(&mut row, &trial, true);
        assert_eq!(row["outcome"], json!({"passed": false, "physics_ticks": 121}));
        assert_eq!(row["channels"]["robot_trace"], json!({"requested": true, "present": true, "status": "complete"}));
        // No agent takes part in a native trial, so a requested history is reported missing.
        assert_eq!(row["channels"]["agent_history"], json!({"requested": true, "present": false, "status": "missing"}));

        // A cancelled trial has no outcome, whatever an earlier attempt left in the row.
        let mut row = json!({"recording": {"robot_trace": false, "agent_history": false}, "outcome": {"passed": true}});
        native_trial_record(&mut row, &trial, false);
        assert!(row.get("outcome").is_none());
        assert_eq!(row["channels"]["robot_trace"]["status"], "disabled");
        fs::remove_dir_all(&trial).unwrap();
    }
}
