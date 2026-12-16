use crate::replay_scrubber::ReplayCursor;
use dorobot_studio_core::{
    api::{
        aisle::{Robot, Workbench},
        experiment_replay::{catalog, read, Entry, Replay},
        trial_revision,
    },
    runtime,
    widgets::video_player::VideoPlayerWidgetRefExt,
};
use dorobot_studio_plugin::*;
use serde_json::{json, Value};
use std::{
    fs,
    path::Path,
    time::{Duration, Instant},
};

script_mod! {
    use mod.prelude.widgets.*
    use mod.widgets.*
    mod.widgets.TrialEvidenceBase = #(TrialEvidence::register_widget(vm))
    let Line=View{width:Fill height:Fit flow:Right spacing:6 align:Align{y:0.5}}
    let Txt=Label{width:Fill height:Fit max_lines:6}
    let Tool=mod.widgets.ux.ToolButton{}
    let Field=TextInput{width:Fill height:34}
    mod.widgets.TrialEvidence=set_type_default() do mod.widgets.TrialEvidenceBase{
        width:Fill height:Fill flow:Down spacing:6
        Line{ev_search := Field{empty_text:"Find a run, scene, task, robot, tag or outcome"} ev_filter := Tool{text:"Search"} ev_refresh := Tool{text:"Refresh"}}
        Line{ev_entries := AisleChoice{width:Fill} ev_identity := Txt{width:Fill}}
        View{width:Fill height:Fill flow:Right spacing:12
            View{width:Fill height:Fill flow:Down spacing:6
                Line{ev_camera := AisleChoice{width:160} ev_clock := Txt{}}
                View{width:Fill height:Fill flow:Overlay
                    ev_empty := mod.widgets.ux.Card{visible:false width:Fill height:Fill padding:24 spacing:8 flow:Down align:Align{x:0.5 y:0.5} draw_bg +:{light:mod.widgets.ux.LIGHT border_radius:6.0}
                        Label{width:Fit text:"No experiment trials yet" draw_text +:{text_style:mod.widgets.ux.FONT_BOLD{font_size:15}}}
                        Label{width:Fit max_lines:3 text:"Start a batch in Run → Experiments to replay recordings, compare trials, and derive variants."}
                    }
                    ev_image := VideoPlayer{width:Fill height:Fill}
                }
                ev_scrub := Slider{width:Fill height:34 min:0 max:1 text_input +:{visible:false}}
                Line{ev_play := Tool{text:"Play"} ev_back := Tool{text:"Previous frame"} ev_forward := Tool{text:"Next frame"} ev_phase := AisleChoice{width:Fill}}
                ev_trace := Txt{} ev_channels := Txt{} ev_files := Txt{}
            }
            ev_inspector := ScrollYView{width:380 height:Fill flow:Down spacing:7
                ev_verdict := Txt{} ev_lineage := Txt{}
                Line{ev_parent := Tool{text:"Open parent"} ev_original := Tool{text:"Rerun original"}}
                Label{text:"Run notes"}
                Line{Label{width:62 text:"Name"} ev_name := Field{empty_text:"Run name"}}
                Line{Label{width:62 text:"Notes"} ev_notes := Field{empty_text:"Observation"}}
                Line{Label{width:62 text:"Tags"} ev_tags := Field{empty_text:"Comma-separated tags"}}
                Label{text:"Metadata fields"}
                ev_meta_summary := Txt{text:"No metadata fields"}
                Line{ev_meta_key := Field{width:110 empty_text:"Key"} ev_meta_val := Field{empty_text:"Value"} ev_meta_set := Tool{text:"Set"} ev_meta_del := Tool{text:"Remove"}}
                ev_json_toggle := Tool{text:"Edit raw JSON"}
                ev_json_row := Line{visible:false Label{width:62 text:"JSON"} ev_fields := Field{empty_text:"JSON object"}}
                Line{ev_save_notes := Tool{text:"Save notes"} ev_revisions := AisleChoice{width:Fill}}
                ev_revision_detail := Txt{}
                Line{Label{width:Fill text:"Derived configuration"} ev_edit_scene := Tool{text:"Edit scene in Layout"}}
                ev_variant_name := Field{empty_text:"Variant name"}
                Line{ev_object := AisleChoice{width:Fill} ev_axis := AisleChoice{width:64} ev_position := Field{empty_text:"Metres"}}
                Line{Label{text:"Seeds"} ev_seed := Field{empty_text:"One per repetition"} ev_save_variant := Tool{text:"Save As"}}
                ev_options := Tool{text:"Variant options"}
                ev_options_body := View{visible:false width:Fill height:Fit flow:Down spacing:6
                    ev_task_source := AisleChoice{width:Fill}
                    ev_logs := AisleChoice{width:Fill} ev_capture := AisleChoice{width:Fill}
                    Label{text:"Runtime features"}
                    ev_param_summary := Txt{text:"Default runtime parameters"}
                    Line{ev_param_key := Field{width:110 empty_text:"Feature"} ev_param_val := Field{empty_text:"Value"} ev_param_set := Tool{text:"Set"} ev_param_del := Tool{text:"Remove"}}
                    ev_params_json_toggle := Tool{text:"Edit raw JSON"}
                    ev_params_json_row := Line{visible:false Label{width:62 text:"JSON"} ev_params := Field{empty_text:"JSON list"}}
                }
                ev_variants := AisleChoice{width:Fill}
                ev_diff := Txt{}
                ev_edited := mod.widgets.ux.PrimaryButton{text:"Run edited version"}
                Label{text:"Agent history"} ev_events := AisleChoice{width:Fill} ev_event_detail := Txt{max_lines:14}
            }
        }
        ev_feedback := Txt{}
    }
}
#[derive(Script, ScriptHook, Widget)]
pub struct TrialEvidence {
    #[deref]
    view: View,
    #[rust]
    loaded: bool,
    #[rust]
    prepared: Option<(std::path::PathBuf, String)>,
    #[rust]
    options_open: bool,
    #[rust]
    json_open: bool,
    #[rust]
    params_json_open: bool,
    #[rust]
    entries: Vec<Entry>,
    #[rust]
    visible_entries: Vec<usize>,
    #[rust]
    current: Option<usize>,
    #[rust]
    clip: Option<Replay>,
    #[rust]
    replay: ReplayCursor,
    #[rust]
    layout: Value,
    #[rust]
    variants: Vec<Value>,
    #[rust]
    next_poll: Option<Instant>,
}
type Res<T> = Result<T, String>;
fn msg(e: impl std::fmt::Display) -> String {
    e.to_string()
}
fn format_kv_summary(value: &Value, empty: &str) -> String {
    value
        .as_object()
        .filter(|m| !m.is_empty())
        .map(|m| {
            m.iter()
                .map(|(k, v)| {
                    let rendered = v.as_str().map(str::to_owned).unwrap_or_else(|| v.to_string());
                    format!("{k} = {rendered}")
                })
                .collect::<Vec<_>>()
                .join("  ·  ")
        })
        .unwrap_or_else(|| empty.into())
}
/// The runtime features of a batch or variant are a list of feature definitions
/// (`{"name", "type", "unit", "default", "range"?, "binding"?}`), the form a batch stores them in.
fn format_feature_summary(features: &Value) -> String {
    let list = features
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(|f| {
            let name = f["name"].as_str()?;
            let value = &f["default"];
            let value = value.as_str().map(str::to_owned).unwrap_or_else(|| value.to_string());
            let unit = f["unit"].as_str().filter(|u| !u.is_empty()).map(|u| format!(" {u}")).unwrap_or_default();
            let range = f["range"]
                .as_array()
                .filter(|r| r.len() == 2)
                .map(|r| format!(" ({} to {})", r[0], r[1]))
                .unwrap_or_default();
            Some(format!("{name} = {value}{unit}{range}"))
        })
        .collect::<Vec<_>>();
    if list.is_empty() {
        "Default runtime parameters".into()
    } else {
        list.join("  ·  ")
    }
}
/// Set: the named feature takes exactly this value in the variant (a range it had is dropped);
/// a name not in the list is added as a new feature. `raw` is read as JSON, else as text.
fn set_runtime_feature(features: &mut Value, key: &str, raw: &str) -> Res<()> {
    let value = serde_json::from_str::<Value>(raw).unwrap_or_else(|_| Value::String(raw.to_owned()));
    if !matches!(value, Value::Number(_) | Value::Bool(_) | Value::String(_)) || raw.is_empty() {
        return Err("Enter a number, true or false, or a word as the feature value".into());
    }
    let list = features.as_array_mut().ok_or("Runtime features must be a JSON list")?;
    if let Some(feature) = list.iter_mut().find(|f| f["name"].as_str() == Some(key)) {
        feature["default"] = value;
        if let Some(fields) = feature.as_object_mut() {
            fields.remove("range");
            fields.remove("randomize");
        }
        return Ok(());
    }
    let mut feature = json!({"name": key, "unit": "", "default": value});
    feature["type"] = match &feature["default"] {
        Value::Bool(_) => json!("boolean"),
        Value::String(word) => {
            feature["allowed_values"] = json!([word]);
            json!("enum")
        }
        number if number.is_i64() || number.is_u64() => json!("integer"),
        _ => json!("number"),
    };
    list.push(feature);
    Ok(())
}
fn remove_runtime_feature(features: &mut Value, key: &str) -> Res<()> {
    let list = features.as_array_mut().ok_or("Runtime features must be a JSON list")?;
    let before = list.len();
    list.retain(|f| f["name"].as_str() != Some(key));
    if list.len() == before {
        return Err(format!("No runtime feature is named {key}"));
    }
    Ok(())
}
fn file_or_null(path: &Path) -> Value {
    read(path).unwrap_or(Value::Null)
}
fn pose_text(value: &Value) -> String {
    value
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(Value::as_f64)
        .map(|n| format!("{n:.3}"))
        .collect::<Vec<_>>()
        .join(", ")
}
fn channel(row: &Value, key: &str) -> &'static str {
    if row["recording"][key] != true {
        return "off";
    }
    match row["channels"][key]["status"].as_str() {
        Some("partial") => "partial",
        Some("complete") => "recorded",
        _ if row["channels"][key]["present"] == true => "recorded",
        _ => "unavailable",
    }
}
impl TrialEvidence {
    fn label(&self, cx: &mut Cx, id: &[LiveId], text: &str) {
        self.view.label(cx, id).set_text(cx, text);
    }
    fn field(&self, cx: &Cx, id: &[LiveId]) -> String {
        self.view.text_input(cx, id).text()
    }
    fn set(&self, cx: &mut Cx, id: &[LiveId], text: &str) {
        self.view.text_input(cx, id).set_text(cx, text);
    }
    fn index(&self, cx: &Cx, id: &[LiveId]) -> usize {
        self.view.drop_down(cx, id).selected_item()
    }
    fn items(&self, cx: &mut Cx, id: &[LiveId], list: Vec<String>, index: usize) {
        let drop = self.view.drop_down(cx, id);
        if list.is_empty() {
            let empty = match id.last().copied() {
                Some(live_id!(ev_entries)) => "No experiment trials",
                Some(live_id!(ev_revisions)) => "No note revisions",
                Some(live_id!(ev_variants)) => "No saved variants",
                Some(live_id!(ev_object)) => "No scene objects",
                Some(live_id!(ev_camera)) => "No cameras",
                Some(live_id!(ev_phase)) => "No recorded phases",
                Some(live_id!(ev_events)) => "No agent events",
                _ => "None available",
            };
            drop.set_labels(cx, vec![empty.into()]);
            drop.set_selected_item(cx, 0);
            drop.set_disabled(cx, true);
        } else {
            drop.set_labels(cx, list);
            drop.set_selected_item(cx, index);
            drop.set_disabled(cx, false);
        }
    }
    fn entry(&self) -> Res<&Entry> {
        self.current
            .and_then(|i| self.entries.get(i))
            .ok_or("Select an experiment trial".into())
    }
    fn load(&mut self, cx: &mut Cx, id: Option<&str>) -> Res<()> {
        self.entries = catalog(&runtime::user_data().join("aisle/experiments")).map_err(msg)?;
        let filter = self.field(cx, ids!(ev_search));
        self.visible_entries = (0..self.entries.len())
            .filter(|&i| self.entries[i].matches(&filter))
            .collect();
        let selected = id
            .and_then(|id| {
                self.visible_entries
                    .iter()
                    .position(|&i| self.entries[i].id() == id)
            })
            .unwrap_or(0);
        self.items(
            cx,
            ids!(ev_entries),
            self.visible_entries
                .iter()
                .map(|&i| self.entries[i].label())
                .collect(),
            selected,
        );
        self.select(cx, selected)
    }
    fn select(&mut self, cx: &mut Cx, index: usize) -> Res<()> {
        self.current = self.visible_entries.get(index).copied();
        self.clip = None;
        self.replay.reset(0);
        VideoPlayerWidgetRefExt::as_video_player(&self.view.widget(cx, ids!(ev_image))).clear(cx);
        self.view.button(cx, ids!(ev_play)).set_text(cx, "Play");
        self.view
            .widget(cx, ids!(ev_inspector))
            .set_visible(cx, self.current.is_some());
        self.view
            .widget(cx, ids!(ev_empty))
            .set_visible(cx, self.current.is_none());
        self.view
            .widget(cx, ids!(ev_image))
            .set_visible(cx, self.current.is_some());
        let Some(i) = self.current else {
            self.items(cx, ids!(ev_camera), vec![], 0);
            self.items(cx, ids!(ev_phase), vec![], 0);
            for id in [ids!(ev_play) as &[LiveId], ids!(ev_back), ids!(ev_forward)] {
                dorobot_studio_core::ui::frame::set_button_enabled(cx, &self.view.widget(cx, id), false);
            }
            for id in [
                ids!(ev_identity) as &[LiveId],
                ids!(ev_lineage),
                ids!(ev_verdict),
                ids!(ev_trace),
                ids!(ev_channels),
                ids!(ev_files),
                ids!(ev_diff),
                ids!(ev_clock),
                ids!(ev_event_detail),
                ids!(ev_revision_detail),
            ] {
                self.label(cx, id, "");
            }
            self.label(cx, ids!(ev_feedback), "No matching trials");
            return Ok(());
        };
        for id in [ids!(ev_play) as &[LiveId], ids!(ev_back), ids!(ev_forward)] {
            dorobot_studio_core::ui::frame::set_button_enabled(cx, &self.view.widget(cx, id), true);
        }
        let e = &self.entries[i];
        let r = &e.row;
        self.label(
            cx,
            ids!(ev_identity),
            &format!(
                "{} · {} · {} · seed {}",
                e.scene_name,
                r["robot"].as_str().unwrap_or(""),
                "Nexus",
                r["seed"]
            ),
        );
        self.label(
            cx,
            ids!(ev_verdict),
            &format!(
                "{}  /  {}\nRun {}\n{}  ·  {}\n{}",
                e.batch_name,
                r["status"].as_str().unwrap_or(""),
                e.id(),
                r["outcome"]["physics_ticks"]
                    .as_u64()
                    .map(|n| format!("{n} physics steps"))
                    .unwrap_or_else(|| "Awaiting measured result".into()),
                // A native batch of a controller with no bound task ran in the editor layout.
                r["scene"]["revision"]
                    .as_u64()
                    .map(|n| format!("scene v{n}"))
                    .unwrap_or_else(|| "Active workspace".into()),
                r["reason"].as_str().unwrap_or("")
            ),
        );
        self.label(cx, ids!(ev_lineage), &self.comparison(e));
        dorobot_studio_core::ui::frame::set_button_enabled(
            cx,
            &self.view.widget(cx, ids!(ev_parent)),
            r["parent_run_id"].is_string(),
        );
        self.layout = file_or_null(&e.trial().join("sampled-layout.json"));
        for (id, key) in [
            (ids!(ev_name) as &[LiveId], "name"),
            (ids!(ev_notes), "notes"),
        ] {
            self.set(cx, id, e.notes[key].as_str().unwrap_or(""));
        }
        self.set(
            cx,
            ids!(ev_tags),
            &e.notes["tags"]
                .as_array()
                .into_iter()
                .flatten()
                .filter_map(Value::as_str)
                .collect::<Vec<_>>()
                .join(", "),
        );
        self.set(cx, ids!(ev_fields), &e.notes["fields"].to_string());
        self.sync_meta_summary(cx, &e.notes["fields"]);
        self.set(
            cx,
            ids!(ev_variant_name),
            &format!("{} variant", e.notes["name"].as_str().unwrap_or("Trial")),
        );
        self.set(cx, ids!(ev_seed), &r["seed"].to_string());
        let cfg = file_or_null(&e.batch.join("batch.json"))["configuration"].clone();
        let features = if cfg["parameters"].is_array() { cfg["parameters"].clone() } else { json!([]) };
        self.set(cx, ids!(ev_params), &features.to_string());
        self.sync_param_summary(cx, &features);
        self.items(
            cx,
            ids!(ev_task_source),
            vec![
                "Parent scene, task and controller".into(),
                "Prepared selection from Task".into(),
            ],
            0,
        );
        let log_idx = usize::from(r["recording"]["robot_trace"] == true)
            + 2 * usize::from(r["recording"]["agent_history"] == true);
        self.items(
            cx,
            ids!(ev_logs),
            vec![
                "No optional logs".into(),
                "Robot trace".into(),
                "Agent history".into(),
                "Robot trace and agent history".into(),
            ],
            log_idx,
        );
        self.items(
            cx,
            ids!(ev_capture),
            vec!["Record cameras".into(), "Skip camera dataset".into()],
            usize::from(cfg["record_cameras"] == false),
        );
        let revisions = e.revisions().map_err(msg)?;
        self.items(
            cx,
            ids!(ev_revisions),
            (1..=revisions.len())
                .map(|n| format!("Notes v{n}"))
                .collect(),
            revisions.len().saturating_sub(1),
        );
        self.revision(cx)?;
        self.variants = e.variants().map_err(msg)?;
        self.items(
            cx,
            ids!(ev_variants),
            self.variants
                .iter()
                .map(|v| v["name"].as_str().unwrap_or("Variant").into())
                .collect(),
            self.variants.len().saturating_sub(1),
        );
        self.variant_detail(cx);
        self.items(
            cx,
            ids!(ev_object),
            self.layout["scene"]["instances"]
                .as_array()
                .into_iter()
                .flatten()
                .filter_map(|item| item["name"].as_str().map(String::from))
                .collect(),
            0,
        );
        self.items(
            cx,
            ids!(ev_axis),
            vec!["X".into(), "Y".into(), "Z".into()],
            0,
        );
        self.position(cx);
        let clip = Replay::open(e).map_err(msg)?;
        self.items(
            cx,
            ids!(ev_camera),
            clip.cameras
                .iter()
                .map(|id| {
                    match id.as_str() {
                        "operator" => "Operator camera",
                        "head" => "Head",
                        "left_wrist" => "Left wrist",
                        "right_wrist" => "Right wrist",
                        other => other,
                    }
                    .to_string()
                })
                .collect(),
            0,
        );
        self.items(
            cx,
            ids!(ev_phase),
            clip.phases
                .iter()
                .map(|p| {
                    format!(
                        "{} · {} ms",
                        p["name"].as_str().unwrap_or(""),
                        p["tick"].as_u64().unwrap_or(0) * (clip.tick_ns / 1_000_000)
                    )
                })
                .collect(),
            0,
        );
        self.items(
            cx,
            ids!(ev_events),
            clip.events
                .iter()
                .map(|ev| {
                    format!(
                        "{} · {}",
                        ev["stage"].as_str().unwrap_or(""),
                        ev["event"].as_str().unwrap_or("")
                    )
                })
                .collect(),
            0,
        );
        self.label(
            cx,
            ids!(ev_channels),
            &format!(
                "RGB · {} frames per camera   /   Robot trace · {}   /   Agent history · {}",
                clip.camera_frames,
                channel(r, "robot_trace"),
                channel(r, "agent_history")
            ),
        );
        let artifacts = [
            (
                "robot-trace.jsonl",
                r["channels"]["robot_trace"]["present"] == true,
            ),
            (
                "agent-history.jsonl",
                r["channels"]["agent_history"]["present"] == true,
            ),
            ("result.json", r["outcome"].is_object()),
        ]
        .into_iter()
        .filter_map(|(name, present)| present.then_some(name))
        .collect::<Vec<_>>()
        .join(" · ");
        self.label(cx, ids!(ev_files), &artifacts);
        self.replay.reset(clip.steps.len());
        self.clip = Some(clip);
        self.history(cx);
        self.frame(cx)?;
        self.label(cx, ids!(ev_feedback), "");
        Ok(())
    }
    fn comparison(&self, e: &Entry) -> String {
        let Some(id) = e.row["parent_run_id"].as_str() else {
            return "Original execution".into();
        };
        let Some(p) = self.entries.iter().find(|p| p.id() == id) else {
            return format!("Parent {id} · unavailable");
        };
        let current = file_or_null(&e.trial().join("sampled-layout.json"));
        let prior = file_or_null(&p.trial().join("sampled-layout.json"));
        let mut lines = vec![
            format!(
                "Parent {} · {}  |  This run · {}",
                &id[..8],
                p.row["status"].as_str().unwrap_or(""),
                e.row["status"].as_str().unwrap_or("")
            ),
            format!(
                "Measured steps   {}  |  {}",
                p.row["outcome"]["physics_ticks"], e.row["outcome"]["physics_ticks"]
            ),
        ];
        for item in current["scene"]["instances"]
            .as_array()
            .into_iter()
            .flatten()
        {
            if let Some(old) = prior["scene"]["instances"]
                .as_array()
                .and_then(|a| a.iter().find(|x| x["id"] == item["id"]))
            {
                if old["position_m"] != item["position_m"] {
                    lines.push(format!(
                        "{}   {} → {} m",
                        item["name"].as_str().unwrap_or("Object"),
                        pose_text(&old["position_m"]),
                        pose_text(&item["position_m"])
                    ));
                }
            }
        }
        let p_result = file_or_null(&p.trial().join("result.json"));
        let result = file_or_null(&e.trial().join("result.json"));
        if let Some(cubes) = result["cubes"].as_object() {
            for (color, cube) in cubes {
                if let (Some(old), Some(new)) = (
                    p_result["cubes"][color]["table_contact_tail_ticks"].as_u64(),
                    cube["table_contact_tail_ticks"].as_u64(),
                ) {
                    lines.push(format!("{color} tabletop contact · {old} | {new} ticks"));
                }
            }
        }
        if e.row["seed"] != p.row["seed"] {
            lines.push(format!("Seed {} → {}", p.row["seed"], e.row["seed"]));
        }
        lines.join("\n")
    }
    fn sync_meta_summary(&self, cx: &mut Cx, fields: &Value) {
        let summary = format_kv_summary(fields, "No metadata fields");
        self.label(cx, ids!(ev_meta_summary), &summary);
    }
    fn sync_param_summary(&self, cx: &mut Cx, params: &Value) {
        let summary = format_feature_summary(params);
        self.label(cx, ids!(ev_param_summary), &summary);
    }
    fn revision(&self, cx: &mut Cx) -> Res<()> {
        let e = self.entry()?;
        let revisions = e.revisions().map_err(msg)?;
        let v = revisions
            .get(self.index(cx, ids!(ev_revisions)))
            .map(|p| read(p).map_err(msg))
            .transpose()?;
        self.label(
            cx,
            ids!(ev_revision_detail),
            &v.map(|v| {
                format!(
                    "v{} · {} · {}\n{}",
                    v["revision"],
                    v["updated"].as_str().unwrap_or(""),
                    v["name"].as_str().unwrap_or(""),
                    v["notes"].as_str().unwrap_or("")
                )
            })
            .unwrap_or_else(|| "No saved note revisions".into()),
        );
        Ok(())
    }
    fn position(&self, cx: &mut Cx) {
        let obj = &self.layout["scene"]["instances"][self.index(cx, ids!(ev_object))];
        let value = obj["position_m"][self.index(cx, ids!(ev_axis))]
            .as_f64()
            .map(|v| v.to_string())
            .unwrap_or_default();
        self.set(cx, ids!(ev_position), &value);
    }
    fn variant_detail(&self, cx: &mut Cx) {
        let v = self.variants.get(self.index(cx, ids!(ev_variants)));
        dorobot_studio_core::ui::frame::set_button_enabled(
            cx,
            &self.view.widget(cx, ids!(ev_edited)),
            v.is_some(),
        );
        let mut lines = vec![];
        if let Some(v) = v {
            let c = &v["configuration"];
            lines.push(format!(
                "Seed {} · parent {}",
                c["seeds"][0],
                v["parent"]["run_id"]
                    .as_str()
                    .unwrap_or("")
                    .chars()
                    .take(8)
                    .collect::<String>()
            ));
            lines.push(format!(
                "{} repetitions · cameras {} · trace {} · agent history {}",
                c["repeat_count"],
                c["record_cameras"],
                c["recording"]["robot_trace"],
                c["recording"]["agent_history"]
            ));
            if v["controller_sha256"].is_string()
                && v["controller_sha256"] != v["parent"]["controller_sha256"]
            {
                lines.push(format!(
                    "Revised scene v{} · controller {}",
                    c["scene"]["revision"],
                    v["controller_sha256"]
                        .as_str()
                        .unwrap_or("")
                        .chars()
                        .take(10)
                        .collect::<String>()
                ));
            }
            for (id, axes) in c["pose_edits"].as_object().into_iter().flatten() {
                if let Some(item) = self.layout["scene"]["instances"]
                    .as_array()
                    .and_then(|s| s.iter().find(|i| i["id"] == *id))
                {
                    for (axis, value) in axes.as_object().into_iter().flatten() {
                        let i = "xyz".find(axis).unwrap_or(0);
                        lines.push(format!(
                            "{} {}   {} → {} m",
                            item["name"].as_str().unwrap_or(id),
                            axis,
                            item["position_m"][i],
                            value
                        ));
                    }
                }
            }
        }
        self.label(cx, ids!(ev_diff), &lines.join("\n"));
    }
    fn history(&self, cx: &mut Cx) {
        let ev = self
            .clip
            .as_ref()
            .and_then(|c| c.events.get(self.index(cx, ids!(ev_events))));
        let detail = ev
            .map(|v| {
                format!(
                    "{} · {} · {}\n{}\n{}",
                    v["provider"].as_str().unwrap_or(""),
                    v["model"].as_str().unwrap_or(""),
                    v["timestamp"].as_str().unwrap_or(""),
                    v["stage"].as_str().unwrap_or(""),
                    v["data"].to_string()
                )
            })
            .unwrap_or_else(|| "No agent events recorded".into());
        self.label(cx, ids!(ev_event_detail), &detail);
    }
    fn frame(&mut self, cx: &mut Cx) -> Res<()> {
        let ci = self.index(cx, ids!(ev_camera));
        let Some(clip) = &mut self.clip else {
            return Ok(());
        };
        if clip.steps.is_empty() {
            self.label(cx, ids!(ev_clock), "No camera recording");
            self.label(cx, ids!(ev_trace), "");
            return Ok(());
        }
        let n = clip.steps.len();
        self.replay.set_len(n);
        let tick = clip.steps[self.replay.index];
        let sim_seconds = tick as f64 * clip.tick_ns as f64 / 1e9;
        if let Some(camera) = clip.cameras.get(ci) {
            let rgb = clip.rgb(self.replay.index, camera).map_err(msg)?;
            VideoPlayerWidgetRefExt::as_video_player(&self.view.widget(cx, ids!(ev_image)))
                .set_frame(
                    cx,
                    rgb.width() as usize,
                    rgb.height() as usize,
                    rgb.as_raw(),
                );
        }
        let unit = if clip.camera_frames > 0 {
            "frame"
        } else {
            "trace sample"
        };
        let phase = clip
            .phases
            .iter()
            .rposition(|p| p["tick"].as_u64().unwrap_or(u64::MAX) <= tick);
        let trace = clip.trace_at(tick).map_err(msg)?;
        if let Some(i) = phase {
            self.view
                .drop_down(cx, ids!(ev_phase))
                .set_selected_item(cx, i);
        }
        let trace=trace.map(|t|{
            let joints=t["joints"].as_array();
            if let Some(target)=t["target_joint"].as_str(){
                // Native engine trace: every joint position, and the commanded joint's target.
                let pair=joints.and_then(|j|j.iter().position(|name|name==target)).and_then(|i|Some((t["positions_rad"][i].as_f64()?,t["commanded"][i].as_f64()?)));
                let pair=pair.map(|(measured,commanded)|format!(" · {target} {measured:.4} / {commanded:.4} rad measured / commanded")).unwrap_or_default();
                return format!("Trace · step {tick} · {} joints{pair}",joints.map_or(0,Vec::len));
            }
            if t["both_feet_loaded"].is_boolean(){
                return format!("Trace · step {tick} · {} joints · both feet loaded {} · room collisions {} · joint excursion {:.5} rad",joints.map_or(0,Vec::len),t["both_feet_loaded"],t["collision_count"],t["max_joint_excursion_rad"].as_f64().unwrap_or_default());
            }
            let shoulder=joints.and_then(|j|j.iter().position(|name|name=="left_j2_pitch")).and_then(|i|Some((t["positions_rad"][i].as_f64()?,t["commanded"][i].as_f64()?)));
            let shoulder=shoulder.map(|(measured,target)|format!(" · left shoulder {measured:.3} / {target:.3} rad measured / commanded")).unwrap_or_default();
            format!("Trace · step {tick} · {} joints · wheels {} · tabletop {} · guard rejections {} · collisions {}{shoulder}",
                joints.map_or(0,Vec::len),t["wheel_supported"],t["tabletop_contact"],t["rejected_motor_writes"],t["collision_count"])
        }).unwrap_or_else(||"No robot trace at this time".into());
        self.label(cx, ids!(ev_trace), &trace);
        self.label(
            cx,
            ids!(ev_clock),
            &format!(
                "{:.2} s   ·   {unit} {} / {n}",
                sim_seconds,
                self.replay.index + 1
            ),
        );
        self.view
            .slider(cx, ids!(ev_scrub))
            .set_value(cx, self.replay.normalized());
        Ok(())
    }
    fn operation(&self, op: &str, data: Option<String>) -> Res<String> {
        let e = self.entry()?;
        let parsed: Value = data
            .as_deref()
            .map(serde_json::from_str)
            .transpose()
            .map_err(msg)?
            .unwrap_or(Value::Null);
        let out = match op {
            "annotate" => trial_revision::annotate(&e.batch, e.id(), &parsed).map_err(msg)?,
            "variant" => trial_revision::save_variant(&e.batch, e.id(), &parsed).map_err(msg)?,
            _ => return Err(format!("Unsupported trial operation: {op}")),
        };
        serde_json::to_string(&out).map_err(msg)
    }
    fn run(&mut self, cx: &mut Cx, variant: Option<String>) -> Res<()> {
        let e = self.entry()?;
        let (batch_dir, ctrl_path, task_path, runs) =
            trial_revision::create_derived_batch(&e.batch, e.id(), variant.as_deref())
                .map_err(msg)?;
        let ctrl_doc = read(&ctrl_path).map_err(msg)?;
        let robot_name = ctrl_doc["robot"].as_str().unwrap_or("Nano").to_owned();
        let robot_enum = if robot_name.eq_ignore_ascii_case("G1") {
            Robot::G1
        } else {
            Robot::Nano
        };
        let urdf_path = robot_enum.model();
        let first_run_id = runs.first().map(|(id, _)| id.clone());
        let bg_batch = batch_dir.clone();
        std::thread::spawn(move || {
            for (rid, _seed) in runs {
                let out_dir = bg_batch.join("trials").join(&rid);
                let req = dorobot_nexus_native::NativeSimRequest {
                    robot: robot_name.clone(),
                    urdf_path: urdf_path.clone(),
                    controller_path: ctrl_path.clone(),
                    fixture: "standard".into(),
                    out_dir: out_dir.clone(),
                    bound_scene_path: task_path.clone(),
                    env_path: None,
                    record_video: true,
                    record_fps: 10,
                    live_view: None,
                    cancel: None,
                    robot_trace: true,
                };
                let ok = dorobot_nexus_native::run_native_simulation(&req)
                    .map(|o| o.task_success)
                    .unwrap_or(false);
                if let Ok(mut m) = read(&out_dir.join("manifest.json")) {
                    m["status"] = json!(if ok { "completed" } else { "failed" });
                    let _ = fs::write(
                        out_dir.join("manifest.json"),
                        serde_json::to_vec_pretty(&m).unwrap_or_default(),
                    );
                }
            }
            if let Ok(mut bj) = read(&bg_batch.join("batch.json")) {
                bj["status"] = json!("completed");
                let _ = fs::write(
                    bg_batch.join("batch.json"),
                    serde_json::to_vec_pretty(&bj).unwrap_or_default(),
                );
            }
        });
        self.set(cx, ids!(ev_search), "");
        self.load(cx, first_run_id.as_deref())?;
        self.label(cx, ids!(ev_feedback), "Derived native run started");
        Ok(())
    }
    fn actions(&mut self, cx: &mut Cx, a: &Actions) -> Res<()> {
        macro_rules! click {
            ($id:ident) => {
                self.view.button(cx, ids!($id)).clicked(a)
            };
        }
        macro_rules! choose {
            ($id:ident) => {
                self.view.drop_down(cx, ids!($id)).selected(a).is_some()
            };
        }
        if click!(ev_refresh) || click!(ev_filter) {
            let id = self.entry().ok().map(|e| e.id().to_string());
            return self.load(cx, id.as_deref());
        }
        if choose!(ev_entries) {
            return self.select(cx, self.index(cx, ids!(ev_entries)));
        }
        if self.current.is_none() {
            return Ok(());
        }
        if click!(ev_options) {
            self.options_open = !self.options_open;
            self.view
                .widget(cx, ids!(ev_options_body))
                .set_visible(cx, self.options_open);
        }
        if click!(ev_json_toggle) {
            self.json_open = !self.json_open;
            self.view
                .widget(cx, ids!(ev_json_row))
                .set_visible(cx, self.json_open);
            self.view.button(cx, ids!(ev_json_toggle)).set_text(
                cx,
                if self.json_open { "Hide raw JSON" } else { "Edit raw JSON" },
            );
        }
        if click!(ev_meta_set) || click!(ev_meta_del) {
            let key = self.field(cx, ids!(ev_meta_key)).trim().to_owned();
            if key.is_empty() {
                return Err("Enter a metadata key".into());
            }
            let mut fields: Value = serde_json::from_str(&self.field(cx, ids!(ev_fields)))
                .unwrap_or_else(|_| json!({}));
            let obj = fields
                .as_object_mut()
                .ok_or("Metadata must be a JSON object")?;
            if click!(ev_meta_del) {
                obj.remove(&key);
            } else {
                let raw = self.field(cx, ids!(ev_meta_val)).trim().to_owned();
                let parsed = serde_json::from_str::<Value>(&raw).unwrap_or(Value::String(raw));
                obj.insert(key, parsed);
            }
            self.set(cx, ids!(ev_fields), &fields.to_string());
            self.sync_meta_summary(cx, &fields);
            self.label(cx, ids!(ev_feedback), "Metadata updated · click Save notes to persist");
        }
        if click!(ev_params_json_toggle) {
            self.params_json_open = !self.params_json_open;
            self.view
                .widget(cx, ids!(ev_params_json_row))
                .set_visible(cx, self.params_json_open);
            self.view.button(cx, ids!(ev_params_json_toggle)).set_text(
                cx,
                if self.params_json_open { "Hide raw JSON" } else { "Edit raw JSON" },
            );
        }
        if click!(ev_param_set) || click!(ev_param_del) {
            let key = self.field(cx, ids!(ev_param_key)).trim().to_owned();
            if key.is_empty() {
                return Err("Enter a runtime feature key".into());
            }
            let mut params: Value = serde_json::from_str(&self.field(cx, ids!(ev_params)))
                .unwrap_or_else(|_| json!([]));
            if click!(ev_param_del) {
                remove_runtime_feature(&mut params, &key)?;
            } else {
                set_runtime_feature(&mut params, &key, self.field(cx, ids!(ev_param_val)).trim())?;
            }
            self.set(cx, ids!(ev_params), &params.to_string());
            self.sync_param_summary(cx, &params);
            self.label(cx, ids!(ev_feedback), "Runtime feature updated · click Save As to save variant");
        }
        if choose!(ev_revisions) {
            self.revision(cx)?;
        }
        if choose!(ev_events) {
            self.history(cx);
        }
        if choose!(ev_object) || choose!(ev_axis) {
            self.position(cx);
        }
        if choose!(ev_variants) {
            self.variant_detail(cx);
        }
        let len = self.clip.as_ref().map_or(0, |c| c.steps.len());
        if choose!(ev_camera) {
            self.frame(cx)?;
        }
        if choose!(ev_phase) {
            if let Some(c) = &self.clip {
                if let Some(t) = c
                    .phases
                    .get(self.index(cx, ids!(ev_phase)))
                    .and_then(|p| p["tick"].as_u64())
                {
                    let idx = c.index_at(t);
                    self.replay.seek_index(idx);
                    self.frame(cx)?;
                }
            }
        }
        if let Some(v) = self.view.slider(cx, ids!(ev_scrub)).slided(a) {
            self.replay.seek_norm(v);
            self.frame(cx)?;
        }
        if click!(ev_back) || click!(ev_forward) {
            if click!(ev_back) {
                self.replay.step_back();
            } else {
                self.replay.step_forward();
            }
            self.view.button(cx, ids!(ev_play)).set_text(cx, "Play");
            self.frame(cx)?;
        }
        if click!(ev_play) && len > 0 {
            let playing = self.replay.toggle_play(Instant::now());
            self.view
                .button(cx, ids!(ev_play))
                .set_text(cx, if playing { "Pause" } else { "Play" });
            self.frame(cx)?;
        }
        if click!(ev_parent) {
            let id = self.entry()?.row["parent_run_id"]
                .as_str()
                .ok_or("No parent")?
                .to_string();
            self.set(cx, ids!(ev_search), "");
            self.load(cx, Some(&id))?;
        }
        if click!(ev_save_notes) {
            let e = self.entry()?;
            let id = e.id().to_string();
            let fields: Value =
                serde_json::from_str(&self.field(cx, ids!(ev_fields))).map_err(msg)?;
            let data = json!({"revision":e.notes["revision"],"name":self.field(cx,ids!(ev_name)),"notes":self.field(cx,ids!(ev_notes)),"tags":self.field(cx,ids!(ev_tags)).split(',').map(str::trim).filter(|s|!s.is_empty()).collect::<Vec<_>>(),"fields":fields});
            self.operation("annotate", Some(data.to_string()))?;
            self.load(cx, Some(&id))?;
            self.label(cx, ids!(ev_feedback), "Notes saved");
        }
        if click!(ev_save_variant) {
            let e = self.entry()?;
            let id = e.id().to_string();
            let item = &self.layout["scene"]["instances"][self.index(cx, ids!(ev_object))];
            let key = item["id"].as_str().ok_or("Choose an object")?;
            let axis = ["x", "y", "z"][self.index(cx, ids!(ev_axis))];
            let pos = self
                .field(cx, ids!(ev_position))
                .parse::<f64>()
                .map_err(|_| "Enter a position in metres")?;
            let raw = self.field(cx, ids!(ev_seed));
            let seeds = raw
                .split([',', ' '])
                .filter(|s| !s.is_empty())
                .map(str::parse::<u32>)
                .collect::<Result<Vec<_>, _>>()
                .map_err(|_| "Enter comma-separated unsigned seeds")?;
            let log_idx = self.index(cx, ids!(ev_logs));
            let parameters: Value =
                serde_json::from_str(&self.field(cx, ids!(ev_params))).map_err(msg)?;
            let mut data = json!({"name":self.field(cx,ids!(ev_variant_name)),"seeds":seeds,"parameters":parameters,"pose_edits":{},
                    "recording":{"robot_trace":log_idx%2==1,"agent_history":log_idx>=2},"record_cameras":self.index(cx,ids!(ev_capture))==0});
            if self.index(cx, ids!(ev_task_source)) == 1 {
                let (path, sha) = self
                    .prepared
                    .as_ref()
                    .ok_or("Prepare the revised scene and controller in Task first")?;
                data["prepared_controller"] = json!(path);
                data["prepared_sha256"] = json!(sha);
            }
            if item["position_m"][self.index(cx, ids!(ev_axis))].as_f64() != Some(pos) {
                data["pose_edits"][key][axis] = json!(pos);
            }
            self.operation("variant", Some(data.to_string()))?;
            self.load(cx, Some(&id))?;
            self.label(cx, ids!(ev_feedback), "Variant saved");
        }
        if click!(ev_original) {
            self.run(cx, None)?;
        }
        if click!(ev_edited) {
            let id = self
                .variants
                .get(self.index(cx, ids!(ev_variants)))
                .and_then(|v| v["id"].as_str())
                .ok_or("Save a variant first")?
                .into();
            self.run(cx, Some(id))?;
        }
        Ok(())
    }
    fn tick(&mut self, cx: &mut Cx) -> Res<()> {
        if !self.loaded {
            self.loaded = true;
            self.load(cx, None)?;
        }
        let interval = self.clip.as_ref().map_or(200, |c| c.interval_ms);
        if self.replay.advance(Instant::now(), interval) {
            if !self.replay.is_playing() {
                self.view.button(cx, ids!(ev_play)).set_text(cx, "Play");
            }
            self.frame(cx)?;
        }
        if self
            .next_poll
            .is_none_or(|t| t.elapsed() > Duration::from_secs(2))
        {
            self.next_poll = Some(Instant::now());
            if let Ok(e) = self.entry() {
                if matches!(e.row["status"].as_str(), Some("planned" | "running")) {
                    let row = file_or_null(&e.trial().join("manifest.json"));
                    if row["status"] != e.row["status"] {
                        let id = e.id().to_string();
                        self.load(cx, Some(&id))?;
                    }
                }
            }
        }
        Ok(())
    }
}
impl TrialEvidenceRef {
    /// The trial selected in the catalog, for the agent: its list label, then facts about it.
    pub fn selected_trial_brief(&self) -> Option<(String, Vec<(&'static str, String)>)> {
        let s = self.borrow()?;
        let entry = s.entry().ok()?;
        Some((
            entry.label(),
            vec![
                ("run_id", entry.id().to_owned()),
                ("batch", entry.batch_name.clone()),
                ("scene", entry.scene_name.clone()),
                ("instruction", entry.instruction.clone()),
                ("status", entry.row["status"].as_str().unwrap_or_default().to_owned()),
            ],
        ))
    }
    pub fn selected_scene_name(&self) -> Option<String> {
        let s = self.borrow()?;
        let entry = s.entry().ok()?;
        let name = entry.scene_name.trim();
        (!name.is_empty()).then(|| name.to_owned())
    }
    pub fn update(&self, cx: &mut Cx, workbench: &Workbench) {
        if let Some(mut s) = self.borrow_mut() {
            s.prepared = workbench
                .prepared
                .as_ref()
                .zip(workbench.prepared_digest())
                .map(|(p, h)| (p.clone(), h.to_string()));
            if let Err(e) = s.tick(cx) {
                s.label(cx, ids!(ev_feedback), &e);
            }
        }
    }
}
impl Widget for TrialEvidence {
    fn handle_event(&mut self, cx: &mut Cx, e: &Event, scope: &mut Scope) {
        if !self.view.visible {
            return;
        }
        let a = cx.capture_actions(|cx| self.view.handle_event(cx, e, scope));
        if let Err(e) = self.actions(cx, &a) {
            self.label(cx, ids!(ev_feedback), &e);
        }
        cx.extend_actions(a);
    }
    fn draw_walk(&mut self, cx: &mut Cx2d, scope: &mut Scope, walk: Walk) -> DrawStep {
        self.view.draw_walk(cx, scope, walk)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn runtime_features_are_edited_as_the_list_a_batch_stores() {
        // What Run > Experiments stores for a batch: a list of feature definitions.
        let mut features = json!([
            {"name": "light", "type": "number", "unit": "lux", "default": 0.5, "range": [0.2, 0.9], "binding": {"kind": "ambient"}}
        ]);
        assert_eq!(format_feature_summary(&features), "light = 0.5 lux (0.2 to 0.9)");
        assert_eq!(format_feature_summary(&json!([])), "Default runtime parameters");

        set_runtime_feature(&mut features, "gain", "1.5").unwrap();
        assert_eq!(features[1], json!({"name": "gain", "type": "number", "unit": "", "default": 1.5}));
        set_runtime_feature(&mut features, "steps", "3").unwrap();
        set_runtime_feature(&mut features, "guard", "true").unwrap();
        set_runtime_feature(&mut features, "profile", "compact").unwrap();
        assert_eq!(features[2]["type"], "integer");
        assert_eq!(features[3]["type"], "boolean");
        assert_eq!(features[4], json!({"name": "profile", "type": "enum", "unit": "", "default": "compact", "allowed_values": ["compact"]}));

        // Setting a feature the batch already has pins it: the value replaces the default and
        // the range goes, everything else stays.
        set_runtime_feature(&mut features, "light", "0.3").unwrap();
        assert_eq!(features[0], json!({"name": "light", "type": "number", "unit": "lux", "default": 0.3, "binding": {"kind": "ambient"}}));
        assert_eq!(features.as_array().unwrap().len(), 5);
        assert_eq!(
            format_feature_summary(&features),
            "light = 0.3 lux  ·  gain = 1.5  ·  steps = 3  ·  guard = true  ·  profile = compact"
        );

        remove_runtime_feature(&mut features, "gain").unwrap();
        assert_eq!(features.as_array().unwrap().len(), 4);
        assert_eq!(remove_runtime_feature(&mut features, "gain").unwrap_err(), "No runtime feature is named gain");
        assert_eq!(set_runtime_feature(&mut features, "gain", "").unwrap_err(), "Enter a number, true or false, or a word as the feature value");
        assert_eq!(set_runtime_feature(&mut features, "gain", "[1]").unwrap_err(), "Enter a number, true or false, or a word as the feature value");
        assert_eq!(set_runtime_feature(&mut json!({}), "gain", "1").unwrap_err(), "Runtime features must be a JSON list");
    }
}
