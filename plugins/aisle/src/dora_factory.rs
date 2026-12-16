//! Native AISLE Studio workspace pane for the Dora 0.4.1 Atomic Skill Factory.
//!
//! Lets operators browse all physics scenarios & frozen Dora Skill Packages, scrub 640×400 3D
//! simulation videos and keyframes, inspect anti-cheat audited `skill_node.py` + `dataflow.yml`,
//! replay frozen skills offline (0 LLM calls), trigger outer-loop Codex synthesis or 2× MP4
//! video export, and author new custom scenarios right inside AISLE Studio.

use crate::replay_scrubber::{ReplayCursor, ReplayScrubberAction, ReplayScrubberWidgetExt};
use dorobot_studio_core::{
    api::dora_factory::{
        self, DoraScenarioSummary, NewScenarioRequest, ScenarioTemplate,
    },
    i18n, runtime,
    ui::frame::{self, Themed},
    widgets::video_player::VideoPlayerWidgetExt,
};
use dorobot_studio_plugin::*;
use std::{
    io::{BufRead, BufReader},
    path::PathBuf,
    process::{Child, Command},
    sync::{
        atomic::{AtomicBool, Ordering},
        mpsc, Arc, Mutex,
    },
    time::Instant,
};

const COLOR_CHOICES: [&str; 6] = ["red", "green", "blue", "yellow", "cyan", "purple"];

script_mod! {
    use mod.prelude.widgets.*
    use mod.widgets.*
    mod.widgets.DoraFactoryPaneBase = #(DoraFactoryPane::register_widget(vm))
    let Card = mod.widgets.ux.Card{padding:14.0 spacing:8.0 flow:Down draw_bg +:{light:mod.widgets.ux.LIGHT border_radius:6.0}}
    let Bar = View{width:Fill height:Fit flow:Right spacing:6 align:Align{y:0.5}}
    let Section = Label{width:Fill text:"" draw_text +:{text_style:mod.widgets.ux.TEXT_META{}}}
    let Title = Label{width:Fill text:"" draw_text +:{text_style:mod.widgets.ux.TEXT_TITLE{}}}
    let Body = Label{width:Fill max_lines:0 text:""}
    let Field = TextInput{width:Fill height:32}
    let Tool = mod.widgets.ux.ToolButton{height:32 min_height:32}

    mod.widgets.DoraFactoryPane = set_type_default() do mod.widgets.DoraFactoryPaneBase{
        width:Fill height:Fill flow:Right spacing:12
        df_left := Card{width:376 height:Fill padding:0
            df_left_scroll := ScrollYView{width:Fill height:Fill flow:Down padding:14 spacing:8
                Bar{
                    df_title := Title{width:Fill text:"Dora Skill Factory"}
                    df_refresh := Tool{text:"Refresh"}
                }
                df_summary := Body{max_lines:3 text:""}
                Bar{
                    df_scenario_choice := AisleChoice{width:Fill draw_text +:{max_lines:1 text_overflow:Ellipsis}}
                }
                Section{text:"Nexus3D simulation server"}
                Bar{
                    df_arena_url := Field{text:"http://127.0.0.1:8766" empty_text:"http://127.0.0.1:8766"}
                    df_check_arena := Tool{text:"Check"}
                    df_start_arena := Tool{text:"Start"}
                }
                df_arena_status := Body{max_lines:2 text:""}
                Section{text:"Dora 0.4.1 Execution"}
                Bar{
                    df_replay_btn := mod.widgets.ux.PrimaryButton{width:Fill height:36 min_height:36 text:"Replay frozen skill"}
                    df_stop_btn := mod.widgets.ux.StopButton{height:36 min_height:36 text:"Stop"}
                }
                Bar{
                    df_codex_btn := Tool{width:Fill text:"Run Codex outer loop"}
                    df_mp4_btn := Tool{width:Fill text:"Export 2× MP4"}
                }
                Bar{
                    df_open_folder := Tool{width:Fill text:"Open skill folder"}
                    df_open_mp4 := Tool{width:Fill text:"Play 2× MP4"}
                }
                df_status := Body{max_lines:3 text:""}
                Section{text:"Physical Judge & Verification"}
                df_metrics := Body{max_lines:24 text:""}
                Section{text:"Task Instruction"}
                df_instruction := Body{max_lines:24 text:""}
                Bar{
                    df_builder_toggle := Tool{width:Fill text:"+ New custom scenario"}
                }
                df_builder_box := View{visible:false width:Fill height:Fit flow:Down spacing:6
                    Section{text:"Scenario ID"}
                    df_new_id := Field{empty_text:"e.g. 07_cyan_crate_push"}
                    Section{text:"Scenario Title"}
                    df_new_title := Field{empty_text:"Short scenario title"}
                    Bar{
                        df_new_template := AisleChoice{width:Fill draw_text +:{max_lines:1 text_overflow:Ellipsis}}
                    }
                    Bar{
                        Section{width:84 text:"Target color"}
                        df_new_color := AisleChoice{width:Fill draw_text +:{max_lines:1 text_overflow:Ellipsis}}
                    }
                    Section{text:"Custom instruction (optional)"}
                    df_new_instr := TextInput{width:Fill height:68 is_multiline:true empty_text:"Leave blank to use template default"}
                    df_create_btn := mod.widgets.ux.PrimaryButton{width:Fill height:36 min_height:36 text:"Save new scenario"}
                }
            }
        }
        df_right := Card{width:Fill height:Fill spacing:8
            Bar{
                df_tab_video := Tool{text:"Video & Keyframes"}
                df_tab_code := Tool{text:"Dora Skill Code"}
                df_tab_log := Tool{text:"Live Run Log"}
                df_right_meta := Section{width:Fill max_lines:1 text_overflow:Ellipsis text:""}
            }
            df_video_panel := View{width:Fill height:Fill flow:Down spacing:8
                df_kf_bar := Bar{
                    df_kf_0 := Tool{text:"Start"}
                    df_kf_1 := Tool{text:"Mid"}
                    df_kf_2 := Tool{text:"Final"}
                    df_kf_3 := Tool{text:"Top-down"}
                    df_kf_4 := Tool{text:"Robot Head"}
                }
                df_video_hint := Body{visible:false max_lines:3 text:""}
                df_player := VideoPlayer{width:Fill height:Fill}
                df_scrubber := ReplayScrubber{visible:false}
            }
            df_code_panel := ScrollYView{visible:false width:Fill height:Fill flow:Down padding:8
                df_code_text := Body{max_lines:0 text:""}
            }
            df_log_panel := ScrollYView{visible:false width:Fill height:Fill flow:Down padding:8
                df_log_text := Body{max_lines:0 text:"No Dora Factory run started yet."}
            }
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Default)]
enum RightTab {
    #[default]
    Video,
    Code,
    Log,
}

enum RunnerMsg {
    Log(String),
    Arena(Result<String, String>),
    Finished { ok: bool, summary: String },
}

#[derive(Script, ScriptHook, Widget)]
pub struct DoraFactoryPane {
    #[deref]
    view: View,
    #[rust]
    loaded: bool,
    #[rust]
    theme_rev: u64,
    #[rust]
    lang_rev: u64,
    #[rust]
    scenarios: Vec<DoraScenarioSummary>,
    #[rust]
    selected: usize,
    #[rust]
    right_tab: RightTab,
    #[rust]
    builder_open: bool,
    #[rust]
    new_template_idx: usize,
    #[rust]
    new_color_idx: usize,
    #[rust]
    arena_status: String,
    #[rust]
    status_note: String,
    #[rust]
    started: Option<Instant>,
    #[rust]
    log_lines: Vec<String>,
    #[rust]
    running: bool,
    #[rust]
    active_child: Arc<Mutex<Option<Child>>>,
    #[rust]
    owned_arena: Option<Child>,
    #[rust]
    cancel_flag: Arc<AtomicBool>,
    #[rust]
    rx: Option<mpsc::Receiver<RunnerMsg>>,
    #[rust]
    cursor: ReplayCursor,
    #[rust]
    cursor_key: Option<(String, usize)>,
    #[rust]
    shown_frame: Option<PathBuf>,
    #[rust]
    pinned_keyframe: Option<(String, PathBuf)>,
    #[rust]
    cached_code_id: Option<String>,
    #[rust]
    cached_code_text: String,
}

impl DoraFactoryPane {
    fn studio_root(&self) -> PathBuf {
        runtime::root()
    }

    fn current(&self) -> Option<&DoraScenarioSummary> {
        self.scenarios.get(self.selected)
    }

    fn reload_catalog(&mut self, cx: &mut Cx, keep_id: Option<&str>) {
        let root = self.studio_root();
        let prev_id = keep_id
            .map(str::to_owned)
            .or_else(|| self.current().map(|s| s.id.clone()));
        self.scenarios = dora_factory::list_scenarios(&root).unwrap_or_default();
        if let Some(id) = prev_id {
            if let Some(pos) = self.scenarios.iter().position(|s| s.id == id) {
                self.selected = pos;
            } else {
                self.selected = 0;
            }
        } else {
            self.selected = 0;
        }
        self.cached_code_id = None;
        self.shown_frame = None;
        self.pinned_keyframe = None;
        self.cursor_key = None;
        self.populate_dropdowns(cx);
    }

    fn populate_dropdowns(&mut self, cx: &mut Cx) {
        let zh = i18n::language() == i18n::Language::Chinese;
        let labels: Vec<String> = if self.scenarios.is_empty() {
            vec![if zh {
                "未发现 Dora 场景".into()
            } else {
                "No Dora scenarios found".into()
            }]
        } else {
            self.scenarios
                .iter()
                .map(|s| {
                    let badge = match &s.frozen {
                        Some(f) if !f.local_replay => if zh { "样例" } else { "Sample" },
                        Some(f) if f.passed => "✓",
                        Some(_) => "!",
                        None => "○",
                    };
                    format!("{badge} {} · {}", s.id, s.title)
                })
                .collect()
        };
        let dd = self.view.drop_down(cx, ids!(df_scenario_choice));
        dd.set_labels(cx, labels);
        if !self.scenarios.is_empty() {
            dd.set_selected_item(cx, self.selected.min(self.scenarios.len() - 1));
        }

        let tpl_labels: Vec<String> = ScenarioTemplate::ALL
            .iter()
            .map(|t| t.label(zh).to_owned())
            .collect();
        let tdd = self.view.drop_down(cx, ids!(df_new_template));
        tdd.set_labels(cx, tpl_labels);
        tdd.set_selected_item(cx, self.new_template_idx.min(ScenarioTemplate::ALL.len() - 1));

        let color_labels: Vec<String> = if zh {
            vec![
                "红 (Red)".into(),
                "绿 (Green)".into(),
                "蓝 (Blue)".into(),
                "黄 (Yellow)".into(),
                "青 (Cyan)".into(),
                "紫 (Purple)".into(),
            ]
        } else {
            vec![
                "Red".into(),
                "Green".into(),
                "Blue".into(),
                "Yellow".into(),
                "Cyan".into(),
                "Purple".into(),
            ]
        };
        let cdd = self.view.drop_down(cx, ids!(df_new_color));
        cdd.set_labels(cx, color_labels);
        cdd.set_selected_item(cx, self.new_color_idx.min(COLOR_CHOICES.len() - 1));
    }

    fn spawn_arena_probe(&mut self, cx: &mut Cx) {
        self.probe_after(cx, 1);
    }

    fn probe_after(&mut self, cx: &mut Cx, attempts: usize) {
        let url = self.view.text_input(cx, ids!(df_arena_url)).text();
        let (tx, rx) = mpsc::channel();
        // Reuse existing channel only if no active job is streaming.
        if !self.running {
            self.rx = Some(rx);
            std::thread::spawn(move || {
                let mut res = dora_factory::probe_arena_health(&url);
                for _ in 1..attempts {
                    if res.is_ok() { break; }
                    std::thread::sleep(std::time::Duration::from_millis(500));
                    res = dora_factory::probe_arena_health(&url);
                }
                let _ = tx.send(RunnerMsg::Arena(res));
                SignalToUI::set_ui_signal();
            });
        }
    }

    fn spawn_orchestrate_job(&mut self, cx: &mut Cx, label: String, extra_args: Vec<String>) {
        if self.running {
            return;
        }
        let arena_url = self.view.text_input(cx, ids!(df_arena_url)).text();
        let root = self.studio_root();
        let arg_refs: Vec<&str> = extra_args.iter().map(String::as_str).collect();
        let mut cmd = dora_factory::build_orchestrate_command(&root, &arena_url, &arg_refs);

        self.running = true;
        self.started = Some(Instant::now());
        self.right_tab = RightTab::Log;
        self.cancel_flag.store(false, Ordering::SeqCst);
        self.log_lines.clear();
        self.log_lines.push(format!("[studio] Starting {label} on {arena_url} ..."));
        self.status_note = format!("Running · {label}");

        let (tx, rx) = mpsc::channel();
        self.rx = Some(rx);
        let child_slot = Arc::clone(&self.active_child);
        let cancel_flag = Arc::clone(&self.cancel_flag);

        let zh = i18n::language() == i18n::Language::Chinese;
        std::thread::spawn(move || {
            let mut child = match cmd.spawn() {
                Ok(c) => c,
                Err(e) => {
                    let _ = tx.send(RunnerMsg::Finished {
                        ok: false,
                        summary: format!("Failed to launch orchestrate.py: {e}"),
                    });
                    SignalToUI::set_ui_signal();
                    return;
                }
            };
            let stdout = child.stdout.take();
            let stderr = child.stderr.take();
            if let Ok(mut guard) = child_slot.lock() {
                *guard = Some(child);
            }
            let tx_err = tx.clone();
            let err_thread = stderr.map(|err| {
                std::thread::spawn(move || {
                    for line in BufReader::new(err).lines().map_while(Result::ok) {
                        let _ = tx_err.send(RunnerMsg::Log(line));
                        SignalToUI::set_ui_signal();
                    }
                })
            });
            if let Some(out) = stdout {
                for line in BufReader::new(out).lines().map_while(Result::ok) {
                    let _ = tx.send(RunnerMsg::Log(line));
                    SignalToUI::set_ui_signal();
                }
            }
            if let Some(handle) = err_thread {
                let _ = handle.join();
            }
            let status = child_slot
                .lock()
                .ok()
                .and_then(|mut g| g.take())
                .and_then(|mut c| c.wait().ok());
            let cancelled = cancel_flag.load(Ordering::SeqCst);
            let ok = !cancelled && status.is_some_and(|s| s.success());
            let summary = if cancelled {
                if zh { "已停止 · 未完成".into() } else { format!("Stopped · {label}") }
            } else if ok {
                if zh { "已完成 · 通过".into() } else { format!("Completed · {label}") }
            } else {
                format!(
                    "未通过 · Failed (exit {:?}) · {label}",
                    status.and_then(|s| s.code())
                )
            };
            let _ = tx.send(RunnerMsg::Finished { ok, summary });
            SignalToUI::set_ui_signal();
        });
    }

    fn stop_active_job(&mut self) {
        self.cancel_flag.store(true, Ordering::SeqCst);
        if let Ok(mut guard) = self.active_child.lock() {
            if let Some(child) = guard.as_mut() {
                #[cfg(windows)]
                if child.try_wait().is_ok_and(|v| v.is_none()) {
                    use std::os::windows::process::CommandExt;
                    let _ = Command::new("taskkill.exe").creation_flags(0x08000000)
                        .args(["/T", "/F", "/PID"]).arg(child.id().to_string()).status();
                }
                let _ = child.kill();
            }
        }
    }

    fn drain_messages(&mut self, cx: &mut Cx) {
        let mut finished = false;
        let mut need_reload = false;
        if let Some(rx) = &self.rx {
            while let Ok(msg) = rx.try_recv() {
                match msg {
                    RunnerMsg::Log(line) => {
                        self.log_lines.push(line);
                        if self.log_lines.len() > 260 {
                            let drop_n = self.log_lines.len() - 260;
                            self.log_lines.drain(0..drop_n);
                        }
                    }
                    RunnerMsg::Arena(res) => match res {
                        Ok(ok) => self.arena_status = ok,
                        Err(err) => self.arena_status = err,
                    },
                    RunnerMsg::Finished { ok, summary } => {
                        self.running = false;
                        let secs = self.started.take().map(|t| t.elapsed().as_secs()).unwrap_or(0);
                        self.status_note = format!("{summary} · {:02}:{:02}", secs / 60, secs % 60);
                        self.log_lines.push(format!("[studio] {summary}"));
                        finished = true;
                        need_reload = true;
                        if ok { self.right_tab = RightTab::Video; }
                    }
                }
            }
        }
        if finished {
            self.rx = None;
            if need_reload {
                self.reload_catalog(cx, None);
            }
        }
    }

    fn sync_theme_and_lang(&mut self, cx: &mut Cx) {
        let light = frame::light_mode();
        let theme_rev = frame::theme_revision();
        if self.theme_rev != theme_rev {
            for (id, kind) in [
                (ids!(df_left) as &[LiveId], Themed::Bg),
                (ids!(df_right), Themed::Bg),
                (ids!(df_scenario_choice), Themed::Bg),
                (ids!(df_new_template), Themed::Bg),
                (ids!(df_new_color), Themed::Bg),
                (ids!(df_refresh), Themed::Both),
                (ids!(df_check_arena), Themed::Both),
                (ids!(df_start_arena), Themed::Both),
                (ids!(df_codex_btn), Themed::Both),
                (ids!(df_mp4_btn), Themed::Both),
                (ids!(df_open_folder), Themed::Both),
                (ids!(df_open_mp4), Themed::Both),
                (ids!(df_builder_toggle), Themed::Both),
                (ids!(df_tab_video), Themed::Both),
                (ids!(df_tab_code), Themed::Both),
                (ids!(df_tab_log), Themed::Both),
                (ids!(df_kf_0), Themed::Both),
                (ids!(df_kf_1), Themed::Both),
                (ids!(df_kf_2), Themed::Both),
                (ids!(df_kf_3), Themed::Both),
                (ids!(df_kf_4), Themed::Both),
            ] {
                let mut w = self.view.widget(cx, id);
                match kind {
                    Themed::Bg => script_apply_eval!(cx, w, { draw_bg +: { light: #(light) } }),
                    Themed::Text => script_apply_eval!(cx, w, { draw_text +: { light: #(light) } }),
                    Themed::Both => script_apply_eval!(cx, w, {
                        draw_bg +: { light: #(light) }
                        draw_text +: { light: #(light) }
                    }),
                }
            }
            self.theme_rev = theme_rev;
        }
        let lang_rev = i18n::language_revision();
        if self.lang_rev != lang_rev {
            self.lang_rev = lang_rev;
            self.populate_dropdowns(cx);
        }
    }

    pub fn sync(&mut self, cx: &mut Cx) {
        if !self.loaded {
            self.loaded = true;
            self.reload_catalog(cx, None);
            self.spawn_arena_probe(cx);
        }
        self.drain_messages(cx);
        self.sync_theme_and_lang(cx);

        let light = frame::light_mode();
        let zh = i18n::language() == i18n::Language::Chinese;
        let cases = self.scenarios.len();
        let local = self.scenarios.iter().filter_map(|s| s.frozen.as_ref())
            .filter(|f| f.local_replay).collect::<Vec<_>>();
        let tested = local.len();
        let passed = local.iter().filter(|f| f.passed).count();
        let summary_text = if zh {
            format!("Dora 0.4.1 · {cases} 个场景 · 本机测试 {tested} 个，{passed} 个通过")
        } else {
            format!("Dora 0.4.1 · {cases} scenarios · {tested} replayed locally, {passed} passed")
        };
        self.view.drop_down(cx, ids!(df_scenario_choice)).set_disabled(cx, self.running || cases == 0);
        self.view.label(cx, ids!(df_summary)).set_text(cx, &summary_text);
        let arena_lbl = if self.arena_status.is_empty() {
            if zh {
                "点击「检查」探测 Nexus3D 仿真服务".into()
            } else {
                "Click Check to probe the Nexus3D simulation server".into()
            }
        } else {
            self.arena_status.clone()
        };
        self.view.label(cx, ids!(df_arena_status)).set_text(cx, &arena_lbl);
        let status = if let Some(started) = self.started {
            let secs = started.elapsed().as_secs();
            let prefix = if zh { "运行中 · 已用时" } else { "Running · elapsed" };
            format!("{prefix} {:02}:{:02}", secs / 60, secs % 60)
        } else { self.status_note.clone() };
        self.view.label(cx, ids!(df_status)).set_text(cx, &status);

        self.view
            .widget(cx, ids!(df_builder_box))
            .set_visible(cx, self.builder_open);
        self.view.button(cx, ids!(df_builder_toggle)).set_text(
            cx,
            match (zh, self.builder_open) {
                (true, true) => "收起自定义场景生成器",
                (true, false) => "+ 新建自定义场景",
                (false, true) => "Hide scenario builder",
                (false, false) => "+ New custom scenario",
            },
        );

        if self.owned_arena.as_mut().is_some_and(|p| p.try_wait().ok().flatten().is_some()) {
            self.owned_arena = None;
        }
        let cur = self.current().cloned();
        let has_frozen = cur.as_ref().and_then(|s| s.frozen.as_ref()).is_some();
        let has_mp4 = cur
            .as_ref()
            .and_then(|s| s.frozen.as_ref())
            .and_then(|f| f.mp4_path.as_ref())
            .is_some();

        for (id, enabled) in [
            (ids!(df_replay_btn) as &[LiveId], has_frozen && !self.running),
            (ids!(df_codex_btn), cur.is_some() && !self.running),
            (ids!(df_mp4_btn), has_frozen && !self.running),
            (ids!(df_stop_btn), self.running),
            (ids!(df_open_folder), cur.is_some()),
            (ids!(df_open_mp4), has_mp4),
            (ids!(df_refresh), !self.running),
            (ids!(df_start_arena), !self.running && self.owned_arena.is_none()),
            (ids!(df_check_arena), !self.running),
            (ids!(df_create_btn), !self.running),
        ] {
            self.view.button(cx, id).set_enabled(cx, enabled);
        }

        // Left metrics + instruction text
        if let Some(sc) = &cur {
            self.view
                .label(cx, ids!(df_instruction))
                .set_text(cx, &sc.instruction);
            let metrics = if let Some(f) = &sc.frozen {
                let mut lines = Vec::new();
                let verdict = if f.local_replay {
                    match (zh, f.passed) {
                        (true, true) => "本机回放 · 通过", (true, false) => "本机回放 · 未通过",
                        (false, true) => "Local replay · passed", (false, false) => "Local replay · failed",
                    }
                } else if f.passed {
                    if zh { "样例已通过 · 本机未回放" } else { "Sample passed · not replayed locally" }
                } else if zh {
                    "✗ 未通过"
                } else {
                    "✗ FAILED"
                };
                let tilt_str = f
                    .tilt_deg
                    .map(|t| format!("{t:.2}°"))
                    .unwrap_or_else(|| "-".into());
                lines.push(format!(
                    "{verdict} · agent {} · round {}",
                    f.outer_agent, f.solved_on_round
                ));
                lines.push(format!(
                    "{:.2} s sim ({} ticks) · {} frames · {} contacts · tilt {}",
                    f.sim_time_s, f.ticks, f.video_frames, f.contacts_count, tilt_str
                ));
                if let Some(mp4) = &f.mp4_path {
                    lines.push(format!(
                        "2× MP4 · {}",
                        mp4.file_name().and_then(|s| s.to_str()).unwrap_or("video.mp4")
                    ));
                }
                for chk in &f.checks {
                    let icon = if chk.passed { "✓" } else { "✗" };
                    lines.push(format!("{icon} {}: {}", chk.name, chk.detail));
                }
                lines.join("\n")
            } else if zh {
                format!(
                    "○ 尚未冻结技能 · {} 个场景物体 · {} 项物理裁判规则\n点击「运行 Codex 外环」自动生成并验真。",
                    sc.object_count,
                    sc.predicate_names.len()
                )
            } else {
                format!(
                    "○ Not yet frozen · {} scene objects · {} judge predicates\nClick Run Codex outer loop to synthesize & verify.",
                    sc.object_count,
                    sc.predicate_names.len()
                )
            };
            self.view.label(cx, ids!(df_metrics)).set_text(cx, &metrics);
        } else {
            self.view.label(cx, ids!(df_metrics)).set_text(cx, "");
            self.view.label(cx, ids!(df_instruction)).set_text(cx, "");
        }

        // Right tabs visibility & highlights
        for (id, on) in [
            (ids!(df_tab_video) as &[LiveId], self.right_tab == RightTab::Video),
            (ids!(df_tab_code), self.right_tab == RightTab::Code),
            (ids!(df_tab_log), self.right_tab == RightTab::Log),
        ] {
            frame::sync_nav_button(cx, &self.view.widget(cx, id), on, light);
        }
        self.view
            .widget(cx, ids!(df_video_panel))
            .set_visible(cx, self.right_tab == RightTab::Video);
        self.view
            .widget(cx, ids!(df_code_panel))
            .set_visible(cx, self.right_tab == RightTab::Code);
        self.view
            .widget(cx, ids!(df_log_panel))
            .set_visible(cx, self.right_tab == RightTab::Log);

        // Sync Video & Keyframes viewer
        if self.right_tab == RightTab::Video {
            self.sync_video_panel(cx, cur.as_ref(), zh);
        } else if self.right_tab == RightTab::Code {
            self.sync_code_panel(cx, cur.as_ref(), zh);
        } else {
            let text = if self.log_lines.is_empty() {
                if zh {
                    "尚无运行日志。点击左侧「回放冻结技能」或「运行 Codex 外环」。".into()
                } else {
                    "No Dora Factory run started yet. Click Replay frozen skill or Run Codex outer loop.".into()
                }
            } else {
                self.log_lines.join("\n")
            };
            self.view.label(cx, ids!(df_log_text)).set_text(cx, &text);
            self.view.label(cx, ids!(df_right_meta)).set_text(
                cx,
                &format!("{} lines", self.log_lines.len()),
            );
        }
    }

    fn sync_code_panel(&mut self, cx: &mut Cx, cur: Option<&DoraScenarioSummary>, zh: bool) {
        let Some(sc) = cur else { return };
        if self.cached_code_id.as_deref() != Some(sc.id.as_str()) {
            self.cached_code_id = Some(sc.id.clone());
            self.cached_code_text = if let Some(f) = &sc.frozen {
                dora_factory::read_skill_source_bundle(f)
            } else {
                std::fs::read_to_string(&sc.scenario_path).unwrap_or_else(|_| {
                    if zh {
                        "未找到场景定义或冻结技能源码。".into()
                    } else {
                        "No frozen skill source yet.".into()
                    }
                })
            };
        }
        self.view
            .label(cx, ids!(df_code_text))
            .set_text(cx, &self.cached_code_text);
        self.view.label(cx, ids!(df_right_meta)).set_text(
            cx,
            if sc.frozen.is_some() {
                "Dora 0.4.1 · AST anti-cheat verified"
            } else {
                "Scenario JSON definition"
            },
        );
    }

    fn sync_video_panel(&mut self, cx: &mut Cx, cur: Option<&DoraScenarioSummary>, zh: bool) {
        let kf_ids: [&[LiveId]; 5] = [
            ids!(df_kf_0),
            ids!(df_kf_1),
            ids!(df_kf_2),
            ids!(df_kf_3),
            ids!(df_kf_4),
        ];
        let frozen = cur.and_then(|s| s.frozen.as_ref());
        let Some(f) = frozen else {
            for id in kf_ids {
                self.view.widget(cx, id).set_visible(cx, false);
            }
            self.view.widget(cx, ids!(df_scrubber)).set_visible(cx, false);
            self.view.widget(cx, ids!(df_video_hint)).set_visible(cx, true);
            self.view.label(cx, ids!(df_video_hint)).set_text(
                cx,
                if zh {
                    "该场景尚未冻结录制视频。点击左侧「运行 Codex 外环」生成并录制 3D 物理视频。"
                } else {
                    "No frozen simulation video yet. Click Run Codex outer loop to synthesize & record."
                },
            );
            self.view.video_player(cx, ids!(df_player)).clear(cx);
            self.shown_frame = None;
            return;
        };

        for (i, id) in kf_ids.iter().enumerate() {
            if let Some((lbl, _)) = f.keyframes.get(i) {
                self.view.widget(cx, id).set_visible(cx, true);
                self.view.button(cx, id).set_text(cx, lbl);
            } else {
                self.view.widget(cx, id).set_visible(cx, false);
            }
        }

        let sc_id = cur.map(|s| s.id.clone()).unwrap_or_default();
        let total = f.frames.len();
        let key = (sc_id, total);
        if self.cursor_key.as_ref() != Some(&key) {
            self.cursor.reset(total);
            if total > 0 {
                self.cursor.seek_index(total - 1);
            }
            self.cursor_key = Some(key);
            self.pinned_keyframe = None;
        } else {
            self.cursor.set_len(total);
            // Play full-frame recordings at 2x sim speed (~100 ms/frame for 5fps capture, 50 ms for 10fps).
            let step_ms = if total >= 250 && f.sim_time_s > 1.0 {
                ((f.sim_time_s * 500.0) / total as f64).round().clamp(33.0, 120.0) as u64
            } else if total > 10 {
                100
            } else {
                650
            };
            self.cursor.advance(Instant::now(), step_ms);
        }

        self.view.widget(cx, ids!(df_video_hint)).set_visible(cx, total == 0);
        self.view.widget(cx, ids!(df_scrubber)).set_visible(cx, total > 0);

        let (frame_to_show, caption) = if let Some((kf_label, kf_path)) = &self.pinned_keyframe {
            (
                Some(kf_path.clone()),
                format!("Keyframe · {kf_label} (640×400 Nexus3D)"),
            )
        } else if let Some(p) = f.frames.get(self.cursor.index) {
            (
                Some(p.clone()),
                if zh {
                    format!(
                        "帧 {} / {} · 2× 预览 · 仿真 {:.2} s",
                        self.cursor.index + 1,
                        total,
                        f.sim_time_s
                    )
                } else {
                    format!(
                        "frame {} / {} · 2× preview · {:.2} s sim",
                        self.cursor.index + 1,
                        total,
                        f.sim_time_s
                    )
                },
            )
        } else {
            (None, String::new())
        };

        if let Some(path) = frame_to_show {
            if self.shown_frame.as_ref() != Some(&path) {
                if let Ok((w, h, rgb)) = dorobot_nexus_native::load_rgb_frame(&path) {
                    self.view.video_player(cx, ids!(df_player)).set_frame(cx, w, h, &rgb);
                    self.shown_frame = Some(path);
                }
            }
        }
        self.view
            .replay_scrubber(cx, ids!(df_scrubber))
            .sync(cx, &self.cursor, &caption);
        self.view
            .label(cx, ids!(df_right_meta))
            .set_text(cx, &caption);
    }

    fn handle_panel_actions(&mut self, cx: &mut Cx, actions: &Actions) {
        if let Some(idx) = self
            .view
            .drop_down(cx, ids!(df_scenario_choice))
            .selected(actions)
        {
            if idx < self.scenarios.len() {
                self.selected = idx;
                self.status_note.clear();
                self.cached_code_id = None;
                self.shown_frame = None;
                self.pinned_keyframe = None;
                self.cursor_key = None;
            }
        }
        if let Some(idx) = self
            .view
            .drop_down(cx, ids!(df_new_template))
            .selected(actions)
        {
            self.new_template_idx = idx;
        }
        if let Some(idx) = self
            .view
            .drop_down(cx, ids!(df_new_color))
            .selected(actions)
        {
            self.new_color_idx = idx;
        }
        if self.view.button(cx, ids!(df_refresh)).clicked(actions) {
            self.reload_catalog(cx, None);
            self.spawn_arena_probe(cx);
        }
        if self.view.button(cx, ids!(df_check_arena)).clicked(actions) {
            self.spawn_arena_probe(cx);
        }
        if self.view.button(cx, ids!(df_start_arena)).clicked(actions) {
            let url = self.view.text_input(cx, ids!(df_arena_url)).text();
            match dora_factory::build_start_arena_command(&self.studio_root(), &url)
                .and_then(|mut c| c.spawn())
            {
                Ok(child) => {
                    self.owned_arena = Some(child);
                    self.arena_status = format!("Starting nano_sim_server at {url} ...");
                    self.probe_after(cx, 20);
                }
                Err(e) => {
                    self.arena_status = format!("Cannot start arena: {e}");
                }
            }
        }
        if self.view.button(cx, ids!(df_replay_btn)).clicked(actions) {
            if let Some(sc) = self.current().cloned() {
                self.spawn_orchestrate_job(
                    cx,
                    format!("Replay {}", sc.id),
                    vec!["--replay-skill".into(), sc.id],
                );
            }
        }
        if self.view.button(cx, ids!(df_codex_btn)).clicked(actions) {
            if let Some(sc) = self.current().cloned() {
                self.spawn_orchestrate_job(
                    cx,
                    format!("Codex outer loop · {}", sc.id),
                    vec!["--scenario".into(), sc.id],
                );
            }
        }
        if self.view.button(cx, ids!(df_mp4_btn)).clicked(actions) {
            if let Some(sc) = self.current().cloned() {
                self.spawn_orchestrate_job(
                    cx,
                    format!("Record 2× MP4 · {}", sc.id),
                    vec![
                        "--replay-skill".into(),
                        sc.id,
                        "--video-fps".into(),
                        "10".into(),
                        "--export-mp4".into(),
                        "--speed".into(),
                        "2.0".into(),
                    ],
                );
            }
        }
        if self.view.button(cx, ids!(df_stop_btn)).clicked(actions) {
            self.stop_active_job();
        }
        if self.view.button(cx, ids!(df_open_folder)).clicked(actions) {
            if let Some(sc) = self.current() {
                let target = sc
                    .frozen
                    .as_ref()
                    .map(|f| f.skill_dir.clone())
                    .unwrap_or_else(|| dora_factory::scenarios_dir(&self.studio_root()));
                let _ = Command::new(if cfg!(windows) { "explorer.exe" } else if cfg!(target_os="macos") { "open" } else { "xdg-open" }).arg(target).spawn();
            }
        }
        if self.view.button(cx, ids!(df_open_mp4)).clicked(actions) {
            if let Some(mp4) = self
                .current()
                .and_then(|s| s.frozen.as_ref())
                .and_then(|f| f.mp4_path.as_ref())
            {
                let _ = Command::new(if cfg!(windows) { "explorer.exe" } else if cfg!(target_os="macos") { "open" } else { "xdg-open" }).arg(mp4).spawn();
            }
        }
        if self.view.button(cx, ids!(df_builder_toggle)).clicked(actions) {
            self.builder_open = !self.builder_open;
        }
        if self.view.button(cx, ids!(df_create_btn)).clicked(actions) {
            let req = NewScenarioRequest {
                id: self.view.text_input(cx, ids!(df_new_id)).text(),
                title: self.view.text_input(cx, ids!(df_new_title)).text(),
                template: ScenarioTemplate::from_index(self.new_template_idx),
                target_color: COLOR_CHOICES
                    .get(self.new_color_idx)
                    .copied()
                    .unwrap_or("red")
                    .to_owned(),
                instruction: self.view.text_input(cx, ids!(df_new_instr)).text(),
            };
            match dora_factory::create_custom_scenario(&self.studio_root(), &req) {
                Ok(path) => {
                    let created_id = dora_factory::sanitize_scenario_id(&req.id);
                    self.status_note = format!("Saved scenario → {}", path.display());
                    self.builder_open = false;
                    self.view.text_input(cx, ids!(df_new_id)).set_text(cx, "");
                    self.view.text_input(cx, ids!(df_new_title)).set_text(cx, "");
                    self.view.text_input(cx, ids!(df_new_instr)).set_text(cx, "");
                    self.reload_catalog(cx, Some(&created_id));
                }
                Err(e) => {
                    self.status_note = format!("Cannot save scenario: {e}");
                }
            }
        }

        for (id, tab) in [
            (ids!(df_tab_video) as &[LiveId], RightTab::Video),
            (ids!(df_tab_code), RightTab::Code),
            (ids!(df_tab_log), RightTab::Log),
        ] {
            if self.view.button(cx, id).clicked(actions) {
                self.right_tab = tab;
            }
        }

        let kf_ids: [&[LiveId]; 5] = [
            ids!(df_kf_0),
            ids!(df_kf_1),
            ids!(df_kf_2),
            ids!(df_kf_3),
            ids!(df_kf_4),
        ];
        for (i, id) in kf_ids.iter().enumerate() {
            if self.view.button(cx, id).clicked(actions) {
                if let Some((lbl, p)) = self
                    .current()
                    .and_then(|s| s.frozen.as_ref())
                    .and_then(|f| f.keyframes.get(i))
                    .cloned()
                {
                    self.cursor.pause();
                    self.pinned_keyframe = Some((lbl, p));
                }
            }
        }

        match self
            .view
            .replay_scrubber(cx, ids!(df_scrubber))
            .action(actions)
        {
            ReplayScrubberAction::Seek(v) => {
                self.pinned_keyframe = None;
                self.cursor.pause();
                self.cursor.seek_norm(v);
            }
            ReplayScrubberAction::TogglePlay => {
                self.pinned_keyframe = None;
                self.cursor.toggle_play(Instant::now());
            }
            ReplayScrubberAction::StepBack => {
                self.pinned_keyframe = None;
                self.cursor.step_back();
            }
            ReplayScrubberAction::StepForward => {
                self.pinned_keyframe = None;
                self.cursor.step_forward();
            }
            ReplayScrubberAction::None => {}
        }
    }
}

impl DoraFactoryPaneRef {
    pub fn update(&self, cx: &mut Cx) {
        if let Some(mut inner) = self.borrow_mut() {
            inner.sync(cx);
        }
    }
}

impl Widget for DoraFactoryPane {
    fn handle_event(&mut self, cx: &mut Cx, event: &Event, scope: &mut Scope) {
        if !self.view.visible {
            return;
        }
        let actions = cx.capture_actions(|cx| self.view.handle_event(cx, event, scope));
        self.handle_panel_actions(cx, &actions);
    }

    fn draw_walk(&mut self, cx: &mut Cx2d, scope: &mut Scope, walk: Walk) -> DrawStep {
        self.view.draw_walk(cx, scope, walk)
    }
}


impl Drop for DoraFactoryPane {
    fn drop(&mut self) {
        if self.running { self.stop_active_job(); }
        if let Some(mut arena) = self.owned_arena.take() {
            let _ = arena.kill();
            let _ = arena.wait();
        }
    }
}
