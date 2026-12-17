mod agent_context;
mod agent_onboarding;
mod agent_panel;
mod approval_modal;

use agent_onboarding::{AgentOnboardingPaneWidgetRefExt, OnboardingAction};
use agent_panel::{AgentFeedItem, AgentPaneAction, AgentPaneWidgetRefExt};
use approval_modal::{ApprovalModalAction, ApprovalModalWidgetRefExt, PendingApprovalView};
#[cfg(unix)]
use dorobot_agent_bridge::ControlSocketServer;
use dorobot_agent_bridge::{
    probe_all_runtimes, serve_env_mcp_stdio, types::AccountPreference, write_owner_only_file,
    AgentControllable, AgentError, AgentOrigin, AgentPolicy, ApprovalState, BridgeCredentials,
    BridgeEvent, ChatItem, ChatModel, HostSecurityDispatcher, LocalAgentProfile, PreviewStatus,
    ProviderProbe, RuntimeKind, SafetyTier, ToolRunStatus,
};
use dorobot_plugin_aisle::{
    scene_editor::SceneEditorPaneWidgetRefExt, task_binding::TaskBindingWidgetRefExt,
    trial_evidence::TrialEvidenceWidgetRefExt, AislePlugin,
};
use dorobot_studio_core::{
    api::{
        aisle::{
            Action as AisleAction, Planner as AislePlanner, Robot,
            MIN_ENV_OBJECT_EXTENT_M, REFERENCE as AISLE_REFERENCE,
        },
        files::FileBackend,
        Backend, Intent, Screen,
    },
    i18n::{self, Language, Localizer},
    playback_controls::PlaybackAction,
    preferences,
    studio_state::{AgentSessionRecord, StudioControlBus},
    ui::{frame, play::PlayScreenWidgetRefExt},
    widgets::timeline::TimelineAction,
};
use dorobot_studio_plugin::{PanelContext, PluginRegistry};
use makepad_widgets::*;
use std::sync::{mpsc, Arc};

app_main!(App, font_assets: [INTER_FONT_ASSET], configure: |_cx: &mut Cx| {
    if std::env::args().any(|a| a == "--mcp-bridge") {
        let code = match serve_env_mcp_stdio() {
            Ok(()) => 0,
            Err(err) => {
                eprintln!("aisle-studio --mcp-bridge error: {err}");
                1
            }
        };
        std::process::exit(code);
    }
});

/// How far an action the in-app agent asks for by name reaches, for the operator's safety
/// policy. Scene edits and the hardware preflight are judged again by the host dispatcher.
fn native_action_tier(op: &str) -> SafetyTier {
    match op {
        "highlight_joint" | "diagnose_evidence" => SafetyTier::ReadOnly,
        "prepare_task" | "start_simulation" | "run_dual_transfer" | "repair_and_rerun" | "run_aisle_loop" => {
            SafetyTier::ComputeJob
        }
        "hardware_preflight" => SafetyTier::RequiresHumanApproval,
        _ => SafetyTier::DraftMutation,
    }
}

/// What the operator's policy means for the agent, said to the agent itself.
fn policy_prompt_note(profile: &LocalAgentProfile, cwd: &std::path::Path) -> String {
    match profile.policy {
        AgentPolicy::ReadOnlyAdvisor => " The operator's policy is READ-ONLY: inspect, explain and diagnose only. Do not emit actions that change or start anything; AISLE Studio refuses them.".to_owned(),
        AgentPolicy::FullAccess if profile.runtime == RuntimeKind::Codex => format!(
            " The operator has granted FULL ACCESS: when the request needs it you may run shell commands, edit files under {} and use the network without asking. Changes to the Studio itself still go through AISLE_ACTION lines. Hardware and release sign-off always wait for the operator.",
            cwd.display()
        ),
        AgentPolicy::FullAccess => " The operator has granted FULL ACCESS to AISLE Studio: actions apply without confirmation. Hardware and release sign-off always wait for the operator.".to_owned(),
        _ => String::new(),
    }
}

/// The agent conversation as it is kept between sessions (`agent-sessions/<id>.json`).
/// Rows hold English source text; the panel translates when it draws.
fn chat_from_feed(feed: &[AgentFeedItem]) -> Vec<ChatItem> {
    // The last rows are what the panel can usefully show again.
    let start = feed.len().saturating_sub(500);
    feed[start..]
        .iter()
        .map(|item| match item {
            // A user row has no speaker of its own: the slot keeps where it was sent from.
            AgentFeedItem::User { text, context } => ChatItem::Message {
                role: "user".into(),
                speaker: (!context.is_empty()).then(|| context.clone()),
                text: text.clone(),
                turn_id: String::new(),
            },
            AgentFeedItem::Assistant { speaker, text } => ChatItem::Message {
                role: "assistant".into(),
                speaker: Some(speaker.clone()),
                text: text.clone(),
                turn_id: String::new(),
            },
            AgentFeedItem::Tool { name, detail, warn } => ChatItem::Tool {
                call_id: String::new(),
                name: name.clone(),
                status: if *warn { ToolRunStatus::Failed } else { ToolRunStatus::Done },
                detail: detail.clone(),
            },
            AgentFeedItem::Preview { summary, applied } => ChatItem::StagePreview {
                tx_id: String::new(),
                summary: summary.clone(),
                affected_ids: Vec::new(),
                status: if *applied { PreviewStatus::Applied } else { PreviewStatus::Pending },
            },
            AgentFeedItem::Approval { request_id, title, status } => ChatItem::Approval {
                id: request_id.clone(),
                tool: title.clone(),
                title: title.clone(),
                // The outcome in words, as the row showed it.
                args_summary: status.clone(),
                state: match status.as_str() {
                    "Waiting for operator" => ApprovalState::Waiting,
                    "Approved once" | "Approved, not run" => ApprovalState::Approved,
                    "Denied by operator" => ApprovalState::Denied,
                    _ => ApprovalState::Cancelled,
                },
            },
        })
        .collect()
}

/// The rows the panel shows for a conversation from an earlier session. They are history:
/// a change applied then comes back without its Undo button (that undo belonged to that
/// session's editor), and a request nobody decided comes back as closed, not as waiting.
fn feed_from_chat(items: &[ChatItem]) -> Vec<AgentFeedItem> {
    items
        .iter()
        .filter_map(|item| match item {
            ChatItem::Message { role, speaker, text, .. } if role == "user" => {
                Some(AgentFeedItem::User { text: text.clone(), context: speaker.clone().unwrap_or_default() })
            }
            ChatItem::Message { speaker, text, .. } => Some(AgentFeedItem::Assistant {
                speaker: speaker.clone().unwrap_or_else(|| "Studio Agent".into()),
                text: text.clone(),
            }),
            ChatItem::Tool { name, status, detail, .. } => Some(AgentFeedItem::Tool {
                name: name.clone(),
                detail: detail.clone(),
                warn: *status == ToolRunStatus::Failed,
            }),
            ChatItem::StagePreview { summary, status, .. } => Some(AgentFeedItem::Tool {
                name: if *status == PreviewStatus::Applied { "Applied" } else { "Preview" }.into(),
                detail: summary.clone(),
                warn: false,
            }),
            ChatItem::Approval { id, tool, args_summary, state, .. } => Some(AgentFeedItem::Approval {
                request_id: id.clone(),
                title: tool.clone(),
                status: match state {
                    ApprovalState::Waiting => "Closed without a decision".into(),
                    _ if !args_summary.is_empty() => args_summary.clone(),
                    ApprovalState::Approved => "Approved once".into(),
                    ApprovalState::Denied => "Denied by operator".into(),
                    _ => "Timed out (denied)".into(),
                },
            }),
            _ => None,
        })
        .collect()
}

/// Input that belongs to the approval sheet alone while it is on screen.
fn approval_sheet_owns(event: &Event) -> bool {
    matches!(
        event,
        Event::MouseDown(_)
            | Event::MouseMove(_)
            | Event::MouseUp(_)
            | Event::TouchUpdate(_)
            | Event::LongPress(_)
            | Event::Scroll(_)
            | Event::Pinch(_)
            | Event::KeyDown(_)
            | Event::KeyUp(_)
            | Event::TextInput(_)
            | Event::TextRangeReplace(_)
            | Event::TextCopy(_)
            | Event::TextCut(_)
            | Event::ImeAction(_)
            | Event::Drag(_)
            | Event::Drop(_)
            | Event::MacosMenuCommand(_)
    )
}

fn preferences_path() -> std::path::PathBuf {
    dorobot_studio_core::runtime::user_data().join("preferences.json")
}

fn agent_profile_path() -> std::path::PathBuf {
    dorobot_studio_core::runtime::user_data().join("agent_profile.json")
}

fn load_agent_profile(probes: &[ProviderProbe]) -> (LocalAgentProfile, AccountPreference) {
    if let Ok(bytes) = std::fs::read(agent_profile_path()) {
        if let Ok(mut profile) = serde_json::from_slice::<LocalAgentProfile>(&bytes) {
            let preference = if profile.connected {
                AccountPreference::Selected
            } else {
                AccountPreference::Disconnected
            };
            profile.connected = false;
            return (profile, preference);
        }
    }
    // Auto-select the first locally installed CLI runtime (Codex -> Claude -> Octos)
    // matching Hagency Desktop's local-first onboarding model.
    let first_installed = RuntimeKind::ALL
        .into_iter()
        .find(|rt| probes.iter().any(|p| p.runtime == *rt && p.installed));
    let runtime = first_installed.unwrap_or(RuntimeKind::Codex);
    let models = agent_onboarding::runtime_models(runtime, probes);
    let default_model = models
        .first()
        .map(|(id, _)| id.clone())
        .unwrap_or_else(|| "gpt-5.4".into());
    (
        LocalAgentProfile {
            runtime,
            model_or_profile: default_model,
            connected: false,
            ..LocalAgentProfile::default()
        },
        AccountPreference::FirstVerified,
    )
}

fn save_agent_profile(profile: &LocalAgentProfile) -> std::io::Result<()> {
    let path = agent_profile_path();
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent)?;
    }
    let json = serde_json::to_string_pretty(profile).map_err(std::io::Error::other)?;
    std::fs::write(path, json)
}

/// How the runtime of a turn is confined, as it is written to the audit log.
fn turn_sandbox_label(runtime: RuntimeKind, policy: AgentPolicy, yolo: bool) -> &'static str {
    match runtime {
        RuntimeKind::Codex if policy.unrestricted_runtime() || yolo => "no sandbox",
        RuntimeKind::Codex => "read-only sandbox",
        _ if yolo => "YOLO (bypass permissions)",
        _ => "runtime's own sandbox",
    }
}

fn load_preferences() -> preferences::Session {
    let mut prefs = preferences::load(&preferences_path()).unwrap_or_else(|| preferences::Session {
        dark: true,
        language: Language::English,
        ..Default::default()
    });
    if std::env::args().any(|a| a == "--light") {
        prefs.dark = false;
    } else if std::env::args().any(|a| a == "--dark") {
        prefs.dark = true;
    }
    prefs
}

script_mod! {
    use mod.prelude.widgets.*
    use mod.widgets.*
    let PagesGroundBase = View{
        width: Fill height: Fill flow: Overlay show_bg: true
        draw_bg +: {
            light: instance(0.0)
            pixel: fn() { return mix(#x18191D, #xF2F2F7, self.light) }
        }
    }
    startup() do #(App::script_component(vm)){
        ui: Root{
            main_window := Window{
                window.title: "AISLE Studio"
                window.inner_size: vec2(1280, 800)
                window.caption_bar_height_override: 48.0
                pass.clear_color: #(if frame::light_mode() > 0.5 { vec4(0.949, 0.949, 0.969, 1.0) } else { vec4(0.094, 0.098, 0.114, 1.0) })
                caption_bar +: {
                    height: 48
                    draw_bg +: {
                        light: instance(0.0)
                        pixel: fn(){
                            let base = mix(#x202227, #xF6F7F9, self.light)
                            let border = mix(#x2B2E36, #xE2E5EB, self.light)
                            let t = step(self.rect_size.y - 1.0, self.pos.y * self.rect_size.y)
                            return mix(base, border, t)
                        }
                    }
                    caption_label +: { visible: false }
                    header := View{
                        width: Fill height: Fill flow: Right align: Align{y: 0.5}
                        padding: Inset{left: 14 right: 14}
                        spacing: 4
                        header_left := View{width:Fill height:Fill flow:Right align:Align{y:0.5}
                            caption_window_gap := View{visible: false width: 64 height: 1}
                            brand := Label{width:Fit max_lines:1 text:"AISLE Studio" draw_text +:{
                                light: instance(0.0)
                                text_style:mod.widgets.ux.FONT_BOLD{font_size:13.5}
                                get_color: fn() { return mix(#xE7EAF0, #x1C1E23, self.light) }
                            }}
                        }
                        tabs := View{
                            width: Fit height: 46 flow: Right spacing: 2 padding: 0
                            align: Align{y:0.5}
                        }
                        header_right := View{width:Fill height:Fill flow:Right spacing:6 align:Align{x:1.0 y:0.5}
                            shell_stop_all := mod.widgets.ux.StopButton{height:28 min_height:28 padding:Inset{left:10 right:10} text:"Stop All" visible:false}
                            agent_setup_btn := mod.widgets.ux.ToolButton{height:28 min_height:28 padding:Inset{left:9 right:9} text:"⚙ Agent setup" a11y_name:"Local Agent Onboarding"}
                            agent_toggle_btn := mod.widgets.ux.AgentPillButton{text:"Agent ⌘J" a11y_name:"Toggle Studio Agent panel"}
                            back := mod.widgets.ux.ToolButton{height:28 min_height:28 padding:Inset{left:10 right:10} text:"Back to evidence" visible:false}
                            lang_toggle := mod.widgets.ux.ToolButton{height:28 min_height:28 padding:Inset{left:9 right:9} text:"中文" a11y_name:"Switch language"}
                            theme_toggle := mod.widgets.ux.ToolButton{height:28 min_height:28 padding:Inset{left:9 right:9} text:"Light" a11y_name:"Toggle theme"}
                        }
                    }
                }
                body +: {
                    flow: Overlay
                    shell_column := View{
                        width: Fill height: Fill flow: Down spacing: 0
                        shell_split := View{
                            width: Fill height: Fill flow: Right spacing: 0
                            workspace_stack := View{
                                width: Fill height: Fill flow: Overlay
                                pages := PagesGroundBase{draw_bg +: {light: mod.widgets.ux.LIGHT}}
                                page_play := PlayScreen{width: Fill height: Fill visible: false}
                                agent_onboarding_slot := View{
                                    visible: false width: Fill height: Fill
                                    agent_onboarding := AgentOnboardingPane{width: Fill height: Fill}
                                }
                            }
                            agent_pane_slot := View{
                                visible: false width: 400 height: Fill
                                agent_pane := AgentPane{width: Fill height: Fill}
                            }
                        }
                        studio_status_bar := mod.widgets.ux.StatusStrip{
                            draw_bg +: {light: mod.widgets.ux.LIGHT}
                            shell_status := mod.widgets.ux.StatusHint{width: Fit text:"Ready"}
                            shell_agent_dot := mod.widgets.ux.StatusHint{width: Fill text:""}
                            mod.widgets.ux.KeyCap{mod.widgets.ux.KeyName{text:"⌘1–6"}}
                            mod.widgets.ux.StatusHint{text:"Tabs"}
                            mod.widgets.ux.KeyCap{mod.widgets.ux.KeyName{text:"⌘J"}}
                            mod.widgets.ux.StatusHint{text:"Agent"}
                            mod.widgets.ux.KeyCap{mod.widgets.ux.KeyName{text:"⌘⇧L"}}
                            mod.widgets.ux.StatusHint{text:"Theme"}
                            shell_context := mod.widgets.ux.StatusHint{text:""}
                        }
                    }
                    approval_modal_slot := View{
                        visible: false width: Fill height: Fill
                        approval_modal := ApprovalModal{width: Fill height: Fill}
                    }
                }
            }
        }
    }
}

fn registry() -> PluginRegistry {
    let mut pages = PluginRegistry::default();
    pages.register(Box::new(AislePlugin)).expect("AISLE pages");
    pages.select("aisle_robot").expect("Robot page");
    pages
}

fn backend() -> FileBackend {
    FileBackend::new(dorobot_studio_core::runtime::user_data().join("datasets"))
}

fn localize_shell_status(lang: Language, raw: &str) -> String {
    if lang != Language::Chinese {
        return raw.to_owned();
    }
    if raw == "Ready" {
        return "就绪".to_owned();
    }
    let parts: Vec<&str> = raw.split(" · ").collect();
    if parts.len() >= 2 {
        let translated: Vec<String> = parts
            .into_iter()
            .map(|p| match p.trim() {
                "Completed" => "已完成".to_owned(),
                "Running" => "运行中".to_owned(),
                "Preparing" => "生成中".to_owned(),
                "Failed" => "失败".to_owned(),
                "scene" => "模型检查".to_owned(),
                "prepare" => "控制器生成".to_owned(),
                "run" => "仿真运行".to_owned(),
                "export" => "数据集导出".to_owned(),
                other => i18n::text(lang, other),
            })
            .collect();
        return translated.join(" · ");
    }
    i18n::text(lang, raw)
}

#[derive(Clone, Copy, Default, PartialEq, Eq)]
enum TaskView {
    #[default]
    Controller,
    Scene,
    Skills,
}

#[derive(Script, ScriptHook)]
struct App {
    #[live]
    ui: WidgetRef,
    #[rust(registry())]
    pages: PluginRegistry,
    #[rust(backend())]
    backend: FileBackend,
    #[rust]
    timer: Timer,
    #[rust]
    replay: bool,
    #[rust]
    last_tick: Option<std::time::Instant>,
    #[rust]
    last_idle_model_sync: Option<std::time::Instant>,
    #[rust]
    task_view: TaskView,
    #[rust]
    modeling_layout: bool,
    #[rust]
    composer_chrome: Option<bool>,
    #[rust]
    started: bool,
    #[rust(true)]
    dark: bool,
    #[rust]
    language: Language,
    #[rust]
    localizer: Localizer,
    #[rust]
    applied_theme_rev: u64,
    #[rust]
    bound_robot: Option<Robot>,
    #[rust]
    bound_status: Option<(String, String)>,
    #[rust]
    bound_digest: Option<String>,
    #[rust(1280.0)]
    window_width: f64,
    /// How the header is laid out now: 0 tabs centred, 1 tabs moved left, 2 short brand, 3 no brand.
    #[rust]
    header_fit: u8,
    #[rust]
    brand_full_w: f64,
    #[rust]
    header_lead: f64,
    /// The conversation as last written to the session file.
    #[rust]
    persisted_feed: Vec<AgentFeedItem>,
    #[rust]
    onboarding_open: bool,
    #[rust]
    onboarding_advanced: bool,
    /// Edits made on the Agent setup page. They become `agent_profile` on Save and are dropped
    /// on Cancel / Back, so the policy shown in the agent panel is always the one enforced.
    #[rust]
    onboarding_draft: Option<LocalAgentProfile>,
    /// The agent panel was asked for while the Scene editor is in fullscreen modeling.
    #[rust]
    agent_in_modeling: bool,
    /// Give the agent prompt the keyboard as soon as it has been drawn.
    #[rust]
    focus_agent_input: bool,
    #[rust]
    agent_open_override: Option<bool>,
    #[rust]
    agent_dock_bottom: bool,
    #[rust]
    applied_dock_bottom: bool,
    #[rust]
    agent_profile: LocalAgentProfile,
    #[rust]
    account_preference: AccountPreference,
    #[rust]
    provider_probes: Vec<ProviderProbe>,
    #[rust]
    agent_feed: Vec<AgentFeedItem>,
    #[rust]
    pending_approval: Option<PendingApprovalView>,
    #[rust]
    approval_started: Option<std::time::Instant>,
    #[rust]
    agent_rx: Option<mpsc::Receiver<BridgeEvent>>,
    /// The agent turn in flight: the switch that ends it, and whether its thread has finished.
    #[rust]
    turn_live: Option<(dorobot_agent_bridge::TurnStop, Arc<std::sync::atomic::AtomicBool>)>,
    /// The policy, runtime, and YOLO mode the last turn was started under: they decided its
    /// sandbox, and they are what its audit entries state, whatever is saved in Agent setup meanwhile.
    #[rust]
    turn_started_under: Option<(AgentPolicy, RuntimeKind, bool)>,
    #[rust]
    account_checks: Vec<(RuntimeKind, mpsc::Receiver<ProviderProbe>)>,
    #[rust]
    agent_streaming_active: bool,
    #[rust]
    pending_native_actions: Vec<serde_json::Value>,
    #[rust]
    turn_dispatched_actions: Vec<serde_json::Value>,
    #[rust]
    aisle_loop_stage: u8,
    #[rust]
    aisle_loop_prev_prepared: Option<std::path::PathBuf>,
    #[rust]
    aisle_loop_prev_selected: Option<std::path::PathBuf>,
    #[rust]
    control_bus: Option<Arc<StudioControlBus>>,
    #[rust]
    security_dispatcher: Option<Arc<HostSecurityDispatcher>>,
    #[rust]
    bridge_creds: Option<BridgeCredentials>,
    #[cfg(unix)]
    #[rust]
    control_server: Option<ControlSocketServer>,
    #[rust]
    external_mcp_active: bool,
    #[rust]
    last_synced_scene_rev: u64,
    #[rust]
    last_stop_counter: u64,
    #[rust]
    nexus_gravity_z: f32,
    #[rust]
    nexus_friction: f32,
    #[rust]
    last_nav_page: String,
    #[rust]
    chat_model: ChatModel,
    #[rust]
    agent_conversation: dorobot_agent_bridge::transports::Conversation,
    #[rust]
    pending_task_ready_notify: Option<(Option<std::path::PathBuf>, String)>,
}

impl App {
    fn save_preferences(&self) {
        let mut prefs = load_preferences();
        prefs.dark = self.dark;
        prefs.language = self.language;
        if let Err(error) = preferences::save(&preferences_path(), &prefs) {
            log!("Could not save Studio preferences: {}", error);
        }
    }

    fn toggle_theme(&mut self, cx: &mut Cx) {
        self.dark = !self.dark;
        let light = if self.dark { 0.0 } else { 1.0 };
        frame::set_light_mode(light);
        self.save_preferences();
        dorobot_studio_core::sync_appearance(cx, !self.dark);
        self.applied_theme_rev = 0;
        self.ui.agent_pane(cx, ids!(agent_pane)).force_theme_refresh(cx);
        self.ui.agent_onboarding_pane(cx, ids!(agent_onboarding)).force_theme_refresh(cx);
        self.ui.approval_modal(cx, ids!(approval_modal)).force_theme_refresh(cx);
        self.sync(cx);
    }

    fn toggle_language(&mut self, cx: &mut Cx) {
        self.language = match self.language {
            Language::English => Language::Chinese,
            Language::Chinese => Language::English,
        };
        i18n::set_language(self.language);
        self.save_preferences();
        self.sync(cx);
    }

    fn localize(&mut self, cx: &mut Cx) {
        self.ui.button(cx, ids!(lang_toggle)).set_text(
            cx,
            match self.language {
                Language::English => "中文",
                Language::Chinese => "EN",
            },
        );
        let mut protected = std::collections::HashSet::new();
        let mut protect = |path: &str| {
            let ids: Vec<_> = path.split('.').map(LiveId::from_str).collect();
            let widget = self.ui.widget(cx, &ids);
            if !widget.is_empty() {
                protected.insert(widget.widget_uid());
            }
        };
        for path in [
            "main_window.caption_bar.caption_label",
            "brand",
            "lang_toggle",
            "shell_status",
            "agent_toggle_btn",
            "shell_context",
            "shell_agent_dot",
            "agent_pane.profile_label",
            "agent_pane.ctx_label",
            "agent_pane.policy_label",
            "agent_pane.bottom_ctx_inline",
            "agent_pane.qchip_1",
            "agent_pane.qchip_2",
            "agent_pane.chat_list",
            "agent_onboarding.ob_status_pill.chip_text",
            "agent_onboarding.banner_chip.chip_text",
            "agent_onboarding.account_status",
            "agent_onboarding.account_sub",
            "agent_onboarding.adv_transport.val",
            "agent_onboarding.adv_bridge.val",
            "approval_modal.timeout_chip.chip_text",
            "approval_modal.origin_lbl",
            "approval_modal.imp_action",
            "approval_modal.imp_target",
            "approval_modal.imp_risk",
            "approval_modal.imp_rev",
            "approval_modal.tech_payload",
            "aisle_robot.urdf_ok_chip.chip_text",
            "aisle_robot.urdf_fk_chip.chip_text",
            "aisle_robot.detail",
            "aisle_robot.joint_name",
            "aisle_robot.joint_detail",
            "aisle_robot.joint_pose_val",
            "aisle_robot.joint_bounds_lo",
            "aisle_robot.joint_bounds_hi",
            "aisle_robot.calibration_detail",
            "aisle_robot.device_result",
            "aisle_robot.device_info",
            "aisle_robot.status",
            "aisle_scene.status",
            "aisle_task.status",
            "aisle_run.status",
            "aisle_evidence.status",
            "aisle_run.ready_robot",
            "aisle_run.ready_scene",
            "aisle_run.ready_task",
            "aisle_run.detail",
            "aisle_run.camera_label",
            "aisle_run.live_off_hint",
            "aisle_run.live_cadence_basis",
            "aisle_run.live_cadence_rate",
            "aisle_run.run_record_video",
            "aisle_run.run_record_fps",
            "aisle_run.dora_mode",
            "aisle_run.sneak_btn",
            "aisle_task.binding_status",
            "aisle_task.detail",
            "aisle_task.task_record_toggle",
            "aisle_task.task_video_fps_btn",
            "aisle_task.codex",
            "aisle_task.reference",
            "aisle_task.revise_codex",
            "aisle_task.project_task.scene_label",
            "aisle_task.project_task.selection",
            "aisle_task.project_task.result",
            "aisle_task.project_task.task_name",
            "aisle_task.project_task.bound_instruction",
            "aisle_task.project_task.drop_offset",
            "aisle_task.project_task.point_info",
            "aisle_task.project_task.bound_criteria",
            "aisle_task.project_task.task_record_video",
            "aisle_task.project_task.task_video_fps",
            "aisle_task.skill_contract",
            "aisle_task.skill_status",
            "aisle_task.skill_applied",
            "aisle_task.controller_changes",
            "aisle_evidence.detail",
            "aisle_evidence.ev_video_status",
            "aisle_evidence.scale_start",
            "aisle_evidence.scale_end",
            "aisle_evidence.run_scrubber.clock",
            "aisle_scene.composer.source_label",
            "aisle_scene.composer.photo_filename",
            "aisle_scene.composer.mesh_identity_name",
            "aisle_scene.composer.mesh_axis",
            "aisle_scene.composer.context_title",
            "aisle_scene.composer.viewport_context",
            "aisle_scene.composer.selected_asset_info",
            "aisle_scene.composer.room_detail",
            "aisle_scene.composer.feedback",
            "aisle_scene.project_survey.file_label",
            "aisle_run.experiment_pane.exp_context",
            "aisle_run.experiment_pane.exp_task_detail",
            "aisle_run.experiment_pane.exp_detail",
            "aisle_run.experiment_pane.exp_worker_info",
            "aisle_run.experiment_pane.exp_preview_values",
            "aisle_evidence.ev_catalog.ev_identity",
            "aisle_evidence.ev_catalog.ev_event_detail",
            "aisle_evidence.ev_catalog.ev_revision_detail",
            "aisle_evidence.ev_catalog.ev_diff",
            "aisle_evidence.ev_catalog.ev_files",
            "aisle_evidence.qa_scope",
            "aisle_evidence.qa_identity",
            "aisle_evidence.qa_failures",
            "aisle_evidence.failure_detail",
        ] {
            protect(path);
        }
        if !self.replay {
            protect("page_play");
        }
        self.localizer
            .apply(cx, &self.ui, self.language, &protected);
        let static_dropdowns: &[(&[LiveId], &[&str])] = &[
            (
                ids!(agent_onboarding.ob_permissions),
                &["Standard", "YOLO · Bypass permissions"],
            ),
            (
                ids!(agent_onboarding.ob_policy),
                &[
                    "Preview draft edits first · Ask operator on hardware/release (Recommended)",
                    "Auto-apply draft edits (+1-click Undo) · Ask operator on hardware/release",
                    "Read-only advisor (inspect & diagnose only)",
                    "Full access · no confirmations, no simulation limit · Ask operator on hardware/release",
                ],
            ),
            (
                ids!(aisle_robot.robot_choice),
                &[
                    "Adora Nano · Dual-Arm (17 DOF)",
                    "Unitree G1 · Humanoid (29 DOF)",
                ],
            ),
            (
                ids!(aisle_scene.composer.mode_switch),
                &["Object Mode", "Edit Mode"],
            ),
            (
                ids!(aisle_scene.composer.add_menu),
                &[
                    "Add",
                    "Cube",
                    "Plane",
                    "Cylinder",
                    "UV sphere",
                    "Import mesh…",
                    "Room from photo…",
                    "Tabletop from photo or RGB-D…",
                    "Browse assets…",
                    "Find and place…    Shift A",
                    "Nano training room with red cube",
                    "Update tabletop object…",
                    "Save workcell as…",
                ],
            ),
            (
                ids!(aisle_scene.composer.object_menu),
                &[
                    "Object",
                    "Edit mesh    Tab",
                    "Duplicate",
                    "Delete",
                    "Move to collection…    M",
                ],
            ),
            (
                ids!(aisle_scene.composer.mesh_menu),
                &["Mesh", "Subdivide", "Mirror", "Delete selection"],
            ),
            (
                ids!(aisle_scene.composer.primitive),
                &["Cube", "Plane", "Cylinder", "UV sphere"],
            ),
            (
                ids!(aisle_scene.composer.tree_visibility),
                &["All objects", "Visible only", "Hidden only"],
            ),
        ];
        for (path, sources) in static_dropdowns {
            let widget = self.ui.widget(cx, path);
            self.localizer
                .apply_drop_down(cx, &widget, sources, self.language);
        }
    }

    fn apply_tab_symbols(&self, cx: &mut Cx) {
        for (id, symbol, stage) in [
            (ids!(tabs.plugin_tab_aisle_robot) as &[LiveId], 4.0, 1.0),
            (ids!(tabs.plugin_tab_aisle_scene), 1.0, 2.0),
            (ids!(tabs.plugin_tab_aisle_task), 0.0, 3.0),
            (ids!(tabs.plugin_tab_aisle_run), 2.0, 4.0),
            (ids!(tabs.plugin_tab_aisle_evidence), 3.0, 5.0),
            (ids!(tabs.plugin_tab_aisle_octos), 4.0, 6.0),
        ] {
            let mut tab = self.ui.widget(cx, id);
            script_apply_eval!(cx, tab, {draw_bg +: {symbol: #(symbol), stage: #(stage)}});
        }
    }

    /// ADR 0003 D1: Push live semantic readiness indicators onto the 5 pipeline stage tabs.
    /// 0.0 = muted waiting, 1.0 = ok (green), 2.0 = next required (blue), 3.0 = warn/failed (amber), 4.0 = optional default ring.
    fn sync_pipeline_readiness(&self, cx: &mut Cx) {
        let Some(w) = self.backend.aisle() else {
            return;
        };
        let turn_in_flight = self.agent_turn_in_flight();
        let has_custom_scene = self.bound_status.is_some();
        let has_prepared = w.prepared.is_some();
        let controller_matches = has_prepared
            && w.plan["bound_task_sha256"].as_str() == self.bound_digest.as_deref();
        let has_evidence = w.evidence["robot"].as_str() == Some(w.robot.name())
            && w.evidence["task_success"].is_boolean();
        let evidence_failed = has_evidence && w.evidence["task_success"] == false;

        let robot_st = 1.0_f64;
        let scene_ready = has_custom_scene
            || self.control_bus.as_ref().is_some_and(|b| {
                b.scene
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .scene()
                    .revision
                    > 0
            });
        let scene_st = if scene_ready { 1.0 } else { 2.0 };
        let task_st = if !has_prepared {
            2.0
        } else if !controller_matches {
            3.0
        } else {
            1.0
        };
        let run_st = if !has_prepared || !controller_matches {
            0.0
        } else if w.busy() {
            2.0
        } else if has_evidence {
            1.0
        } else {
            2.0
        };
        let ev_st = if !has_evidence {
            0.0
        } else if evidence_failed {
            3.0
        } else {
            1.0
        };
        for (id, status) in [
            (ids!(tabs.plugin_tab_aisle_robot) as &[LiveId], robot_st),
            (ids!(tabs.plugin_tab_aisle_scene), scene_st),
            (ids!(tabs.plugin_tab_aisle_task), task_st),
            (ids!(tabs.plugin_tab_aisle_run), run_st),
            (ids!(tabs.plugin_tab_aisle_evidence), ev_st),
            (ids!(tabs.plugin_tab_aisle_octos), 1.0),
        ] {
            let mut tab = self.ui.widget(cx, id);
            script_apply_eval!(cx, tab, {draw_bg +: {status: #(status)}});
        }
        // Stop All is offered while anything it stops is running: a job, or an agent turn.
        let stoppable = w.busy() || turn_in_flight;
        self.ui
            .widget(cx, ids!(shell_stop_all))
            .set_visible(cx, stoppable);
    }

    fn sync_shell_theme(&mut self, cx: &mut Cx) {
        let rev = frame::theme_revision();
        if self.applied_theme_rev == rev {
            return;
        }
        self.applied_theme_rev = rev;
        let light = frame::light_mode();
        let mut caption = self.ui.widget(cx, ids!(main_window.caption_bar));
        script_apply_eval!(cx, caption, {draw_bg +: {light: #(light)}});
        frame::apply_light(
            cx,
            &self.ui,
            &[
                (ids!(brand), frame::Themed::Text),
                (ids!(pages), frame::Themed::Bg),
                (ids!(studio_status_bar), frame::Themed::Bg),
                (ids!(shell_stop_all), frame::Themed::Both),
                (ids!(agent_setup_btn), frame::Themed::Both),
                (ids!(agent_toggle_btn), frame::Themed::Both),
                (ids!(back), frame::Themed::Both),
                (ids!(lang_toggle), frame::Themed::Both),
                (ids!(theme_toggle), frame::Themed::Both),
            ],
            light,
        );
        self.ui
            .button(cx, ids!(theme_toggle))
            .set_text(cx, if self.dark { "Light" } else { "Dark" });
        self.ui.redraw(cx);
    }

    fn update_bound_status(&mut self) {
        let p = dorobot_studio_core::survey::Survey::new(
            dorobot_studio_core::runtime::user_data().join("aisle/survey"),
        );
        let robot = self.backend.aisle().map_or(Robot::Nano, |w| w.robot);
        self.bound_robot = Some(robot);
        let active = p.active_task_for(robot.name());
        self.bound_digest = active.as_ref().ok().and_then(|value| value.as_ref()).map(|(digest, _)| digest.clone());
        self.bound_status = match active {
            Ok(Some((_, f))) => std::fs::read(f)
                .ok()
                .and_then(|d| {
                    serde_json::from_slice::<dorobot_studio_core::survey::task::BoundTask>(&d).ok()
                })
                .map(|t| {
                    (
                        format!(
                            "{} · revision {} · {}",
                            t.scene.name, t.scene.revision, t.instruction
                        ),
                        t.instruction,
                    )
                }),
            Ok(None) => None,
            Err(e) => Some((e.to_string(), String::new())),
        };
    }
    fn select_task_view(&mut self, cx: &mut Cx, view: TaskView) {
        if self.task_view == TaskView::Scene && view != TaskView::Scene {
            self.update_bound_status();
            if let Some((_, task)) = &self.bound_status {
                self.ui.text_input(cx, ids!(aisle_task.instruction)).set_text(cx, task);
            }
        }
        self.task_view = view;
    }

    fn navigate(&mut self, page: &str) {
        self.update_bound_status();
        self.replay = false;
        self.set_onboarding_open(false);
        if self.pages.selected() != Some(page) {
            self.pages.select(page).expect("Registered page");
            if let Some(w) = self.backend.aisle() {
                if let Err(error) = w.remember_page(page) { log!("Could not save last Studio page: {}", error); }
            }
        }
    }

    fn agent_visible(&self) -> bool {
        if self.onboarding_open || self.replay {
            return false;
        }
        if self.modeling_layout {
            // Fullscreen modeling hides the panel until the operator asks for it there.
            return self.agent_in_modeling;
        }
        match self.agent_open_override {
            Some(v) => v,
            None => self.window_width >= 1360.0,
        }
    }

    /// Shows or hides the agent panel on the operator's request, wherever they are.
    /// `to_prompt` hands the keyboard to the prompt once the panel is on screen; closing the
    /// panel always gives the keyboard back, so shortcuts never go to a hidden text field.
    fn set_agent_open(&mut self, cx: &mut Cx, open: bool, to_prompt: bool) {
        self.set_onboarding_open(false);
        if self.modeling_layout {
            self.agent_in_modeling = open;
        }
        self.agent_open_override = Some(open);
        self.focus_agent_input = open && to_prompt;
        if !open {
            let input_area = self.ui.widget(cx, ids!(agent_pane.chat_input)).area();
            if cx.has_key_focus(input_area) {
                cx.set_key_focus(Area::Empty);
            }
        }
    }

    /// Hands the keyboard to the agent prompt once it has been drawn (its first frame after the
    /// panel opens has no area to focus yet).
    fn apply_agent_focus(&mut self, cx: &mut Cx) {
        if !self.focus_agent_input {
            return;
        }
        if !self.agent_visible() {
            self.focus_agent_input = false;
            return;
        }
        let input_area = self.ui.widget(cx, ids!(agent_pane.chat_input)).area();
        if input_area.is_valid(cx) {
            cx.set_key_focus(input_area);
            self.focus_agent_input = false;
        }
    }

    /// Opens the Agent setup page on a copy of the saved profile, or closes it and drops the copy.
    fn set_onboarding_open(&mut self, open: bool) {
        if open && !self.onboarding_open {
            self.onboarding_draft = Some(self.agent_profile.clone());
        } else if !open {
            self.onboarding_draft = None;
        }
        self.onboarding_open = open;
    }

    /// The profile the Agent setup page shows and edits.
    fn setup_profile(&self) -> &LocalAgentProfile {
        self.onboarding_draft.as_ref().unwrap_or(&self.agent_profile)
    }

    fn setup_profile_mut(&mut self) -> &mut LocalAgentProfile {
        self.onboarding_draft.as_mut().unwrap_or(&mut self.agent_profile)
    }

    /// Whether the setup page holds a change that Save would put in force.
    fn setup_can_save(&self) -> bool {
        let draft = self.setup_profile();
        draft.connected
            || draft.policy != self.agent_profile.policy
            || draft.custom_workspace != self.agent_profile.custom_workspace
            || draft.yolo_runtimes != self.agent_profile.yolo_runtimes
    }

    fn policy_label(&self, policy: AgentPolicy) -> String {
        i18n::text(
            self.language,
            match policy {
                AgentPolicy::PreviewFirst => "Safe preview",
                AgentPolicy::AutoApplyWithUndo => "Auto + Undo",
                AgentPolicy::ReadOnlyAdvisor => "Read-only",
                AgentPolicy::FullAccess => "Full access",
            },
        )
    }

    fn seed_initial_agent_feed(&mut self) {
        if !self.agent_feed.is_empty() {
            return;
        }
        self.agent_feed = vec![
            AgentFeedItem::Assistant {
                speaker: "Studio Agent".into(),
                text: "Ready across Robot, Scene, Task, Run, and Evidence. Ask me to inspect URDF joints, edit a scene layout, create or bind a task, prepare a controller, or diagnose a failed trial.".into(),
            },
        ];
    }

    fn init_control_bus(&mut self) {
        let aisle_root = dorobot_studio_core::runtime::user_data().join("aisle");
        let bus = Arc::new(StudioControlBus::new(aisle_root.clone()));
        bus.set_ui_wake(Arc::new(|| {
            SignalToUI::set_ui_signal();
        }));
        let dispatcher = StudioControlBus::build_dispatcher(Arc::clone(&bus), self.agent_profile.policy);
        let origin = AgentOrigin {
            runtime: self.agent_profile.runtime,
            model: self.agent_profile.model_or_profile.clone(),
            session_id: "studio-default".into(),
            turn_id: "turn-0".into(),
            prompt_sha256: String::new(),
        };
        bus.set_origin(origin.clone());
        dispatcher.set_origin(origin);

        // Restore persisted session transcript if present (ADR 0003 D3.2).
        if let Some(saved) = bus.load_session_transcript("studio-default") {
            let restored = feed_from_chat(&saved.chat.items);
            if !restored.is_empty() {
                self.agent_feed = restored;
                self.persisted_feed = self.agent_feed.clone();
            }
            self.chat_model = saved.chat;
        }

        // Start authenticated owner-only (0600) local Unix control socket.
        // External MCP discovery file is written ONLY when opt-in DOROBOT_STUDIO_MCP_LISTEN=1 is set.
        #[cfg(unix)]
        {
            let external = std::env::var("DOROBOT_STUDIO_MCP_LISTEN")
                .map(|v| matches!(v.trim(), "1" | "true" | "yes" | "on"))
                .unwrap_or(false);
            let sock_path = if external {
                if let Ok(explicit) = std::env::var("DOROBOT_STUDIO_MCP_SOCK") {
                    std::path::PathBuf::from(explicit)
                } else {
                    dorobot_agent_bridge::security::short_runtime_dir("mcp")
                        .unwrap_or_else(|_| std::env::temp_dir())
                        .join("aisle.sock")
                }
            } else {
                dorobot_agent_bridge::security::short_runtime_dir("ctl")
                    .unwrap_or_else(|_| std::env::temp_dir())
                    .join("ctl.sock")
            };
            let creds = BridgeCredentials::generate(sock_path.clone(), "studio-default", 1);
            match ControlSocketServer::start(creds.clone(), Arc::clone(&dispatcher)) {
                Ok(server) => {
                    if external {
                        self.external_mcp_active = true;
                        bus.shell
                            .lock()
                            .unwrap_or_else(|e| e.into_inner())
                            .set_external_mcp(true, Some(sock_path.to_string_lossy().into_owned()));
                        let meta = serde_json::json!({
                            "socket_path": creds.socket_path.to_string_lossy(),
                            "capability_token": creds.capability_token,
                            "session_id": creds.session_id,
                            "fence_generation": creds.fence_generation,
                            "pid": std::process::id(),
                        });
                        let meta_path = aisle_root.join("external-mcp.json");
                        if let Ok(bytes) = serde_json::to_vec_pretty(&meta) {
                            let _ = write_owner_only_file(&meta_path, &bytes);
                        }
                    }
                    self.bridge_creds = Some(creds);
                    self.control_server = Some(server);
                }
                Err(err) => {
                    log!("Could not start Studio control socket: {}", err);
                }
            }
        }

        self.last_synced_scene_rev = bus
            .scene
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .state_rev();
        self.last_nav_page = self.pages.selected().unwrap_or("aisle_robot").to_owned();
        self.control_bus = Some(bus);
        self.security_dispatcher = Some(dispatcher);
    }

    fn sync_bus_profile(&self) {
        let origin = AgentOrigin {
            runtime: self.agent_profile.runtime,
            model: self.agent_profile.model_or_profile.clone(),
            session_id: "studio-default".into(),
            turn_id: format!("turn-{}", self.agent_feed.len()),
            prompt_sha256: String::new(),
        };
        if let Some(bus) = &self.control_bus {
            bus.set_policy(self.agent_profile.policy);
            bus.set_origin(origin.clone());
        }
        if let Some(disp) = &self.security_dispatcher {
            *disp.policy.lock().unwrap_or_else(|e| e.into_inner()) = self.agent_profile.policy;
            disp.set_origin(origin);
        }
    }

    fn start_new_agent_chat(&mut self, cx: &mut Cx) {
        if self.agent_turn_in_flight() || self.pending_approval.is_some() || !self.pending_native_actions.is_empty() {
            return;
        }
        // Keep the old conversation locally before replacing the active transcript.
        if self.agent_feed.iter().any(|item| matches!(item, AgentFeedItem::User { .. })) {
            let stamp = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH)
                .unwrap_or_default().as_nanos();
            if let Err(err) = self.save_agent_chat(format!("studio-{stamp}")) {
                self.agent_feed.push(AgentFeedItem::Tool {
                    name: "Studio Agent".into(), detail: format!("无法保存旧会话，已保留当前对话。{err}"), warn: true,
                });
                return;
            }
        }
        self.agent_rx = None;
        self.turn_live = None;
        self.agent_streaming_active = false;
        self.turn_dispatched_actions.clear();
        self.agent_conversation = Default::default();
        self.chat_model = ChatModel::default();
        self.agent_feed.clear();
        self.seed_initial_agent_feed();
        self.persist_agent_session();
        self.ui.text_input(cx, ids!(agent_pane.chat_input)).set_text(cx, "");
        self.focus_agent_input = true;
    }

    fn persist_agent_session(&self) {
        let _ = self.save_agent_chat("studio-default".into());
    }

    fn save_agent_chat(&self, session_id: String) -> std::io::Result<()> {
        let Some(bus) = &self.control_bus else {
            return Err(std::io::Error::other("Studio not initialized"));
        };
        let summary = self
            .agent_feed
            .iter()
            .rev()
            .find_map(|item| match item {
                AgentFeedItem::Assistant { text, .. } => Some(text.clone()),
                _ => None,
            })
            .unwrap_or_default();
        // The session file holds the conversation the operator sees, not only their prompts.
        let mut chat = self.chat_model.clone();
        chat.items = chat_from_feed(&self.agent_feed);
        let rec = AgentSessionRecord {
            session_id,
            runtime: self.agent_profile.runtime,
            model: self.agent_profile.model_or_profile.clone(),
            rolling_summary: summary,
            chat,
        };
        bus.save_session_transcript(&rec).map(|_| ())
    }

    /// Writes the conversation when it has changed since the last write and no answer is still
    /// streaming (a streaming answer is written once, when its turn ends).
    fn persist_agent_session_if_changed(&mut self) {
        if self.agent_rx.is_some() || self.agent_feed == self.persisted_feed {
            return;
        }
        self.persist_agent_session();
        self.persisted_feed = self.agent_feed.clone();
    }

    fn pending_view_from_gate(
        &self,
        pending: &dorobot_agent_bridge::PendingApproval,
        spec: Option<&dorobot_agent_bridge::ToolSpec>,
    ) -> PendingApprovalView {
        let robot = self
            .backend
            .aisle()
            .map(|w| match w.robot {
                Robot::Nano => "Adora Nano",
                Robot::G1 => "Unitree G1",
            })
            .unwrap_or("Adora Nano");
        let (action, target, risk_scope, reversible) = match pending.tool.as_str() {
            "robot.run_hardware_preflight" => {
                let ep = pending
                    .args
                    .get("endpoint")
                    .and_then(|v| v.as_str())
                    .unwrap_or("en0@0");
                (
                    i18n::text(self.language, "Run read-only hardware preflight over DDS"),
                    format!("{robot} · {ep}"),
                    i18n::text(
                        self.language,
                        "Connects to live robot network (read-only telemetry; no motor commands)",
                    ),
                    i18n::text(self.language, "Yes — stops cleanly on disconnect"),
                )
            }
            "evidence.qualification_decision" => {
                let suite = pending
                    .args
                    .get("suite_id")
                    .and_then(|v| v.as_str())
                    .unwrap_or("qualification");
                let decision = pending
                    .args
                    .get("decision")
                    .and_then(|v| v.as_str())
                    .unwrap_or("approve");
                (
                    format!("Qualification sign-off ({decision})"),
                    suite.to_owned(),
                    spec.and_then(|s| s.impact_summary.clone())
                        .unwrap_or_else(|| "Records release qualification verdict".into()),
                    "Recorded in immutable audit log".into(),
                )
            }
            other => (
                other.to_owned(),
                robot.to_owned(),
                spec.and_then(|s| s.impact_summary.clone())
                    .unwrap_or_else(|| "Host-gated high-impact operation".into()),
                "Operator confirmation required".into(),
            ),
        };
        let payload = serde_json::json!({
            "approval_id": pending.id,
            "tool": pending.tool,
            "safety_tier": "RequiresHumanApproval (host-enforced)",
            "args": pending.args,
        });
        let rem = pending
            .deadline
            .saturating_sub(pending.created_at.elapsed())
            .as_secs();
        PendingApprovalView {
            request_id: pending.id.clone(),
            action,
            target,
            risk_scope,
            reversible,
            origin_label: format!(
                "{} · {}",
                self.agent_profile.runtime.display_name(),
                self.agent_profile.model_or_profile
            ),
            payload_json: serde_json::to_string_pretty(&payload).unwrap_or_else(|_| "{}".into()),
            remaining_secs: rem,
        }
    }

    fn drain_control_bus(&mut self, cx: &mut Cx) -> bool {
        let Some(bus) = self.control_bus.clone() else {
            return false;
        };
        let mut changed = false;

        // 1. Check live ApprovalGate waiting entries from MCP socket or in-process calls.
        if let Some(disp) = &self.security_dispatcher {
            let waiting = disp.waiting_approvals();
            if let Some((first, spec)) = waiting.first() {
                let needs_open = self
                    .pending_approval
                    .as_ref()
                    .is_none_or(|p| p.request_id != first.id);
                if needs_open {
                    self.open_approval(first, spec.as_ref());
                    changed = true;
                }
            }
        }

        // 2. Drain store invalidations emitted by MCP socket / agent tool calls.
        if let Some(_inv) = bus.take_invalidation() {
            changed = true;
            // Global Stop All triggered over bus
            let stop_n = bus
                .shell
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .stop_counter;
            if stop_n != self.last_stop_counter {
                self.last_stop_counter = stop_n;
                self.stop_agent_work();
                self.backend.dispatch(Intent::Aisle(AisleAction::Stop));
            }

            // Navigation requested via `shell.navigate`
            let desired_page = bus
                .shell
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .active_page
                .clone();
            if desired_page != self.last_nav_page && !desired_page.is_empty() {
                self.last_nav_page = desired_page.clone();
                self.navigate(&desired_page);
            }

            // SceneStore updates -> push live into Makepad 3D SceneEditorPane
            let scene_rev = bus
                .scene
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .state_rev();
            if scene_rev != self.last_synced_scene_rev {
                let export = bus
                    .scene
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .export_for_ui();
                self.last_synced_scene_rev = export.state_rev;
                self.ui
                    .scene_editor_pane(cx, ids!(aisle_scene.composer))
                    .apply_store_export(cx, &export);
                self.update_bound_status();
            }

            // TaskStore controller prepare request -> dispatch to real Backend
            let prep = bus
                .task
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .pending_prepare_request
                .take();
            if let Some((instruction, _provider, revise)) = prep {
                self.update_bound_status();
                self.backend.dispatch(Intent::Aisle(AisleAction::Prepare {
                    task: instruction,
                    planner: AislePlanner::Reference,
                    revise,
                }));
            }

            // RunStore simulation start/stop -> dispatch to real Backend
            let sim_act = bus
                .run
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .pending_sim_action
                .take();
            if let Some(act) = sim_act {
                if act == "start" {
                    self.backend.dispatch(Intent::Aisle(AisleAction::Run));
                } else if act == "stop" {
                    self.backend.dispatch(Intent::Aisle(AisleAction::Stop));
                }
            }

            // RobotStore selection -> sync to Backend
            let desired_robot = bus
                .robot
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .robot
                .clone();
            if let Some(w) = self.backend.aisle() {
                let target_r = if desired_robot.eq_ignore_ascii_case("G1") {
                    Robot::G1
                } else {
                    Robot::Nano
                };
                if w.robot != target_r {
                    self.backend
                        .dispatch(Intent::Aisle(AisleAction::Select(target_r)));
                }
            }
        } else {
            // Sync manual UI edits back into lifted stores so optimistic CAS detects manual edits!
            if let Some(page) = self.pages.selected() {
                self.last_nav_page = page.to_owned();
                bus.shell
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .sync_from_ui(page, "");
            }
            if let Some(w) = self.backend.aisle() {
                let rname = match w.robot {
                    Robot::Nano => "Nano",
                    Robot::G1 => "G1",
                };
                bus.robot
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .sync_from_ui(rname, if w.compliant { "compliant" } else { "standard" });
            }
            if let Some((scene, pinned, catalog, selected)) = self
                .ui
                .scene_editor_pane(cx, ids!(aisle_scene.composer))
                .snapshot_for_store()
            {
                let synced_rev = bus
                    .scene
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .sync_from_ui(Some(self.last_synced_scene_rev), scene, pinned, catalog, selected);
                if let Some(rev) = synced_rev {
                    if rev != self.last_synced_scene_rev {
                        self.last_synced_scene_rev = rev;
                        self.persist_nexus_environment();
                    }
                }
            }
        }

        // Always pull SceneStore changes into SceneEditorPane whenever store rev moved ahead of UI.
        let current_scene_rev = bus
            .scene
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .state_rev();
        if current_scene_rev != self.last_synced_scene_rev {
            let export = bus
                .scene
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .export_for_ui();
            self.last_synced_scene_rev = export.state_rev;
            self.ui
                .scene_editor_pane(cx, ids!(aisle_scene.composer))
                .apply_store_export(cx, &export);
            self.update_bound_status();
            changed = true;
        }

        changed
    }

    /// Shows the sheet for a request the host is holding, and lists it in the conversation once.
    fn open_approval(
        &mut self,
        pending: &dorobot_agent_bridge::PendingApproval,
        spec: Option<&dorobot_agent_bridge::ToolSpec>,
    ) {
        self.approval_started = Some(pending.created_at);
        self.pending_approval = Some(self.pending_view_from_gate(pending, spec));
        let listed = self.agent_feed.iter().any(|item| {
            matches!(item, AgentFeedItem::Approval { request_id, .. } if request_id == &pending.id)
        });
        if !listed {
            self.agent_feed.push(AgentFeedItem::Approval {
                request_id: pending.id.clone(),
                title: pending.tool.clone(),
                status: "Waiting for operator".into(),
            });
        }
    }

    /// `status` is the English source text: the panel translates it when it draws the row.
    fn set_approval_status(&mut self, request_id: &str, status: &str) {
        for item in self.agent_feed.iter_mut().rev() {
            if let AgentFeedItem::Approval { request_id: id, status: shown, .. } = item {
                if id == request_id {
                    *shown = status.to_owned();
                    return;
                }
            }
        }
    }

    /// Ends the agent turn in flight, if there is one: its runtime process is killed, what it
    /// had queued is dropped, and nothing more of it is shown, run or logged.
    fn stop_agent_turn(&mut self, reason: &str) {
        let Some((stop, finished)) = self.turn_live.take() else {
            return;
        };
        if finished.load(std::sync::atomic::Ordering::Acquire) {
            return;
        }
        stop.stop();
        self.agent_rx = None;
        self.agent_streaming_active = false;
        self.pending_native_actions.clear();
        self.audit_turn_event("turn", &format!("stopped: {reason}"));
        // English source text: the panel translates it when it draws the row.
        self.agent_feed.push(AgentFeedItem::Tool {
            name: "Agent turn stopped".into(),
            detail: reason.to_owned(),
            warn: true,
        });
    }

    /// Whether an agent turn is still running (its runtime process is alive).
    fn agent_turn_in_flight(&self) -> bool {
        self.turn_live
            .as_ref()
            .is_some_and(|(_, finished)| !finished.load(std::sync::atomic::Ordering::Acquire))
    }

    /// Writes what the runtime of the current turn did to the audit log, under the policy the
    /// turn was started with.
    fn audit_turn_event(&self, name: &str, outcome: &str) -> bool {
        let (policy, runtime, _) = self.turn_started_under.unwrap_or((
            self.agent_profile.policy,
            self.agent_profile.runtime,
            self.agent_profile
                .yolo_runtimes
                .contains(&self.agent_profile.runtime),
        ));
        self.security_dispatcher.as_ref().is_some_and(|disp| {
            disp.audit_runtime_event(&format!("{}.{name}", runtime.default_binary()), outcome, policy)
        })
    }

    /// Stop All: the turn in flight ends, and every request still waiting for the operator is
    /// withdrawn (the host logs each one) and says so in its row.
    fn stop_agent_work(&mut self) {
        self.stop_agent_turn("Stop All");
        self.agent_rx = None;
        self.pending_native_actions.clear();
        self.pending_approval = None;
        self.approval_started = None;
        if let Some(disp) = self.security_dispatcher.clone() {
            for id in disp.stop_all() {
                self.set_approval_status(&id, "Withdrawn by Stop All");
            }
        }
    }

    /// Stores the agent profile; a failure is told to the operator, because the file is what
    /// the next launch enforces.
    fn store_agent_profile(&mut self) {
        if save_agent_profile(&self.agent_profile).is_err() {
            self.agent_feed.push(AgentFeedItem::Tool {
                name: "Agent setup".into(),
                detail: "The agent profile could not be saved. This change holds only until you quit.".into(),
                warn: true,
            });
        }
    }

    /// Why the host did not run a tool, in the operator's words.
    fn refusal_text(&self, err: &AgentError) -> String {
        match err {
            // English source text: the panel translates it when it draws the row.
            AgentError::ReadOnlyPolicyBlocked(_) => {
                "Not run: the Read-only policy does not let the agent change or start anything. Change it in Agent setup."
                    .to_owned()
            }
            other => format!("{}: {other}", i18n::text(self.language, "Not run")),
        }
    }

    /// Asks the host for a tool that only the operator can authorize. The sheet opens when the
    /// host holds the request; when the host refuses it outright (the Read-only policy, an
    /// unknown tool) the conversation says so and nothing else happens.
    fn request_approval(&mut self, tool: &str, args: serde_json::Value) {
        let Some(disp) = self.security_dispatcher.clone() else {
            self.agent_feed.push(AgentFeedItem::Tool {
                name: format!("{tool}()"),
                detail: "Control bus not initialized".into(),
                warn: true,
            });
            return;
        };
        match disp.dispatch_tool(tool, &args, None, None) {
            Err(AgentError::ApprovalRequired { approval_id, .. }) => {
                let pending = disp
                    .approval_gate
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .get(&approval_id);
                if let Some(pending) = pending {
                    self.agent_feed.push(AgentFeedItem::Tool {
                        name: format!("{tool}()"),
                        detail: "approval required".into(),
                        warn: true,
                    });
                    let spec = disp.registry.get(&pending.tool).cloned();
                    self.open_approval(&pending, spec.as_ref());
                }
            }
            Err(err) => {
                let detail = self.refusal_text(&err);
                self.agent_feed.push(AgentFeedItem::Tool {
                    name: format!("{tool}()"),
                    detail,
                    warn: true,
                });
            }
            Ok(_) => {
                self.agent_feed.push(AgentFeedItem::Tool {
                    name: format!("{tool}()"),
                    detail: "host verified".into(),
                    warn: false,
                });
                self.run_authorized_effect(tool);
            }
        }
    }

    /// What the app itself does once the host has let a gated tool through.
    fn run_authorized_effect(&mut self, tool: &str) {
        if tool == "robot.run_hardware_preflight" {
            self.backend.dispatch(Intent::Aisle(AisleAction::DevicePreflight(None)));
        }
    }

    fn trigger_hardware_approval(&mut self) {
        let robot = self
            .backend
            .aisle()
            .map(|w| match w.robot {
                Robot::Nano => "Adora Nano",
                Robot::G1 => "Unitree G1",
            })
            .unwrap_or("Adora Nano");
        self.request_approval(
            "robot.run_hardware_preflight",
            serde_json::json!({ "robot": robot, "endpoint": "en0@0" }),
        );
    }

    /// The operator said no (button or Esc): the host records it and the request cannot run.
    fn deny_pending_approval(&mut self) {
        let Some(pending) = self.pending_approval.take() else {
            return;
        };
        self.approval_started = None;
        if let Some(disp) = &self.security_dispatcher {
            disp.decide_approval(&pending.request_id, false);
        }
        self.set_approval_status(&pending.request_id, "Denied by operator");
        self.agent_feed.push(AgentFeedItem::Assistant {
            speaker: "Studio Agent".into(),
            text: "Denied by operator (host security boundary enforced & logged).".into(),
        });
        self.persist_agent_session();
    }

    /// The operator approved: the host records it, then decides again whether the tool may run.
    fn approve_pending_approval(&mut self) {
        let Some(pending) = self.pending_approval.take() else {
            return;
        };
        self.approval_started = None;
        let Some(disp) = self.security_dispatcher.clone() else {
            return;
        };
        let Some(entry) = disp.decide_approval(&pending.request_id, true) else {
            self.set_approval_status(&pending.request_id, "Timed out (denied)");
            self.agent_feed.push(AgentFeedItem::Assistant {
                speaker: "Studio Agent".into(),
                text: "Approval timed out (default deny enforced by AISLE Studio host).".into(),
            });
            return;
        };
        match disp.dispatch_tool(&entry.tool, &entry.args, None, Some(&pending.request_id)) {
            Ok(_) => {
                self.set_approval_status(&pending.request_id, "Approved once");
                self.agent_feed.push(AgentFeedItem::Tool {
                    name: format!("{}()", entry.tool),
                    detail: "approved once · host verified".into(),
                    warn: false,
                });
                self.run_authorized_effect(&entry.tool);
            }
            Err(err) => {
                self.set_approval_status(&pending.request_id, "Approved, not run");
                let detail = self.refusal_text(&err);
                self.agent_feed.push(AgentFeedItem::Tool {
                    name: format!("{}()", entry.tool),
                    detail,
                    warn: true,
                });
            }
        }
        self.persist_agent_session();
    }

    /// Review on an approval row: show that request again. A request that is still waiting is
    /// shown as it is; one that was denied, approved or timed out is asked for anew.
    fn review_approval(&mut self, feed_index: usize) {
        if self.pending_approval.is_some() {
            return;
        }
        let Some(AgentFeedItem::Approval { request_id, .. }) = self.agent_feed.get(feed_index) else {
            return;
        };
        let request_id = request_id.clone();
        let Some(disp) = self.security_dispatcher.clone() else {
            return;
        };
        let entry = disp
            .approval_gate
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .get(&request_id);
        match entry {
            Some(p) if p.decision.is_none() && p.created_at.elapsed() < p.deadline => {
                let spec = disp.registry.get(&p.tool).cloned();
                self.open_approval(&p, spec.as_ref());
            }
            Some(p) => self.request_approval(&p.tool, p.args.clone()),
            None => self.agent_feed.push(AgentFeedItem::Assistant {
                speaker: "Studio Agent".into(),
                text: "That request is from an earlier session and can no longer be reviewed. Ask for it again.".into(),
            }),
        }
    }

    fn build_nexus_env_json(&self) -> serde_json::Value {
        let friction_default = if self.nexus_friction > 0.01 {
            self.nexus_friction
        } else {
            0.65
        };
        let mut objects = Vec::new();
        if let Some(bus) = &self.control_bus {
            let export = bus
                .scene
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .export_for_ui();
            for inst in &export.scene.instances {
                let asset = export.pinned.get(&inst.asset);
                let dims = asset
                    .and_then(|a| {
                        if let Some(mesh) = &a.mesh {
                            let mut lo = [f64::INFINITY; 3];
                            let mut hi = [f64::NEG_INFINITY; 3];
                            for v in &mesh.vertices {
                                for k in 0..3 {
                                    lo[k] = lo[k].min(v[k]);
                                    hi[k] = hi[k].max(v[k]);
                                }
                            }
                            if lo.iter().all(|v| v.is_finite()) && hi.iter().all(|v| v.is_finite())
                            {
                                return Some([
                                    (hi[0] - lo[0]).max(MIN_ENV_OBJECT_EXTENT_M),
                                    (hi[1] - lo[1]).max(MIN_ENV_OBJECT_EXTENT_M),
                                    (hi[2] - lo[2]).max(MIN_ENV_OBJECT_EXTENT_M),
                                ]);
                            }
                        }
                        let mut d = [0.25f64; 3];
                        let mut any = false;
                        for k in 0..3 {
                            if let Some(dim) = &a.dimensions[k] {
                                d[k] = dim.metres().max(MIN_ENV_OBJECT_EXTENT_M);
                                any = true;
                            }
                        }
                        any.then_some(d)
                    })
                    .unwrap_or([0.25, 0.25, 0.25]);
                let friction = asset
                    .map(|a| a.physics.friction.value as f32)
                    .unwrap_or(friction_default);
                let movable = asset.is_some_and(|a| a.physics.movable.value);
                let color = asset.and_then(|a| {
                    let app = a.physics.appearance.value.trim().to_lowercase();
                    if !app.is_empty() && app != "neutral" {
                        return Some(app);
                    }
                    let n = a.name.to_lowercase();
                    if n.contains("red") || n.contains("pillar") || n.contains("obstacle") || n.contains("barrier") {
                        Some("red".to_owned())
                    } else if n.contains("blue") {
                        Some("blue".to_owned())
                    } else if n.contains("green") {
                        Some("green".to_owned())
                    } else if n.contains("table") || n.contains("wood") {
                        Some("wood".to_owned())
                    } else {
                        None
                    }
                });
                objects.push(serde_json::json!({
                    "id": inst.id,
                    "name": inst.name,
                    "position_m": inst.position_m,
                    "dimensions_m": dims,
                    "yaw_deg": inst.yaw_deg,
                    "movable": movable,
                    "friction": friction,
                    "color": color,
                }));
            }
        }
        serde_json::json!({
            "gravity_z": self.nexus_gravity_z,
            "friction": friction_default,
            "objects": objects,
        })
    }

    fn persist_nexus_environment(&self) {
        let env = self.build_nexus_env_json();
        let path = dorobot_studio_core::runtime::user_data()
            .join("aisle")
            .join("nexus-env.json");
        if let Some(parent) = path.parent() {
            let _ = std::fs::create_dir_all(parent);
        }
        let tmp = path.with_extension("json.tmp");
        if let Ok(bytes) = serde_json::to_vec_pretty(&env) {
            if std::fs::write(&tmp, bytes).is_ok() {
                let _ = std::fs::rename(&tmp, &path);
            }
        }
    }

    fn sync_scene_export_to_ui(&mut self, cx: &mut Cx) -> usize {
        let Some(bus) = self.control_bus.clone() else {
            return 0;
        };
        let export = bus
            .scene
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .export_for_ui();
        self.last_synced_scene_rev = export.state_rev;
        let count = export.scene.instances.len();
        self.ui
            .scene_editor_pane(cx, ids!(aisle_scene.composer))
            .apply_store_export(cx, &export);
        self.persist_nexus_environment();
        count
    }

    fn agent_add_object(&mut self, cx: &mut Cx, act: &serde_json::Value) -> Result<String, String> {
        let disp = self
            .security_dispatcher
            .clone()
            .ok_or_else(|| "Control bus not initialized".to_string())?;
        let name = act["name"]
            .as_str()
            .filter(|s| !s.trim().is_empty())
            .unwrap_or("Obstacle")
            .trim()
            .to_owned();
        let dims = act["dimensions_m"]
            .as_array()
            .map(|a| {
                [
                    a.first().and_then(serde_json::Value::as_f64).unwrap_or(0.22).clamp(0.02, 12.0),
                    a.get(1).and_then(serde_json::Value::as_f64).unwrap_or(0.22).clamp(0.02, 12.0),
                    a.get(2).and_then(serde_json::Value::as_f64).unwrap_or(0.65).clamp(0.02, 3.0),
                ]
            })
            .unwrap_or([0.22, 0.22, 0.65]);
        let pos = act["position_m"]
            .as_array()
            .map(|a| {
                [
                    a.first().and_then(serde_json::Value::as_f64).unwrap_or(0.5),
                    a.get(1).and_then(serde_json::Value::as_f64).unwrap_or(0.0),
                    a.get(2).and_then(serde_json::Value::as_f64).unwrap_or(0.0),
                ]
            })
            .unwrap_or([0.5, 0.0, 0.0]);
        let yaw_deg = act["yaw_deg"].as_f64().unwrap_or(0.0);
        let appearance = act["appearance"]
            .as_str()
            .or_else(|| act["color"].as_str())
            .unwrap_or("red");
        let name_lower = name.to_lowercase();
        let is_table_like = name_lower.contains("table")
            || name_lower.contains("desk")
            || name_lower.contains("bench")
            || name_lower.contains("island")
            || name_lower.contains("counter");
        let shape = act["shape"].as_str().unwrap_or(if is_table_like {
            "four_leg_table"
        } else {
            "box"
        });
        let movable = act["movable"]
            .as_bool()
            .unwrap_or(!is_table_like && dims.iter().all(|&d| d <= 0.25));
        let graspable = act["graspable"]
            .as_bool()
            .unwrap_or(movable && dims.iter().all(|&d| d <= 0.25));
        let surface_name = act["surface_name"]
            .as_str()
            .map(str::to_owned)
            .or_else(|| (shape == "four_leg_table" || is_table_like).then(|| "tabletop".to_owned()));
        let friction = act["friction"].as_f64().unwrap_or(0.65).clamp(0.05, 2.0);

        let (state, mut rev) = disp
            .dispatch_tool("scene.get_state", &serde_json::json!({}), None, None)
            .map_err(|e| e.to_string())?;
        let existing_names: Vec<String> = state["catalog"]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(|a| a["name"].as_str().map(str::to_owned))
            .collect();
        let asset_name = if existing_names.iter().any(|n| n.eq_ignore_ascii_case(&name)) {
            format!("{name} ({:.0}x{:.0}x{:.0}cm)", dims[0] * 100.0, dims[1] * 100.0, dims[2] * 100.0)
        } else {
            name.clone()
        };
        if !existing_names.iter().any(|n| n.eq_ignore_ascii_case(&asset_name)) {
            let mut create_args = serde_json::json!({
                "name": asset_name,
                "shape": shape,
                "dimensions_m": dims,
                "appearance": appearance,
                "physics": { "movable": movable, "graspable": graspable, "friction": friction },
                "expected_state_rev": rev,
            });
            if let Some(sname) = &surface_name {
                create_args["surface_name"] = serde_json::json!(sname);
            }
            let (_, next_rev) = disp
                .dispatch_tool("scene.create_asset", &create_args, Some(rev), None)
                .map_err(|e| e.to_string())?;
            rev = next_rev;
        }
        let _ = disp
            .dispatch_tool(
                "scene.patch",
                &serde_json::json!({
                    "instruction": format!("Add {name} at [{:.2}, {:.2}, {:.2}]", pos[0], pos[1], pos[2]),
                    "ops": [{
                        "op": "add",
                        "asset": asset_name,
                        "name": name,
                        "position_m": pos,
                        "yaw_deg": yaw_deg,
                    }],
                    "expected_state_rev": rev,
                }),
                Some(rev),
                None,
            )
            .map_err(|e| e.to_string())?;
        let count = self.sync_scene_export_to_ui(cx);
        self.agent_feed.push(AgentFeedItem::Tool {
            name: "nexus.add_object()".into(),
            detail: format!("{name} @ ({:.2}, {:.2}, {:.2})m · {count} obj", pos[0], pos[1], pos[2]),
            warn: false,
        });
        Ok(format!("Added {name} ({:.2}×{:.2}×{:.2} m) at ({:.2}, {:.2}, {:.2}) m into Nexus 3D.", dims[0], dims[1], dims[2], pos[0], pos[1], pos[2]))
    }

    fn agent_move_object(&mut self, cx: &mut Cx, act: &serde_json::Value) -> Result<String, String> {
        let disp = self
            .security_dispatcher
            .clone()
            .ok_or_else(|| "Control bus not initialized".to_string())?;
        let target = act["target"]
            .as_str()
            .or_else(|| act["name"].as_str())
            .ok_or_else(|| "move_object requires `target`".to_string())?;
        let pos = act["position_m"]
            .as_array()
            .ok_or_else(|| "move_object requires `position_m`".to_string())?;
        let p = [
            pos.first().and_then(serde_json::Value::as_f64).unwrap_or(1.4),
            pos.get(1).and_then(serde_json::Value::as_f64).unwrap_or(0.0),
            pos.get(2).and_then(serde_json::Value::as_f64).unwrap_or(0.0),
        ];
        let (_, rev) = disp
            .dispatch_tool("scene.get_state", &serde_json::json!({}), None, None)
            .map_err(|e| e.to_string())?;
        let mut op = serde_json::json!({
            "op": "pose",
            "target": target,
            "position_m": p,
        });
        if let Some(yaw) = act["yaw_deg"].as_f64() {
            op["yaw_deg"] = serde_json::json!(yaw);
        }
        let _ = disp
            .dispatch_tool(
                "scene.patch",
                &serde_json::json!({
                    "instruction": format!("Move {target} to [{:.2}, {:.2}, {:.2}]", p[0], p[1], p[2]),
                    "ops": [op],
                    "expected_state_rev": rev,
                }),
                Some(rev),
                None,
            )
            .map_err(|e| e.to_string())?;
        let _ = self.sync_scene_export_to_ui(cx);
        self.agent_feed.push(AgentFeedItem::Tool {
            name: "nexus.move_object()".into(),
            detail: format!("{target} → ({:.2}, {:.2}, {:.2})m", p[0], p[1], p[2]),
            warn: false,
        });
        Ok(format!("Moved {target} to ({:.2}, {:.2}, {:.2}) m in Nexus 3D.", p[0], p[1], p[2]))
    }

    fn agent_remove_object(&mut self, cx: &mut Cx, act: &serde_json::Value) -> Result<String, String> {
        let disp = self
            .security_dispatcher
            .clone()
            .ok_or_else(|| "Control bus not initialized".to_string())?;
        let target = act["target"]
            .as_str()
            .or_else(|| act["name"].as_str())
            .ok_or_else(|| "remove_object requires `target`".to_string())?;
        let (_, rev) = disp
            .dispatch_tool("scene.get_state", &serde_json::json!({}), None, None)
            .map_err(|e| e.to_string())?;
        let _ = disp
            .dispatch_tool(
                "scene.patch",
                &serde_json::json!({
                    "instruction": format!("Remove {target}"),
                    "ops": [{ "op": "remove", "target": target }],
                    "expected_state_rev": rev,
                }),
                Some(rev),
                None,
            )
            .map_err(|e| e.to_string())?;
        let count = self.sync_scene_export_to_ui(cx);
        self.agent_feed.push(AgentFeedItem::Tool {
            name: "nexus.remove_object()".into(),
            detail: format!("removed {target} · {count} left"),
            warn: false,
        });
        Ok(format!("Removed {target} from Nexus 3D ({count} objects left)."))
    }

    fn agent_clear_scene(&mut self, cx: &mut Cx) -> Result<String, String> {
        let disp = self
            .security_dispatcher
            .clone()
            .ok_or_else(|| "Control bus not initialized".to_string())?;
        let (state, rev) = disp
            .dispatch_tool("scene.get_state", &serde_json::json!({}), None, None)
            .map_err(|e| e.to_string())?;
        let ops: Vec<serde_json::Value> = state["instances"]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(|i| i["id"].as_str())
            .map(|id| serde_json::json!({ "op": "remove", "target": id }))
            .collect();
        if !ops.is_empty() {
            let _ = disp
                .dispatch_tool(
                    "scene.patch",
                    &serde_json::json!({
                        "instruction": "Clear scene",
                        "ops": ops,
                        "expected_state_rev": rev,
                    }),
                    Some(rev),
                    None,
                )
                .map_err(|e| e.to_string())?;
        }
        let _ = self.sync_scene_export_to_ui(cx);
        self.agent_feed.push(AgentFeedItem::Tool {
            name: "nexus.clear_scene()".into(),
            detail: "0 objects".into(),
            warn: false,
        });
        Ok("Cleared Nexus 3D scene.".into())
    }

    fn agent_resize_room(&mut self, cx: &mut Cx, act: &serde_json::Value) -> Result<String, String> {
        let disp = self
            .security_dispatcher
            .clone()
            .ok_or_else(|| "Control bus not initialized".to_string())?;
        let (_, rev) = disp
            .dispatch_tool("scene.get_state", &serde_json::json!({}), None, None)
            .map_err(|e| e.to_string())?;
        let (room, _) = disp
            .dispatch_tool(
                "scene.resize_room",
                &serde_json::json!({
                    "width_m": act["width_m"],
                    "depth_m": act["depth_m"],
                    "expected_state_rev": rev,
                }),
                Some(rev),
                None,
            )
            .map_err(|e| e.to_string())?;
        let _ = self.sync_scene_export_to_ui(cx);
        let [w, d] = [&room["room_m"][0], &room["room_m"][1]].map(|v| v.as_f64().unwrap_or_default());
        Ok(format!("Resized the room to {w:.2} × {d:.2} m."))
    }

    fn agent_set_environment(&mut self, act: &serde_json::Value) -> String {
        if let Some(g) = act["gravity_z"].as_f64() {
            self.nexus_gravity_z = (g as f32).clamp(-25.0, 25.0);
        }
        if let Some(f) = act["friction"].as_f64() {
            self.nexus_friction = (f as f32).clamp(0.05, 2.0);
        }
        if let Some(fx) = act["fixture"].as_str() {
            let compliant = fx.eq_ignore_ascii_case("compliant");
            self.backend
                .dispatch(Intent::Aisle(AisleAction::Fixture(compliant)));
        }
        self.persist_nexus_environment();
        let summary = format!(
            "g={:.2} m/s² · μ={:.2}",
            self.nexus_gravity_z,
            if self.nexus_friction > 0.01 { self.nexus_friction } else { 0.65 }
        );
        self.agent_feed.push(AgentFeedItem::Tool {
            name: "nexus.set_environment()".into(),
            detail: summary.clone(),
            warn: false,
        });
        summary
    }

    fn agent_save_scene(
        &mut self,
        cx: &mut Cx,
        name: Option<&str>,
    ) -> Result<dorobot_studio_core::survey::scene::Revision, String> {
        let disp = self
            .security_dispatcher
            .clone()
            .ok_or_else(|| "Control bus not initialized".to_string())?;
        let (_, rev) = disp
            .dispatch_tool("scene.get_state", &serde_json::json!({}), None, None)
            .map_err(|e| e.to_string())?;
        let mut args = serde_json::json!({ "expected_state_rev": rev });
        if let Some(n) = name.map(str::trim).filter(|s| !s.is_empty()) {
            args["name"] = serde_json::json!(n);
        }
        let (res, _) = disp
            .dispatch_tool("scene.save_revision", &args, Some(rev), None)
            .map_err(|e| e.to_string())?;
        let _ = self.sync_scene_export_to_ui(cx);
        let pin = dorobot_studio_core::survey::scene::Revision {
            id: res["scene_id"].as_str().unwrap_or("").to_owned(),
            revision: res["revision"].as_u64().unwrap_or(1),
        };
        let robot = self.backend.aisle().map_or(Robot::Nano, |w| w.robot);
        self.ui
            .task_binding(cx, ids!(aisle_task.project_task))
            .browse(cx, Some(pin.clone()), robot);
        self.agent_feed.push(AgentFeedItem::Tool {
            name: "scene.save_revision()".into(),
            detail: format!("{} · rev {}", res["name"].as_str().unwrap_or("Scene"), pin.revision),
            warn: false,
        });
        Ok(pin)
    }

    fn agent_bind_task(&mut self, cx: &mut Cx, act: &serde_json::Value) -> Result<String, String> {
        let instruction = act["instruction"]
            .as_str()
            .or_else(|| act["task"].as_str())
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .ok_or_else(|| "Task instruction cannot be empty".to_owned())?
            .to_owned();
        let task_name = act["name"]
            .as_str()
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(str::to_owned);
        let pickup_hint = act["pickup"]
            .as_str()
            .or_else(|| act["object"].as_str())
            .map(|s| s.trim().to_lowercase())
            .filter(|s| !s.is_empty());
        let surface_hint = act["surface"]
            .as_str()
            .or_else(|| act["placement"].as_str())
            .map(|s| s.trim().to_lowercase())
            .filter(|s| !s.is_empty());
        let criteria: Vec<String> = act["criteria"]
            .as_array()
            .map(|arr| {
                arr.iter()
                    .filter_map(|v| v.as_str().map(str::trim).filter(|s| !s.is_empty()).map(str::to_owned))
                    .collect()
            })
            .unwrap_or_default();

        let survey = dorobot_studio_core::survey::Survey::new(
            dorobot_studio_core::runtime::user_data().join("aisle/survey"),
        );
        let _ = survey.ensure_default_scenes();

        // Resolve target scene: explicit scene_name, current live SceneStore (saving revision if edited), or first saved scene.
        let mut candidate_pin: Option<dorobot_studio_core::survey::scene::Revision> = None;
        if let Some(sname) = act["scene_name"].as_str().map(str::trim).filter(|s| !s.is_empty()) {
            if let Ok(saved) = survey.scenes() {
                if let Some(found) = saved.iter().find(|s| s.name.eq_ignore_ascii_case(sname)) {
                    candidate_pin = found.reference();
                }
            }
        }
        if candidate_pin.is_none() {
            if let Some(bus) = self.control_bus.clone() {
                let (has_instances, needs_save, current_pin) = {
                    let store = bus.scene.lock().unwrap_or_else(|e| e.into_inner());
                    let exp = store.export_for_ui();
                    let insts = !exp.scene.instances.is_empty();
                    let unsaved = exp.scene.revision == 0 || exp.scene.id.is_empty();
                    let pin = exp.scene.reference();
                    (insts, unsaved, pin)
                };
                if has_instances {
                    if needs_save {
                        let sname = act["scene_name"]
                            .as_str()
                            .map(str::trim)
                            .filter(|s| !s.is_empty())
                            .map(str::to_owned)
                            .unwrap_or_else(|| survey.unique_scene_name("Workspace scene"));
                        candidate_pin = Some(self.agent_save_scene(cx, Some(&sname))?);
                    } else {
                        candidate_pin = self
                            .agent_save_scene(cx, act["scene_name"].as_str())
                            .ok()
                            .or(current_pin);
                    }
                }
            }
        }

        let pin = if let Some(p) = candidate_pin {
            p
        } else {
            let saved = survey.scenes().map_err(|e| e.to_string())?;
            saved
                .first()
                .and_then(|s| s.reference())
                .ok_or_else(|| {
                    if self.language == Language::Chinese {
                        "当前还没有已保存的场景。请先在「场景」页打开或保存一个场景。".to_owned()
                    } else {
                        "No saved scene available yet. Open or save a scene in Scene first.".to_owned()
                    }
                })?
        };

        let scene = survey.scene_revision(&pin).map_err(|e| e.to_string())?;
        let assets = survey.pinned_assets(&scene).map_err(|e| e.to_string())?;
        let robot = self.backend.aisle().map_or(Robot::Nano, |w| w.robot);

        let mut target_objects: Vec<String> = Vec::new();
        if let Some(arr) = act["target_objects"].as_array() {
            for v in arr {
                if let Some(s) = v.as_str().map(str::trim).filter(|s| !s.is_empty()) {
                    target_objects.push(s.to_owned());
                }
            }
        } else if let Some(kw) = pickup_hint.as_deref() {
            if let Some(inst) = scene
                .instances
                .iter()
                .find(|i| i.name.to_lowercase().contains(kw))
                .or_else(|| {
                    scene.instances.iter().find(|i| {
                        kw.split_whitespace()
                            .any(|w| w.len() >= 3 && i.name.to_lowercase().contains(w))
                    })
                })
            {
                target_objects.push(inst.name.clone());
            }
        }

        let mut target_surfaces: Vec<String> = Vec::new();
        if let Some(arr) = act["target_surfaces"].as_array() {
            for v in arr {
                if let Some(s) = v.as_str().map(str::trim).filter(|s| !s.is_empty()) {
                    target_surfaces.push(s.to_owned());
                }
            }
        } else if let Some(kw) = surface_hint.as_deref() {
            for inst in &scene.instances {
                if let Some(asset) = assets.get(&inst.asset) {
                    for surf in &asset.geometry.surfaces {
                        let label = format!("{} / {}", inst.name, surf.name);
                        if label.to_lowercase().contains(kw)
                            || kw
                                .split_whitespace()
                                .any(|w| w.len() >= 3 && label.to_lowercase().contains(w))
                        {
                            target_surfaces.push(label);
                            break;
                        }
                    }
                }
            }
        }

        // Save or update a first-class SavedTask document in the Task Library.
        let existing_tasks = survey.saved_tasks().unwrap_or_default();
        let desired_name = task_name.unwrap_or_else(|| {
            let trimmed: String = instruction.chars().take(36).collect();
            let base = trimmed.trim().trim_end_matches('.');
            if base.is_empty() {
                survey.unique_task_name("Task")
            } else {
                base.to_owned()
            }
        });
        let existing = existing_tasks
            .iter()
            .find(|t| t.name.eq_ignore_ascii_case(&desired_name));
        let task_doc = dorobot_studio_core::survey::task::SavedTask {
            placement_offset_m: existing.and_then(|t| t.placement_offset_m),
            nano_floor_transfer: existing.is_some_and(|t| t.nano_floor_transfer),
            id: existing.map(|t| t.id.clone()).unwrap_or_default(),
            revision: existing.map(|t| t.revision).unwrap_or(0),
            parent: existing.and_then(|t| t.parent.clone()),
            name: desired_name.clone(),
            robot: robot.name().to_owned(),
            scene: Some(pin.clone()),
            instruction: instruction.clone(),
            target_objects: target_objects.clone(),
            target_surfaces: target_surfaces.clone(),
            success_criteria: criteria.clone(),
            record_video: existing.map(|t| t.record_video).unwrap_or(true),
            video_fps: existing.map(|t| t.video_fps).unwrap_or(20),
        };
        let saved_doc = survey.save_task_doc(&task_doc, false).map_err(|e| e.to_string())?;

        let bound = survey
            .bind_saved_task(&pin, robot.name(), &saved_doc)
            .map_err(|e| e.to_string())?;
        // Bound from the task just saved: deleting that task later also removes this binding.
        let sha = survey.activate_task_from(&bound, &saved_doc.id).map_err(|e| e.to_string())?;
        self.update_bound_status();
        self.ui
            .text_input(cx, ids!(aisle_task.instruction))
            .set_text(cx, &instruction);
        let tb = self.ui.task_binding(cx, ids!(aisle_task.project_task));
        tb.browse(cx, Some(pin.clone()), robot);
        tb.set_instruction(cx, &instruction);
        self.agent_feed.push(AgentFeedItem::Tool {
            name: "task.bind_scene()".into(),
            detail: format!("{} · {} v{}", saved_doc.name, scene.name, pin.revision),
            warn: false,
        });
        Ok(if self.language == Language::Chinese {
            format!(
                "已保存并绑定任务「{}」v{}（场景：{} v{} · {}）。",
                saved_doc.name,
                saved_doc.revision,
                scene.name,
                pin.revision,
                &sha[..8]
            )
        } else {
            format!(
                "Saved & bound task '{}' v{} (scene {} v{} · {}).",
                saved_doc.name,
                saved_doc.revision,
                scene.name,
                pin.revision,
                &sha[..8]
            )
        })
    }

    fn agent_save_task(&mut self, cx: &mut Cx, act: &serde_json::Value) -> Result<String, String> {
        let survey = dorobot_studio_core::survey::Survey::new(
            dorobot_studio_core::runtime::user_data().join("aisle/survey"),
        );
        let robot = self.backend.aisle().map_or(Robot::Nano, |w| w.robot);
        let name = act["name"]
            .as_str()
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(str::to_owned)
            .unwrap_or_else(|| survey.unique_task_name("New task"));
        let instruction = act["instruction"]
            .as_str()
            .or_else(|| act["task"].as_str())
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .ok_or_else(|| "Task instruction cannot be empty".to_owned())?
            .to_owned();
        let criteria: Vec<String> = act["criteria"]
            .as_array()
            .map(|arr| {
                arr.iter()
                    .filter_map(|v| v.as_str().map(str::trim).filter(|s| !s.is_empty()).map(str::to_owned))
                    .collect()
            })
            .unwrap_or_default();
        let target_objects: Vec<String> = act["target_objects"]
            .as_array()
            .map(|arr| {
                arr.iter()
                    .filter_map(|v| v.as_str().map(str::trim).filter(|s| !s.is_empty()).map(str::to_owned))
                    .collect()
            })
            .unwrap_or_default();
        let target_surfaces: Vec<String> = act["target_surfaces"]
            .as_array()
            .map(|arr| {
                arr.iter()
                    .filter_map(|v| v.as_str().map(str::trim).filter(|s| !s.is_empty()).map(str::to_owned))
                    .collect()
            })
            .unwrap_or_default();
        let scene_pin = act["scene_name"]
            .as_str()
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .and_then(|sname| {
                survey
                    .scenes()
                    .ok()?
                    .into_iter()
                    .find(|s| s.name.eq_ignore_ascii_case(sname))
                    .and_then(|s| s.reference())
            })
            .or_else(|| survey.scenes().ok()?.first().and_then(|s| s.reference()));
        let existing_tasks = survey.saved_tasks().unwrap_or_default();
        let existing = existing_tasks
            .iter()
            .find(|t| t.name.eq_ignore_ascii_case(&name));
        let doc = dorobot_studio_core::survey::task::SavedTask {
            placement_offset_m: existing.and_then(|t| t.placement_offset_m),
            nano_floor_transfer: existing.is_some_and(|t| t.nano_floor_transfer),
            id: existing.map(|t| t.id.clone()).unwrap_or_default(),
            revision: existing.map(|t| t.revision).unwrap_or(0),
            parent: existing.and_then(|t| t.parent.clone()),
            name: name.clone(),
            robot: robot.name().to_owned(),
            scene: scene_pin.clone(),
            instruction: instruction.clone(),
            target_objects,
            target_surfaces,
            success_criteria: criteria,
            record_video: existing.map(|t| t.record_video).unwrap_or(true),
            video_fps: existing.map(|t| t.video_fps).unwrap_or(20),
        };
        let saved = survey.save_task_doc(&doc, false).map_err(|e| e.to_string())?;
        self.ui
            .task_binding(cx, ids!(aisle_task.project_task))
            .browse(cx, scene_pin, robot);
        self.agent_feed.push(AgentFeedItem::Tool {
            name: "task.save()".into(),
            detail: format!("{} · v{}", saved.name, saved.revision),
            warn: false,
        });
        Ok(if self.language == Language::Chinese {
            format!("已保存任务「{}」v{}。", saved.name, saved.revision)
        } else {
            format!("Saved task '{}' v{}.", saved.name, saved.revision)
        })
    }

    fn agent_delete_task(&mut self, cx: &mut Cx, act: &serde_json::Value) -> Result<String, String> {
        let query = act["name"]
            .as_str()
            .or_else(|| act["id"].as_str())
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .ok_or_else(|| "Specify a task name or id to delete".to_owned())?;
        let survey = dorobot_studio_core::survey::Survey::new(
            dorobot_studio_core::runtime::user_data().join("aisle/survey"),
        );
        let tasks = survey.saved_tasks().map_err(|e| e.to_string())?;
        let target = tasks
            .iter()
            .find(|t| t.name.eq_ignore_ascii_case(query) || t.id.eq_ignore_ascii_case(query))
            .ok_or_else(|| format!("Saved task '{query}' not found"))?;
        survey.delete_task_doc(&target.id).map_err(|e| e.to_string())?;
        let robot = self.backend.aisle().map_or(Robot::Nano, |w| w.robot);
        self.ui
            .task_binding(cx, ids!(aisle_task.project_task))
            .browse(cx, None, robot);
        self.agent_feed.push(AgentFeedItem::Tool {
            name: "task.delete()".into(),
            detail: target.name.clone(),
            warn: false,
        });
        Ok(if self.language == Language::Chinese {
            format!("已删除任务「{}」。", target.name)
        } else {
            format!("Deleted task '{}'.", target.name)
        })
    }

    fn agent_select_task(&mut self, cx: &mut Cx, act: &serde_json::Value) -> Result<String, String> {
        let query = act["name"]
            .as_str()
            .or_else(|| act["id"].as_str())
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .ok_or_else(|| "Specify a task name or id to select".to_owned())?;
        let survey = dorobot_studio_core::survey::Survey::new(
            dorobot_studio_core::runtime::user_data().join("aisle/survey"),
        );
        let tasks = survey.saved_tasks().map_err(|e| e.to_string())?;
        let target = tasks
            .iter()
            .find(|t| t.name.eq_ignore_ascii_case(query) || t.id.eq_ignore_ascii_case(query))
            .ok_or_else(|| format!("Saved task '{query}' not found"))?;
        let pin = target
            .scene
            .clone()
            .or_else(|| survey.scenes().ok()?.first().and_then(|s| s.reference()))
            .ok_or_else(|| "No saved scene available for this task".to_owned())?;
        let robot = self.backend.aisle().map_or(Robot::Nano, |w| w.robot);
        let bound = survey
            .bind_saved_task(&pin, robot.name(), target)
            .map_err(|e| e.to_string())?;
        let _ = survey.activate_task_from(&bound, &target.id).map_err(|e| e.to_string())?;
        self.update_bound_status();
        self.ui
            .text_input(cx, ids!(aisle_task.instruction))
            .set_text(cx, &target.instruction);
        let tb = self.ui.task_binding(cx, ids!(aisle_task.project_task));
        tb.browse(cx, Some(pin), robot);
        tb.set_instruction(cx, &target.instruction);
        self.agent_feed.push(AgentFeedItem::Tool {
            name: "task.select()".into(),
            detail: target.name.clone(),
            warn: false,
        });
        Ok(if self.language == Language::Chinese {
            format!("已切换到任务「{}」。", target.name)
        } else {
            format!("Selected task '{}'.", target.name)
        })
    }

    fn agent_delete_scene(&mut self, cx: &mut Cx, act: &serde_json::Value) -> Result<String, String> {
        let query = act["name"]
            .as_str()
            .or_else(|| act["id"].as_str())
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .ok_or_else(|| "Specify a scene name or id to delete".to_owned())?;
        let survey = dorobot_studio_core::survey::Survey::new(
            dorobot_studio_core::runtime::user_data().join("aisle/survey"),
        );
        let scenes = survey.scenes().map_err(|e| e.to_string())?;
        let target = scenes
            .iter()
            .find(|s| s.name.eq_ignore_ascii_case(query) || s.id.eq_ignore_ascii_case(query))
            .ok_or_else(|| format!("Saved scene '{query}' not found"))?;
        survey.delete_scene(&target.id).map_err(|e| e.to_string())?;
        let robot = self.backend.aisle().map_or(Robot::Nano, |w| w.robot);
        self.ui
            .task_binding(cx, ids!(aisle_task.project_task))
            .browse(cx, None, robot);
        self.agent_feed.push(AgentFeedItem::Tool {
            name: "scene.delete()".into(),
            detail: target.name.clone(),
            warn: false,
        });
        Ok(if self.language == Language::Chinese {
            format!("已删除场景「{}」。", target.name)
        } else {
            format!("Deleted scene '{}'.", target.name)
        })
    }

    fn agent_prepare_task(&mut self, cx: &mut Cx, act: &serde_json::Value) {
        let task = act["task"]
            .as_str()
            .or_else(|| act["instruction"].as_str())
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(str::to_owned)
            .or_else(|| {
                self.bound_status
                    .as_ref()
                    .map(|(_, instr)| instr.clone())
                    .filter(|s| !s.trim().is_empty())
            })
            .unwrap_or_else(|| AISLE_REFERENCE.to_owned());
        self.update_bound_status();
        self.navigate("aisle_task");
        self.task_view = TaskView::Controller;
        self.ui
            .text_input(cx, ids!(aisle_task.instruction))
            .set_text(cx, &task);
        let planner = if !self.agent_profile.connected {
            AislePlanner::Reference
        } else if self.agent_profile.runtime == dorobot_agent_bridge::RuntimeKind::Octos {
            AislePlanner::OctosDeepSeek
        } else {
            AislePlanner::Codex
        };
        let prev_prepared = self.backend.aisle().and_then(|w| w.prepared.clone());
        self.pending_task_ready_notify = Some((prev_prepared, task.clone()));
        self.agent_feed.push(AgentFeedItem::Tool {
            name: "task.prepare_controller()".into(),
            detail: task.chars().take(64).collect(),
            warn: false,
        });
        self.backend.dispatch(Intent::Aisle(AisleAction::Prepare {
            task,
            planner,
            revise: false,
        }));
    }

    /// The page the operator is on and what is selected there. A request carries it to the agent
    /// and the panel shows it, so both read "this" the same way.
    fn agent_focus(&self, cx: &mut Cx) -> agent_context::Focus {
        let page = self.pages.selected().unwrap_or("aisle_robot").to_owned();
        let mut focus = agent_context::Focus::new(&page);
        match page.as_str() {
            "aisle_robot" => {
                // The joint labels keep their last text after the Joints view is left.
                if self.ui.widget(cx, ids!(aisle_robot.joint_card)).visible() {
                    let joint = self.ui.label(cx, ids!(aisle_robot.joint_name)).text();
                    let limits = self.ui.label(cx, ids!(aisle_robot.joint_detail)).text();
                    focus = focus.subject("joint", &joint);
                    if focus.subject.is_some() {
                        focus = focus.fact("joint_limits", &limits);
                    }
                }
            }
            "aisle_scene" => {
                if let Some(bus) = &self.control_bus {
                    // Read on every frame for the context line: no copy of the scene or its assets.
                    let brief = bus.scene.lock().unwrap_or_else(|e| e.into_inner()).selection_brief();
                    focus = focus
                        .fact("scene", &brief.scene_name)
                        .fact("object_count", &brief.object_count.to_string());
                    if let Some(object) = brief.selected {
                        let [x, y, z] = object.position_m;
                        focus = focus
                            .subject("object", &object.name)
                            .fact("position_m", &format!("[{x:.3}, {y:.3}, {z:.3}]"))
                            .fact("yaw_deg", &format!("{:.1}", object.yaw_deg))
                            .fact("asset", object.asset_name.as_deref().unwrap_or_default());
                    }
                }
            }
            "aisle_task" => {
                focus = focus.fact(
                    "view",
                    match self.task_view {
                        TaskView::Scene => "scene binding",
                        TaskView::Controller => "controller",
                        TaskView::Skills => "skills",
                    },
                );
                // A failed lookup leaves its message where the scene name goes, and no instruction.
                if let Some((scene, instruction)) = self.bound_status.as_ref().filter(|(_, task)| !task.trim().is_empty()) {
                    focus = focus.subject("task", instruction).fact("bound_to_scene", scene);
                }
                if let Some(w) = self.backend.aisle() {
                    focus = focus.fact("controller_ready", if w.prepared.is_some() { "yes" } else { "no" });
                }
            }
            "aisle_run" => {
                if let Some(w) = self.backend.aisle() {
                    focus = focus
                        .fact("controller_ready", if w.prepared.is_some() { "yes" } else { "no" })
                        .fact("simulation_running", if w.running_local_trial() { "yes" } else { "no" });
                }
            }
            "aisle_octos" => {
                focus = focus.fact("view", "Octos skills");
            }
            _ => {
                // Evidence shows either the trial catalog or the last run.
                let catalog = self.ui.widget(cx, ids!(aisle_evidence.ev_catalog)).visible();
                let trial = catalog
                    .then(|| self.ui.trial_evidence(cx, ids!(aisle_evidence.ev_catalog)).selected_trial_brief())
                    .flatten();
                if let Some((label, facts)) = trial {
                    focus = focus.subject("trial", &label);
                    for (key, value) in facts {
                        focus = focus.fact(key, &value);
                    }
                } else if catalog {
                    focus = focus.fact("view", "experiment trials");
                } else if self.backend.aisle().is_some_and(|w| w.evidence.as_object().is_some_and(|o| !o.is_empty())) {
                    // Nothing to select here: the page shows the last run, which the request's
                    // `last_run` state describes.
                    focus = focus.fact("showing", "the last run");
                }
            }
        }
        focus
    }

    fn submit_agent_prompt(&mut self, cx: &mut Cx, prompt: String) {
        self.agent_open_override = Some(true);
        self.sync_bus_profile();
        let turn_id = format!("turn-{}", self.agent_feed.len() + 1);
        self.chat_model.push_user(&turn_id, &prompt);
        // Taken before anything below navigates: the page the operator asked from.
        let focus = self.agent_focus(cx);
        self.agent_feed.push(AgentFeedItem::User { text: prompt.clone(), context: focus.caption() });
        let lower = prompt.to_lowercase();

        if matches!(lower.trim(), "运行双臂搬运" | "运行双臂仿真" | "运行双臂搬运仿真" | "run dual-arm simulation") {
            self.pending_native_actions.push(serde_json::json!({"op":"run_dual_transfer"}));
            self.execute_native_agent_actions(cx);
            self.persist_agent_session();
            return;
        }
        // Offline local fallbacks ONLY when no coding agent is connected.
        // When a local coding agent (Codex / Claude Code / Octos) IS connected, route every
        // prompt through the real live native stdio bridge so the agent reasons and emits AISLE_ACTIONs.
        if !self.agent_profile.connected {
            if lower.contains("hardware") || lower.contains("preflight") || lower.contains("dds") || prompt.contains("硬件") {
                self.trigger_hardware_approval();
                self.persist_agent_session();
                return;
            }
            if lower.contains("joint") || lower.contains("urdf") || prompt.contains("关节") {
                self.navigate("aisle_robot");
                self.backend.dispatch(Intent::Aisle(AisleAction::Inspect));
                self.agent_feed.push(AgentFeedItem::Tool {
                    name: "robot.inspect_urdf()".into(),
                    detail: "loaded URDF kinematics".into(),
                    warn: false,
                });
                self.agent_feed.push(AgentFeedItem::Assistant {
                    speaker: "Studio Agent".into(),
                    text: "Opened Robot setup and loaded URDF joint limits. Connect a coding agent in ⚙ Agent setup for live AI assistance.".into(),
                });
                self.persist_agent_session();
                return;
            }
            if lower.contains("diagnose") || lower.contains("trial") || prompt.contains("诊断") {
                self.navigate("aisle_evidence");
                if let Some(disp) = &self.security_dispatcher {
                    let _ = disp.dispatch_tool("evidence.get_state", &serde_json::json!({}), None, None);
                }
                self.agent_feed.push(AgentFeedItem::Tool {
                    name: "evidence.get_state()".into(),
                    detail: "loaded telemetry & contacts".into(),
                    warn: false,
                });
                self.agent_feed.push(AgentFeedItem::Assistant {
                    speaker: "Studio Agent".into(),
                    text: "Opened Evidence offline. Connect a coding agent in ⚙ Agent setup for live AI trial diagnosis.".into(),
                });
                self.persist_agent_session();
                return;
            }
            if lower.contains("start simulation") || lower.contains("run sim") || prompt.contains("开始仿真") {
                self.navigate("aisle_run");
                if !self.agent_profile.policy.allows(SafetyTier::ComputeJob) {
                    let detail = self.refusal_text(&AgentError::ReadOnlyPolicyBlocked("run.start_simulation".into()));
                    self.agent_feed.push(AgentFeedItem::Tool {
                        name: "run.start_simulation()".into(),
                        detail,
                        warn: true,
                    });
                } else if self.backend.aisle().is_some_and(|w| w.prepared.is_some() && !w.busy()) {
                    self.backend.dispatch(Intent::Aisle(AisleAction::Run));
                    self.agent_feed.push(AgentFeedItem::Tool {
                        name: "run.start_simulation()".into(),
                        detail: "native Nexus solver started".into(),
                        warn: false,
                    });
                } else {
                    self.agent_feed.push(AgentFeedItem::Assistant {
                        speaker: "Studio Agent".into(),
                        text: "No prepared controller yet — open Task to define a task and prepare a controller, or connect a coding agent.".into(),
                    });
                }
                self.persist_agent_session();
                return;
            }
            self.agent_feed.push(AgentFeedItem::Assistant {
                speaker: "Studio Agent".into(),
                text: "No local coding agent is connected yet. Click ⚙ Agent setup in the toolbar to sign in and verify Codex, Claude Code, or Octos.".into(),
            });
            self.persist_agent_session();
            return;
        }
        // One turn at a time: a turn still in flight ends before the next one starts.
        self.stop_agent_turn("a new request was sent");
        let mut profile = self.agent_profile.clone();
        let runtime = profile.runtime;
        let yolo = profile.yolo_runtimes.contains(&runtime);
        self.turn_started_under = Some((profile.policy, runtime, yolo));
        let logged = self.audit_turn_event(
            "turn",
            &format!("started ({})", turn_sandbox_label(runtime, profile.policy, yolo)),
        );
        if !logged && (profile.policy.unrestricted_runtime() || yolo) {
            // No record, no unsandboxed runtime: this turn is confined like the default policy.
            profile.policy = AgentPolicy::default();
            profile.yolo_runtimes.remove(&runtime);
            self.turn_started_under = Some((profile.policy, runtime, false));
            self.agent_feed.push(AgentFeedItem::Tool {
                name: "Safety policy".into(),
                detail: "The audit log could not be written, so this turn runs in the read-only sandbox.".into(),
                warn: true,
            });
        }
        let model = profile.model_or_profile.clone();
        let page = focus.page.clone();
        let focus_block = focus.prompt_block();
        let (robot, urdf_rel) = self.backend.aisle().map_or(
            ("Adora Nano", "data/adora_nano/adora_nano.urdf"),
            |w| match w.robot {
                Robot::Nano => ("Adora Nano", "data/adora_nano/adora_nano.urdf"),
                Robot::G1 => ("Unitree G1", "data/g1/g1.urdf"),
            },
        );
        let sim_summary = self
            .backend
            .aisle()
            .filter(|w| w.evidence.is_object() && !w.evidence.as_object().unwrap().is_empty())
            .map(|w| {
                let ev = &w.evidence;
                let verdict = if ev["task_success"].as_bool().unwrap_or(false) {
                    "Passed"
                } else {
                    "Failed"
                };
                let req = ev["requested_delta"]
                    .as_f64()
                    .or_else(|| ev["requested_rad"].as_f64())
                    .unwrap_or(0.0);
                let meas = ev["measured_delta"]
                    .as_f64()
                    .or_else(|| ev["measured_rad"].as_f64())
                    .unwrap_or(0.0);
                let joint = ev["joint"]
                    .as_str()
                    .or_else(|| w.plan["joint"].as_str())
                    .unwrap_or("left_j2_pitch");
                let fixture = ev["fixture"].as_str().unwrap_or("standard");
                let kp = w.plan["kp"].as_f64().unwrap_or(14.0);
                let kd = w.plan["kd"].as_f64().unwrap_or(0.45);
                let tol = ev["tolerance_rad"].as_f64().unwrap_or(0.015);
                let contacts = ev["environment_contacts"]
                    .as_object()
                    .filter(|m| !m.is_empty())
                    .map(|m| serde_json::Value::Object(m.clone()).to_string())
                    .unwrap_or_else(|| "none".into());
                let err_msg = ev["error"].as_str().unwrap_or("none");
                format!(
                    "last_run={{verdict:{verdict}, joint:{joint}, fixture:{fixture}, kp:{kp:.2}, kd:{kd:.2}, requested:{req:+.4}rad, measured:{meas:+.5}rad, error:{:+.5}rad, tolerance:{tol:.3}rad, steps:{}, contacts:{contacts}, err:{err_msg}}}",
                    meas - req,
                    ev["steps"].as_u64().unwrap_or(0),
                )
            })
            .unwrap_or_else(|| "last_run=none".into());
        let env_json = self.build_nexus_env_json();
        let scene_summary = format!("nexus_env={env_json}");
        let task_view_name = match self.task_view {
            TaskView::Scene => "scene_binding",
            TaskView::Controller => "controller",
            TaskView::Skills => "skills",
        };
        let bound_summary = self
            .bound_status
            .as_ref()
            .map(|(lbl, instr)| format!("bound_task={{scene:{lbl:?}, instruction:{instr:?}}}"))
            .unwrap_or_else(|| "bound_task=none".into());
        let (graspable_summary, surface_summary, room_summary) = if let Some(bus) = &self.control_bus {
            let store = bus.scene.lock().unwrap_or_else(|e| e.into_inner());
            let exp = store.export_for_ui();
            let mut g_names = Vec::new();
            let mut s_names = Vec::new();
            let [w, d] = exp.scene.room_m;
            let objects: Vec<String> = exp
                .scene
                .instances
                .iter()
                .map(|i| format!("{} @ ({:.2}, {:.2}, {:.2})", i.name, i.position_m[0], i.position_m[1], i.position_m[2]))
                .collect();
            let room = format!("room_m=[{w:.2}, {d:.2}] (floor centred on the origin), scene_objects={objects:?}");
            for inst in &exp.scene.instances {
                if let Some(a) = exp.pinned.get(&inst.asset) {
                    if a.physics.graspable.value && a.physics.movable.value {
                        g_names.push(inst.name.clone());
                    }
                    if !a.physics.movable.value {
                        for s in &a.geometry.surfaces {
                            s_names.push(format!("{} / {}", inst.name, s.name));
                        }
                    }
                }
            }
            (format!("{g_names:?}"), format!("{s_names:?}"), room)
        } else {
            ("[]".to_owned(), "[]".to_owned(), "room_m=unknown".to_owned())
        };

        let cwd = profile
            .custom_workspace
            .as_deref()
            .filter(|s| !s.trim().is_empty())
            .map(std::path::PathBuf::from)
            .unwrap_or_else(dorobot_studio_core::runtime::root);

        let survey_ctx = dorobot_studio_core::survey::Survey::new(
            dorobot_studio_core::runtime::user_data().join("aisle/survey"),
        );
        let saved_scene_names: Vec<String> = survey_ctx
            .scenes()
            .unwrap_or_default()
            .into_iter()
            .map(|s| format!("{} (v{})", s.name, s.revision))
            .collect();
        let saved_task_names: Vec<String> = survey_ctx
            .saved_tasks()
            .unwrap_or_default()
            .into_iter()
            .map(|t| format!("{} (v{})", t.name, t.revision))
            .collect();

        let access_note = policy_prompt_note(&profile, &cwd);
        let full_prompt = format!(
            "You are the embedded robotics coding assistant inside AISLE Studio \
             (AI-driven Simulation & Learning Environment — a local Rust robotics workbench with local Nexus 3D multibody physics for URDF robots). \
             Current studio state: page={page}, task_view={task_view_name}, robot={robot}, urdf={urdf_rel}, {bound_summary}, \
             saved_scenes={saved_scene_names:?}, saved_tasks={saved_task_names:?}, \
             graspable_objects={graspable_summary}, placement_surfaces={surface_summary}, {room_summary}, {scene_summary}, {sim_summary}. \
             Do NOT ask unnecessary clarifying questions; respond in concise plain prose (no Markdown tables, no **asterisks**, no code fences).{access_note}\n\
             CRITICAL DISTINCTION — ROBOT TASK DEFINITION vs SCENE LAYOUT EDITING:\n\
             - When the user describes a ROBOT BEHAVIOR / GOAL (especially on page=aisle_task), \
               NEVER use move_object to teleport objects to the goal destination! Teleporting objects defeats the robot task.\n\
             - Instead, to define a robot task so it becomes Ready to run:\n\
               1) If the scene is missing objects or surfaces needed for the task, add them at their STARTING positions using add_object.\n\
               2) Emit bind_task to save & bind the task to the active scene (target_objects, target_surfaces, and criteria are all optional), AND emit prepare_task to synthesize the robot controller so the UI reports 'Ready to run'.\n\
               3) Only emit start_simulation if the user explicitly asked to run/start the simulation now; otherwise stop after prepare_task.\n\
             - For requests to simulate dual-arm transfer, explain that this requires a dedicated Dora scenario and must not be substituted with single-arm pickup. No hardware. For definition only, bind_task with 双臂搬运 in the instruction without running.\n\
             - Use move_object ONLY when the user explicitly asks to edit/reposition props or obstacles in the scene layout.\n\
             - Tasks and Scenes both support full CRUD (create, edit/save revision, select, delete) with unique names.\n\
             BUILDING A ROOM: positions are metres from the room centre, +Z up; the floor spans ±width/2 in X and ±depth/2 in Y.\n\
             - First size the room with resize_room to fit its purpose at real scale (for example a bedroom about 4 x 3.5 m, a meeting room about 6 x 4 m). If the request does not say what the room is for, choose a common purpose that fits and say which.\n\
             - Enclose it with walls: add_object boxes about 0.1 m thick and 2.5 m high along the room edges, just inside the floor, with movable and graspable false.\n\
             - Furnish it with real-world sizes, leaving the robot room to move.\n\
             Action directives (emit on their own lines using exact JSON syntax):\n\
             AISLE_ACTION: {{\"op\":\"select_robot\",\"robot\":\"Nano\"}}\n\
             AISLE_ACTION: {{\"op\":\"bind_task\",\"name\":\"Task title\",\"instruction\":\"Describe the robot goal\",\"target_objects\":[\"Object A\"],\"target_surfaces\":[\"Surface B\"],\"criteria\":[\"Success check\"]}}\n\
             AISLE_ACTION: {{\"op\":\"save_task\",\"name\":\"Task title\",\"instruction\":\"Describe the robot goal\",\"criteria\":[\"Optional criterion\"]}}\n\
             AISLE_ACTION: {{\"op\":\"select_task\",\"name\":\"Task title\"}}\n\
             AISLE_ACTION: {{\"op\":\"delete_task\",\"name\":\"Task title\"}}\n\
             AISLE_ACTION: {{\"op\":\"prepare_task\",\"task\":\"Describe the robot goal\"}}\n\
             AISLE_ACTION: {{\"op\":\"save_scene\",\"name\":\"Unique scene name\"}}\n\
             AISLE_ACTION: {{\"op\":\"delete_scene\",\"name\":\"Scene name\"}}\n\
             AISLE_ACTION: {{\"op\":\"add_object\",\"name\":\"Object name\",\"dimensions_m\":[0.1,0.1,0.1],\"position_m\":[0.5,0.0,0.0],\"yaw_deg\":0,\"appearance\":\"blue\",\"shape\":\"box\",\"movable\":true,\"graspable\":true,\"friction\":0.7}}\n\
             AISLE_ACTION: {{\"op\":\"move_object\",\"target\":\"Object name\",\"position_m\":[1.2,0.0,0.0],\"yaw_deg\":0}}\n\
             AISLE_ACTION: {{\"op\":\"remove_object\",\"target\":\"Object name\"}}\n\
             AISLE_ACTION: {{\"op\":\"clear_scene\"}}\n\
             AISLE_ACTION: {{\"op\":\"resize_room\",\"width_m\":6.0,\"depth_m\":4.0}}\n\
             AISLE_ACTION: {{\"op\":\"set_environment\",\"gravity_z\":-9.81,\"friction\":0.75,\"fixture\":\"standard\"}}\n\
             AISLE_ACTION: {{\"op\":\"run_dual_transfer\"}}\n\
             AISLE_ACTION: {{\"op\":\"start_simulation\"}}\n\
             AISLE_ACTION: {{\"op\":\"repair_and_rerun\"}}\n\
             AISLE_ACTION: {{\"op\":\"highlight_joint\",\"joint\":\"left_j2_pitch\"}}\n\
             AISLE_ACTION: {{\"op\":\"diagnose_evidence\"}}\n\
             AISLE_ACTION: {{\"op\":\"hardware_preflight\",\"endpoint\":\"en0@0\"}}\n\n\
             {focus_block}\n\n\
             User request: {prompt}"
        );

        let previous = self.chat_model.codex_thread.take();
        let mut resume = None;
        if runtime == RuntimeKind::Codex {
            // Use the effective permissions after any audit-related fallback.
            let yolo = profile.yolo_runtimes.contains(&runtime);
            resume = previous
                .filter(|t| t.policy == profile.policy && t.yolo == yolo && t.cwd == cwd && t.model == model)
                .map(|t| t.id).filter(|id| !id.is_empty());
            self.chat_model.codex_thread = Some(dorobot_agent_bridge::types::CodexThread {
                id: resume.clone().unwrap_or_default(),
                cwd: cwd.clone(),
                policy: profile.policy,
                yolo,
                model: model.clone(),
            });
        }
        if resume.is_none() {
            self.agent_conversation = Default::default();
        }
        let conversation = self.agent_conversation.clone();
        let (tx, rx) = mpsc::channel::<BridgeEvent>();
        self.agent_rx = Some(rx);
        let stop = dorobot_agent_bridge::TurnStop::default();
        let finished = Arc::new(std::sync::atomic::AtomicBool::new(false));
        self.turn_live = Some((stop.clone(), finished.clone()));
        self.agent_streaming_active = false;
        self.turn_dispatched_actions.clear();
        self.agent_feed.push(AgentFeedItem::Tool {
            name: format!("{} (native bridge)", runtime.display_name()),
            detail: format!("{model} · {} · no MCP", focus.caption()),
            warn: false,
        });
        std::thread::Builder::new()
            .name("aisle-native-agent-turn".into())
            .spawn(move || {
                match conversation.run_turn(
                    &profile,
                    &full_prompt,
                    &cwd,
                    &turn_id,
                    &tx,
                    || SignalToUI::set_ui_signal(),
                    &stop,
                    resume.as_deref(),
                ) {
                    // Stopped by its owner, who has said so in the conversation already.
                    Err(AgentError::Cancelled { .. }) => {}
                    Ok(reply) => {
                        if reply.trim().is_empty() {
                            let _ = tx.send(BridgeEvent::Notice(format!(
                                "{} turn finished with empty response.",
                                runtime.display_name()
                            )));
                        }
                    }
                    Err(err) => {
                        let _ = tx.send(BridgeEvent::Notice(format!(
                            "{} native bridge error: {err}",
                            runtime.display_name()
                        )));
                    }
                }
                finished.store(true, std::sync::atomic::Ordering::Release);
                SignalToUI::set_ui_signal();
            })
            .ok();
        self.persist_agent_session();
    }

    fn spawn_native_qualification(&mut self, runtimes: Vec<RuntimeKind>) {
        let cwd = self
            .agent_profile
            .custom_workspace
            .as_deref()
            .filter(|s| !s.trim().is_empty())
            .map(std::path::PathBuf::from)
            .filter(|p| p.is_dir())
            .unwrap_or_else(dorobot_studio_core::runtime::root);
        for rt in runtimes {
            if self
                .account_checks
                .iter()
                .any(|(pending, _)| *pending == rt)
            {
                continue;
            }
            let (tx, rx) = mpsc::channel();
            let cwd = cwd.clone();
            if std::thread::Builder::new()
                .name(format!("aisle-check-{}", rt.default_binary()))
                .spawn(move || {
                    let _ = tx.send(dorobot_agent_bridge::qualify_runtime(rt, &cwd));
                    SignalToUI::set_ui_signal();
                })
                .is_ok()
            {
                self.account_checks.push((rt, rx));
            } else if let Some(p) = self.provider_probes.iter_mut().find(|p| p.runtime == rt) {
                p.auth_detail = Some("Local account check could not start.".into());
            }
        }
    }

    fn reuse_verified_account(&mut self) {
        let was_first = self.account_preference == AccountPreference::FirstVerified;
        let target = self
            .account_preference
            .verified_runtime(self.agent_profile.runtime, &self.provider_probes);
        self.agent_profile.connected = target.is_some();
        if let Some(rt) = target {
            let models = agent_onboarding::runtime_models(rt, &self.provider_probes);
            let live_catalog = self
                .provider_probes
                .iter()
                .any(|p| p.runtime == rt && !p.live_models.is_empty());
            if rt != self.agent_profile.runtime
                || (live_catalog
                    && !models
                        .iter()
                        .any(|(id, _)| id == &self.agent_profile.model_or_profile))
            {
                if let Some((id, _)) = models.first() {
                    self.agent_profile.model_or_profile = id.clone();
                }
            }
            self.agent_profile.runtime = rt;
            self.account_preference = AccountPreference::Selected;
            if let Some(draft) = self.onboarding_draft.as_mut() {
                if was_first || draft.runtime == rt {
                    draft.runtime = rt;
                    draft.connected = true;
                    if live_catalog
                        && !models
                            .iter()
                            .any(|(id, _)| id == &draft.model_or_profile)
                    {
                        if let Some((id, _)) = models.first() {
                            draft.model_or_profile = id.clone();
                        }
                    }
                }
            }
        }
        self.sync_bus_profile();
    }

    fn execute_native_agent_actions(&mut self, cx: &mut Cx) {
        while !self.backend.aisle().is_some_and(|w| w.busy())
            && self.aisle_loop_stage == 0
            && !self.pending_native_actions.is_empty()
        {
            let act = self.pending_native_actions.remove(0);
            let op = act.get("op").and_then(|v| v.as_str()).unwrap_or("");
            let tier = native_action_tier(op);
            if tier != SafetyTier::RequiresHumanApproval && !self.agent_profile.policy.allows(tier) {
                let detail = self.refusal_text(&AgentError::ReadOnlyPolicyBlocked(op.to_owned()));
                self.agent_feed.push(AgentFeedItem::Tool {
                    name: format!("{op}()"),
                    detail,
                    warn: true,
                });
                if let Some(disp) = &self.security_dispatcher {
                    disp.audit_agent_event(&format!("agent.{op}"), tier, "rejected:read_only_policy");
                }
                continue;
            }
            match op {
                "run_aisle_loop" => {
                    self.agent_feed.push(AgentFeedItem::Tool {
                        name: "aisle.loop()".into(),
                        detail: "prepare -> native Nexus sim -> evidence".into(),
                        warn: false,
                    });
                    self.aisle_loop_prev_prepared =
                        self.backend.aisle().and_then(|w| w.prepared.clone());
                    self.aisle_loop_prev_selected =
                        self.backend.aisle().and_then(|w| w.selected.clone());
                    self.aisle_loop_stage = 1;
                    self.navigate("aisle_task");
                    self.backend.dispatch(Intent::Aisle(AisleAction::Prepare {
                        task: AISLE_REFERENCE.into(),
                        planner: AislePlanner::Reference,
                        revise: false,
                    }));
                    return;
                }
                "select_robot" => {
                    let req_robot = act["robot"].as_str().unwrap_or("Nano");
                    let target_robot = if req_robot.to_lowercase().contains("g1") {
                        Robot::G1
                    } else {
                        Robot::Nano
                    };
                    self.backend
                        .dispatch(Intent::Aisle(AisleAction::Select(target_robot)));
                    self.update_bound_status();
                    self.navigate("aisle_robot");
                    self.ui
                        .task_binding(cx, ids!(aisle_task.project_task))
                        .browse(cx, None, target_robot);
                    self.agent_feed.push(AgentFeedItem::Tool {
                        name: "robot.select()".into(),
                        detail: target_robot.name().into(),
                        warn: false,
                    });
                }
                "save_scene" => {
                    match self.agent_save_scene(cx, act["name"].as_str()) {
                        Ok(pin) => {
                            self.agent_feed.push(AgentFeedItem::Assistant {
                                speaker: "Studio Agent".into(),
                                text: if self.language == Language::Chinese {
                                    format!("已保存场景修订版 v{}。", pin.revision)
                                } else {
                                    format!("Saved scene revision v{}.", pin.revision)
                                },
                            });
                        }
                        Err(err) => {
                            self.agent_feed.push(AgentFeedItem::Tool {
                                name: "scene.save_revision()".into(),
                                detail: err,
                                warn: true,
                            });
                        }
                    }
                }
                "delete_scene" => {
                    match self.agent_delete_scene(cx, &act) {
                        Ok(summary) => {
                            self.agent_feed.push(AgentFeedItem::Assistant {
                                speaker: "Studio Agent".into(),
                                text: summary,
                            });
                        }
                        Err(err) => {
                            self.agent_feed.push(AgentFeedItem::Tool {
                                name: "scene.delete()".into(),
                                detail: err,
                                warn: true,
                            });
                        }
                    }
                }
                "create_task" | "save_task" => {
                    self.navigate("aisle_task");
                    self.task_view = TaskView::Scene;
                    match self.agent_save_task(cx, &act) {
                        Ok(summary) => {
                            self.agent_feed.push(AgentFeedItem::Assistant {
                                speaker: "Studio Agent".into(),
                                text: summary,
                            });
                        }
                        Err(err) => {
                            self.agent_feed.push(AgentFeedItem::Tool {
                                name: "task.save()".into(),
                                detail: err,
                                warn: true,
                            });
                        }
                    }
                }
                "select_task" => {
                    self.navigate("aisle_task");
                    self.task_view = TaskView::Scene;
                    match self.agent_select_task(cx, &act) {
                        Ok(summary) => {
                            self.agent_feed.push(AgentFeedItem::Assistant {
                                speaker: "Studio Agent".into(),
                                text: summary,
                            });
                        }
                        Err(err) => {
                            self.agent_feed.push(AgentFeedItem::Tool {
                                name: "task.select()".into(),
                                detail: err,
                                warn: true,
                            });
                        }
                    }
                }
                "delete_task" => {
                    self.navigate("aisle_task");
                    self.task_view = TaskView::Scene;
                    match self.agent_delete_task(cx, &act) {
                        Ok(summary) => {
                            self.agent_feed.push(AgentFeedItem::Assistant {
                                speaker: "Studio Agent".into(),
                                text: summary,
                            });
                        }
                        Err(err) => {
                            self.agent_feed.push(AgentFeedItem::Tool {
                                name: "task.delete()".into(),
                                detail: err,
                                warn: true,
                            });
                        }
                    }
                }
                "bind_task" => {
                    self.navigate("aisle_task");
                    self.task_view = TaskView::Scene;
                    match self.agent_bind_task(cx, &act) {
                        Ok(summary) => {
                            self.agent_feed.push(AgentFeedItem::Assistant {
                                speaker: "Studio Agent".into(),
                                text: summary,
                            });
                        }
                        Err(err) => {
                            self.agent_feed.push(AgentFeedItem::Tool {
                                name: "task.bind_scene()".into(),
                                detail: err,
                                warn: true,
                            });
                        }
                    }
                }
                "prepare_task" => {
                    self.agent_prepare_task(cx, &act);
                    return;
                }
                "hardware_preflight" => {
                    self.trigger_hardware_approval();
                    return;
                }
                "run_dual_transfer" => {
                    self.navigate("aisle_run");
                    self.agent_feed.push(AgentFeedItem::Tool {
                        name: "run_dual_transfer()".into(),
                        detail: "官方仿真未配置当前双臂任务。请在 Dora 技能工厂定义双臂场景和验收条件，未启动其他任务。".into(),
                        warn: true,
                    });
                    return;
                }
                "start_simulation" => {
                    self.persist_nexus_environment();
                    self.update_bound_status();
                    let controller_ready = self.backend.aisle().is_some_and(|w| {
                        w.prepared.is_some()
                            && w.plan["bound_task_sha256"].as_str() == self.bound_digest.as_deref()
                    });
                    if controller_ready {
                        self.navigate("aisle_run");
                        self.backend.dispatch(Intent::Aisle(AisleAction::Run));
                    } else {
                        // Auto-prepare a matching controller first, then run Nexus 3D automatically!
                        let task = self
                            .bound_status
                            .as_ref()
                            .map(|(_, instr)| instr.clone())
                            .filter(|s| !s.trim().is_empty())
                            .unwrap_or_else(|| AISLE_REFERENCE.to_owned());
                        let planner = if !self.agent_profile.connected {
                            AislePlanner::Reference
                        } else if self.agent_profile.runtime == dorobot_agent_bridge::RuntimeKind::Octos {
                            AislePlanner::OctosDeepSeek
                        } else {
                            AislePlanner::Codex
                        };
                        self.aisle_loop_prev_prepared =
                            self.backend.aisle().and_then(|w| w.prepared.clone());
                        self.aisle_loop_prev_selected =
                            self.backend.aisle().and_then(|w| w.selected.clone());
                        self.aisle_loop_stage = 1;
                        self.navigate("aisle_task");
                        self.task_view = TaskView::Controller;
                        self.backend.dispatch(Intent::Aisle(AisleAction::Prepare {
                            task,
                            planner,
                            revise: false,
                        }));
                    }
                    return;
                }
                "add_object" => {
                    self.navigate("aisle_scene");
                    match self.agent_add_object(cx, &act) {
                        Ok(summary) => {
                            self.agent_feed.push(AgentFeedItem::Preview {
                                summary,
                                applied: true,
                            });
                        }
                        Err(err) => {
                            self.agent_feed.push(AgentFeedItem::Tool {
                                name: "nexus.add_object()".into(),
                                detail: err,
                                warn: true,
                            });
                        }
                    }
                }
                "move_object" => {
                    self.navigate("aisle_scene");
                    match self.agent_move_object(cx, &act) {
                        Ok(summary) => {
                            self.agent_feed.push(AgentFeedItem::Preview {
                                summary,
                                applied: true,
                            });
                        }
                        Err(err) => {
                            self.agent_feed.push(AgentFeedItem::Tool {
                                name: "nexus.move_object()".into(),
                                detail: err,
                                warn: true,
                            });
                        }
                    }
                }
                "remove_object" => {
                    self.navigate("aisle_scene");
                    match self.agent_remove_object(cx, &act) {
                        Ok(summary) => {
                            self.agent_feed.push(AgentFeedItem::Preview {
                                summary,
                                applied: true,
                            });
                        }
                        Err(err) => {
                            self.agent_feed.push(AgentFeedItem::Tool {
                                name: "nexus.remove_object()".into(),
                                detail: err,
                                warn: true,
                            });
                        }
                    }
                }
                "resize_room" => {
                    self.navigate("aisle_scene");
                    match self.agent_resize_room(cx, &act) {
                        Ok(summary) => {
                            self.agent_feed.push(AgentFeedItem::Preview {
                                summary,
                                applied: true,
                            });
                        }
                        Err(err) => {
                            self.agent_feed.push(AgentFeedItem::Tool {
                                name: "nexus.resize_room()".into(),
                                detail: err,
                                warn: true,
                            });
                        }
                    }
                }
                "clear_scene" => {
                    self.navigate("aisle_scene");
                    match self.agent_clear_scene(cx) {
                        Ok(summary) => {
                            self.agent_feed.push(AgentFeedItem::Preview {
                                summary,
                                applied: true,
                            });
                        }
                        Err(err) => {
                            self.agent_feed.push(AgentFeedItem::Tool {
                                name: "nexus.clear_scene()".into(),
                                detail: err,
                                warn: true,
                            });
                        }
                    }
                }
                "set_environment" => {
                    let _ = self.agent_set_environment(&act);
                }
                "highlight_joint" => {
                    self.navigate("aisle_robot");
                    self.backend.dispatch(Intent::Aisle(AisleAction::Inspect));
                    return;
                }
                "repair_and_rerun" => {
                    let repair_task = self
                        .backend
                        .aisle()
                        .map(|w| {
                            let joint = w.evidence["joint"]
                                .as_str()
                                .or_else(|| w.plan["joint"].as_str())
                                .unwrap_or("left_j2_pitch");
                            let target = w.evidence["requested_delta"]
                                .as_f64()
                                .or_else(|| w.plan["delta_rad"].as_f64())
                                .unwrap_or(0.10);
                            let fixture = w.evidence["fixture"].as_str().unwrap_or("standard");
                            format!(
                                "Repair failed controller for {joint} to reach {target:+.3} rad within 0.015 rad tolerance on {fixture} fixture"
                            )
                        })
                        .unwrap_or_else(|| AISLE_REFERENCE.into());
                    self.agent_feed.push(AgentFeedItem::Tool {
                        name: "aisle.repair_controller()".into(),
                        detail: "revise gains -> native Nexus sim -> evidence".into(),
                        warn: false,
                    });
                    self.aisle_loop_prev_prepared =
                        self.backend.aisle().and_then(|w| w.prepared.clone());
                    self.aisle_loop_prev_selected =
                        self.backend.aisle().and_then(|w| w.selected.clone());
                    self.aisle_loop_stage = 1;
                    self.navigate("aisle_task");
                    self.backend.dispatch(Intent::Aisle(AisleAction::Prepare {
                        task: repair_task,
                        planner: AislePlanner::Codex,
                        revise: true,
                    }));
                    return;
                }
                "diagnose_evidence" => {
                    let failed = self
                        .backend
                        .aisle()
                        .is_some_and(|w| w.evidence["task_success"].as_bool() == Some(false));
                    if failed && self.agent_profile.policy.allows(SafetyTier::ComputeJob) {
                        let repair_task = self
                            .backend
                            .aisle()
                            .map(|w| {
                                let joint = w.evidence["joint"]
                                    .as_str()
                                    .or_else(|| w.plan["joint"].as_str())
                                    .unwrap_or("left_j2_pitch");
                                let target = w.evidence["requested_delta"]
                                    .as_f64()
                                    .or_else(|| w.plan["delta_rad"].as_f64())
                                    .unwrap_or(0.10);
                                let fixture = w.evidence["fixture"].as_str().unwrap_or("standard");
                                format!(
                                    "Repair failed controller for {joint} to reach {target:+.3} rad within 0.015 rad tolerance on {fixture} fixture"
                                )
                            })
                            .unwrap_or_else(|| AISLE_REFERENCE.into());
                        self.agent_feed.push(AgentFeedItem::Tool {
                            name: "aisle.repair_controller()".into(),
                            detail: "revise gains -> native Nexus sim -> evidence".into(),
                            warn: false,
                        });
                        self.aisle_loop_prev_prepared =
                            self.backend.aisle().and_then(|w| w.prepared.clone());
                        self.aisle_loop_prev_selected =
                            self.backend.aisle().and_then(|w| w.selected.clone());
                        self.aisle_loop_stage = 1;
                        self.navigate("aisle_task");
                        self.backend.dispatch(Intent::Aisle(AisleAction::Prepare {
                            task: repair_task,
                            planner: AislePlanner::Codex,
                            revise: true,
                        }));
                        return;
                    } else {
                        self.navigate("aisle_evidence");
                    }
                }
                _ => {}
            }
        }
        // Notify user clearly in Studio Agent once a requested task controller finishes preparing -> Ready to run!
        if let Some((prev_prepared, task_text)) = self.pending_task_ready_notify.clone() {
            if let Some(w) = self.backend.aisle() {
                if !w.busy() && w.prepared.is_some() && w.prepared != prev_prepared {
                    self.pending_task_ready_notify = None;
                    let joint = w.plan["joint"].as_str().unwrap_or("left_j2_pitch");
                    let delta = w.plan["delta_rad"].as_f64().unwrap_or(0.0);
                    let kp = w.plan["kp"].as_f64().unwrap_or(14.0);
                    let kd = w.plan["kd"].as_f64().unwrap_or(0.45);
                    let bound_note = self
                        .bound_status
                        .as_ref()
                        .map(|(lbl, _)| lbl.clone())
                        .unwrap_or_else(|| i18n::text(self.language, "Active workspace"));
                    let ready_msg = if self.language == Language::Chinese {
                        format!(
                            "✓ 任务已就绪，可运行仿真（Ready to run）· 场景：{bound_note} · 控制器：{joint} ({delta:+.3} rad, Kp {kp:.1}, Kd {kd:.2})。点击「打开运行」或让我「启动仿真」即可开始。"
                        )
                    } else {
                        format!(
                            "✓ Ready to run · Scene: {bound_note} · Controller: {joint} ({delta:+.3} rad, Kp {kp:.1}, Kd {kd:.2}) for '{task_text}'. Click Open Run or ask me to start simulation."
                        )
                    };
                    if let Some(AgentFeedItem::Assistant { text, .. }) = self
                        .agent_feed
                        .iter_mut()
                        .rev()
                        .find(|i| matches!(i, AgentFeedItem::Assistant { text, .. } if text.contains("Running requested") || text.contains("正在执行")))
                    {
                        *text = ready_msg.clone();
                    } else {
                        self.agent_feed.push(AgentFeedItem::Assistant {
                            speaker: "Studio Agent".into(),
                            text: ready_msg,
                        });
                    }
                    self.persist_agent_session();
                }
            }
        }
        // Advance staged native AISLE loop deterministically ONLY after the new Prepare revision
        // and new Run directory are published (eliminating stale-state races).
        if let Some(w) = self.backend.aisle() {
            if self.aisle_loop_stage == 1
                && !w.busy()
                && w.prepared.is_some()
                && w.prepared != self.aisle_loop_prev_prepared
            {
                self.aisle_loop_prev_selected = w.selected.clone();
                self.aisle_loop_stage = 2;
                self.navigate("aisle_run");
                self.backend.dispatch(Intent::Aisle(AisleAction::Run));
            } else if self.aisle_loop_stage == 2
                && !w.busy()
                && w.selected != self.aisle_loop_prev_selected
                && w.evidence.get("task_success").is_some()
            {
                let passed = w.evidence["task_success"].as_bool().unwrap_or(false);
                let measured = w.evidence["measured_delta"]
                    .as_f64()
                    .or_else(|| w.evidence["measured_rad"].as_f64())
                    .unwrap_or(0.0);
                let steps = w.evidence["steps"].as_u64().unwrap_or(0);
                self.aisle_loop_stage = 0;
                self.navigate("aisle_evidence");
                let summary = if self.language == Language::Chinese {
                    format!(
                        "AISLE 闭环完成 · {} · 实测 {:+.5} rad（{} 步）",
                        if passed { "通过" } else { "未通过" },
                        measured,
                        steps
                    )
                } else {
                    format!(
                        "AISLE loop complete · {} · measured {:+.5} rad ({} steps)",
                        if passed { "Passed" } else { "Failed" },
                        measured,
                        steps
                    )
                };
                if let Some(AgentFeedItem::Assistant { text, .. }) = self
                    .agent_feed
                    .iter_mut()
                    .rev()
                    .find(|i| matches!(i, AgentFeedItem::Assistant { text, .. } if text.contains("Running requested") || text.contains("正在执行")))
                {
                    *text = summary.clone();
                } else {
                    self.agent_feed.push(AgentFeedItem::Assistant {
                        speaker: "Studio Agent".into(),
                        text: summary,
                    });
                }
            }
        }
    }

    fn poll_agent_bridge(&mut self) -> bool {
        let mut changed = false;
        let mut completed_probes = Vec::new();
        self.account_checks.retain(|(rt, rx)| {
            let result = rx.try_recv();
            if matches!(result, Err(mpsc::TryRecvError::Empty)) {
                return true;
            }
            match result {
                Ok(probe) => {
                    if let Some(slot) = self.provider_probes.iter_mut().find(|p| p.runtime == *rt) {
                        *slot = probe.clone();
                    } else {
                        self.provider_probes.push(probe.clone());
                    }
                    completed_probes.push(probe);
                }
                Err(_) => {
                    if let Some(slot) = self.provider_probes.iter_mut().find(|p| p.runtime == *rt) {
                        slot.auth_verified = false;
                        slot.auth_detail = Some("Local account check did not finish.".into());
                    }
                }
            }
            changed = true;
            false
        });
        if changed {
            self.reuse_verified_account();
            let saved = (self.agent_profile.runtime, self.agent_profile.connected);
            for probe in &completed_probes {
                if let Some(draft) = self.onboarding_draft.as_mut() {
                    if probe.runtime == draft.runtime {
                        if !probe.live_models.is_empty()
                            && !probe.live_models.iter().any(|(id, _)| id == &draft.model_or_profile)
                        {
                            draft.model_or_profile = probe.live_models[0].0.clone();
                        }
                        if draft.runtime == saved.0 {
                            draft.connected = saved.1;
                        }
                    }
                }
            }
        }
        let mut disconnected = false;
        if let Some(rx) = &self.agent_rx {
            loop {
                let ev = match rx.try_recv() {
                    Ok(ev) => ev,
                    Err(mpsc::TryRecvError::Empty) => break,
                    Err(mpsc::TryRecvError::Disconnected) => {
                        disconnected = true;
                        break;
                    }
                };
                changed = true;
                match ev {
                    BridgeEvent::SessionReady { runtime: RuntimeKind::Codex, session_id: Some(id), .. } => {
                        if let Some(thread) = &mut self.chat_model.codex_thread {
                            thread.id = id;
                            self.persist_agent_session();
                        }
                    }
                    BridgeEvent::AssistantDelta { text, .. } => {
                        if self.agent_streaming_active {
                            if let Some(AgentFeedItem::Assistant { text: cur, .. }) =
                                self.agent_feed.last_mut()
                            {
                                cur.push_str(&text);
                                continue;
                            }
                        }
                        self.agent_streaming_active = true;
                        self.agent_feed.push(AgentFeedItem::Assistant {
                            speaker: self.agent_profile.runtime.display_name().into(),
                            text,
                        });
                    }
                    BridgeEvent::AssistantMessage { text, .. } => {
                        let mut extracted_action = false;
                        for line in text.lines() {
                            if let Some(json_str) = line.trim().strip_prefix("AISLE_ACTION:") {
                                if let Ok(v) = serde_json::from_str::<serde_json::Value>(json_str.trim()) {
                                    if !self.turn_dispatched_actions.contains(&v) {
                                        self.turn_dispatched_actions.push(v.clone());
                                        self.pending_native_actions.push(v);
                                    }
                                    extracted_action = true;
                                }
                            }
                        }
                        let clean: String = text
                            .lines()
                            .filter(|l| !l.trim().starts_with("AISLE_ACTION:"))
                            .collect::<Vec<_>>()
                            .join("\n")
                            .trim()
                            .to_owned();
                        let display = if !clean.is_empty() {
                            clean
                        } else if extracted_action {
                            "Running requested AISLE Studio action…".to_owned()
                        } else {
                            String::new()
                        };
                        if self.agent_streaming_active {
                            if let Some(AgentFeedItem::Assistant { text: cur, .. }) =
                                self.agent_feed.last_mut()
                            {
                                if !display.is_empty() {
                                    *cur = display;
                                }
                                self.agent_streaming_active = false;
                                continue;
                            }
                        }
                        self.agent_streaming_active = false;
                        if !display.is_empty() {
                            self.agent_feed.push(AgentFeedItem::Assistant {
                                speaker: self.agent_profile.runtime.display_name().into(),
                                text: display,
                            });
                        }
                    }
                    BridgeEvent::TurnCompleted { .. } => {
                        if self.agent_streaming_active {
                            if let Some(AgentFeedItem::Assistant { text: cur, .. }) =
                                self.agent_feed.last_mut()
                            {
                                let mut extracted_action = false;
                                for line in cur.lines() {
                                    if let Some(json_str) = line.trim().strip_prefix("AISLE_ACTION:") {
                                        if let Ok(v) = serde_json::from_str::<serde_json::Value>(json_str.trim()) {
                                            if !self.turn_dispatched_actions.contains(&v) {
                                                self.turn_dispatched_actions.push(v.clone());
                                                self.pending_native_actions.push(v);
                                            }
                                            extracted_action = true;
                                        }
                                    }
                                }
                                let cleaned: String = cur
                                    .lines()
                                    .filter(|l| !l.trim().starts_with("AISLE_ACTION:"))
                                    .collect::<Vec<_>>()
                                    .join("\n")
                                    .trim()
                                    .to_owned();
                                if !cleaned.is_empty() {
                                    *cur = cleaned;
                                } else if extracted_action {
                                    *cur = "Running requested AISLE Studio action…".to_owned();
                                }
                            }
                        }
                        self.agent_streaming_active = false;
                        // The turn is over for its owner: a request sent from now on does not
                        // "stop" it, even while its thread is still putting the process away.
                        self.turn_live = None;
                        self.persist_agent_session();
                    }
                    BridgeEvent::ToolStarted { name, detail, .. } => {
                        // What the runtime set out to do on this computer, outside the Studio
                        // tools: a command, a file change, a tool of its own. Whether it went
                        // through is in the entries that follow (a host decision, the end).
                        let (policy, runtime, yolo) = self.turn_started_under.unwrap_or((
                            self.agent_profile.policy,
                            self.agent_profile.runtime,
                            self.agent_profile
                                .yolo_runtimes
                                .contains(&self.agent_profile.runtime),
                        ));
                        self.audit_turn_event(
                            &name,
                            &format!("requested ({}): {detail}", turn_sandbox_label(runtime, policy, yolo)),
                        );
                        self.agent_feed.push(AgentFeedItem::Tool {
                            name,
                            detail,
                            warn: false,
                        });
                    }
                    BridgeEvent::ToolCompleted { name, detail, .. } => {
                        self.audit_turn_event(&name, &format!("ended: {detail}"));
                    }
                    BridgeEvent::ApprovalRequested { tool, title, args_summary, .. } => {
                        // The runtime asked the host for leave; the host answered by policy.
                        let answer = if title.contains("(accept)") {
                            "accepted by host"
                        } else {
                            "declined by host"
                        };
                        self.audit_turn_event("approval", &format!("{answer}: {tool} {args_summary}"));
                    }
                    BridgeEvent::Notice(text) => {
                        self.agent_streaming_active = false;
                        self.agent_feed.push(AgentFeedItem::Assistant {
                            speaker: "Studio Agent".into(),
                            text,
                        });
                    }
                    _ => {}
                }
            }
        }
        // A failed request may close its channel without a TurnCompleted event.
        if disconnected {
            self.agent_rx = None;
            self.agent_streaming_active = false;
            self.turn_live = None;
            changed = true;
        }
        if let (Some(started), Some(pending)) = (self.approval_started, self.pending_approval.as_mut()) {
            let elapsed = started.elapsed().as_secs();
            let rem = dorobot_agent_bridge::APPROVAL_DEFAULT_DENY_SECS.saturating_sub(elapsed);
            if pending.remaining_secs != rem {
                changed = true;
            }
            pending.remaining_secs = rem;
            if rem == 0 {
                let timed_out = pending.request_id.clone();
                self.pending_approval = None;
                self.approval_started = None;
                if let Some(disp) = &self.security_dispatcher {
                    disp.decide_approval(&timed_out, false);
                }
                self.set_approval_status(&timed_out, "Timed out (denied)");
                self.agent_feed.push(AgentFeedItem::Assistant {
                    speaker: "Studio Agent".into(),
                    text: "Approval timed out (default deny enforced by AISLE Studio host).".into(),
                });
            }
        }
        changed
    }

    /// Keeps every header button on screen. The workflow tabs sit in the middle of the window
    /// while both sides have room for what they hold. When they do not (a narrow window, or one
    /// more button such as Stop All during a run) the centring goes first, then the brand
    /// shortens, then it leaves; the buttons stay. Works from the sizes of the last frame drawn,
    /// so a button that has just appeared is taken into account one frame later.
    fn sync_header_fit(&mut self, cx: &mut Cx) {
        let left = self.ui.widget(cx, ids!(header_left)).area().rect(cx);
        let tabs_w = self.ui.widget(cx, ids!(tabs)).area().rect(cx).size.x;
        if tabs_w <= 0.0 || left.size.x <= 0.0 {
            return; // nothing drawn yet
        }
        let brand = self.ui.widget(cx, ids!(brand)).area().rect(cx);
        if self.header_fit <= 1 && brand.size.x > 0.0 {
            self.brand_full_w = self.brand_full_w.max(brand.size.x);
            self.header_lead = (brand.pos.x - left.pos.x).max(0.0);
        }
        let busy = self.backend.aisle().is_some_and(|w| w.busy()) || self.agent_turn_in_flight();
        let shown = [
            (ids!(shell_stop_all), busy),
            (ids!(agent_setup_btn), !self.replay),
            (ids!(agent_toggle_btn), !self.replay && self.window_width >= 940.0),
            (ids!(back), self.replay),
            (ids!(lang_toggle), true),
            (ids!(theme_toggle), true),
        ];
        let mut right_w = 0.0;
        let mut count = 0.0;
        for (id, visible) in shown {
            if visible {
                right_w += self.ui.widget(cx, id).area().rect(cx).size.x;
                count += 1.0;
            }
        }
        right_w += 6.0 * (count - 1.0_f64).max(0.0);
        // Window width less the header's own padding (14 + 14 from where the left group starts),
        // the two 4 px gaps around the tabs, and the tabs.
        let room = self.window_width - left.pos.x - 14.0 - 8.0 - tabs_w;
        let full = self.header_lead + self.brand_full_w;
        let short = self.header_lead + self.brand_full_w * 0.5;
        let fit = if room >= 2.0 * full.max(right_w) {
            0
        } else if room >= full + right_w {
            1
        } else if room >= short + right_w {
            2
        } else {
            3
        };
        if fit == self.header_fit {
            return;
        }
        self.header_fit = fit;
        let mut group = self.ui.widget(cx, ids!(header_left));
        if fit == 0 {
            script_apply_eval!(cx, group, {width: mod.turtle.Fill});
        } else {
            script_apply_eval!(cx, group, {width: mod.turtle.Fit});
        }
        self.ui
            .label(cx, ids!(brand))
            .set_text(cx, if fit >= 2 { "AISLE" } else { "AISLE Studio" });
        self.ui.widget(cx, ids!(brand)).set_visible(cx, fit < 3);
        self.ui.redraw(cx);
    }

    fn sync_agent_and_overlays(&mut self, cx: &mut Cx) {
        let light = frame::light_mode();
        let connected = self.agent_profile.connected;
        let conn_f = if connected { 1.0 } else { 0.0 };
        let open = self.agent_visible();
        let wide_header = self.window_width >= 1160.0;

        self.ui
            .widget(cx, ids!(agent_setup_btn))
            .set_visible(cx, !self.replay);
        // Under Full access the button that leads to the policy says so: unlike the status
        // bar it is on every page (the Scene editor hides the status bar).
        let full_access = self.agent_profile.policy == AgentPolicy::FullAccess;
        let setup_label = match (full_access, wide_header) {
            (true, true) => format!("⚠ {}", i18n::text(self.language, "Full access")),
            (true, false) => "⚠".to_owned(),
            (false, true) => i18n::text(self.language, "⚙ Agent setup"),
            (false, false) => "⚙".to_owned(),
        };
        self.ui.button(cx, ids!(agent_setup_btn)).set_text(cx, &setup_label);
        frame::sync_nav_button(cx, &self.ui.widget(cx, ids!(agent_setup_btn)), self.onboarding_open, light);

        let toggle_label = if self.window_width >= 1180.0 {
            format!("{} ⌘J", i18n::text(self.language, "Agent"))
        } else {
            i18n::text(self.language, "Agent")
        };
        self.ui.button(cx, ids!(agent_toggle_btn)).set_text(cx, &toggle_label);
        self.ui
            .widget(cx, ids!(agent_toggle_btn))
            .set_visible(cx, !self.replay && self.window_width >= 940.0);
        self.sync_header_fit(cx);
        let mut toggle_w = self.ui.widget(cx, ids!(agent_toggle_btn));
        let on_f = if open { 1.0 } else { 0.0 };
        script_apply_eval!(cx, toggle_w, {
            draw_bg +: {light: #(light), on: #(on_f), connected: #(conn_f)}
            draw_text +: {light: #(light), on: #(on_f)}
        });

        self.ui
            .widget(cx, ids!(agent_onboarding_slot))
            .set_visible(cx, self.onboarding_open && !self.replay);
        if self.onboarding_open && !self.replay {
            let can_save = self.setup_can_save();
            self.ui.agent_onboarding_pane(cx, ids!(agent_onboarding)).sync_profile(
                cx,
                self.onboarding_draft.as_ref().unwrap_or(&self.agent_profile),
                &self.provider_probes,
                self.onboarding_advanced,
                can_save,
            );
        }

        // Responsive layout: on narrow windows (< 1180px), automatically dock the Studio Agent
        // panel to the bottom so the 3D URDF Preview and Scene viewport never get crushed!
        let effective_dock_bottom = self.agent_dock_bottom || self.window_width < 1180.0;
        if self.applied_dock_bottom != effective_dock_bottom {
            self.applied_dock_bottom = effective_dock_bottom;
            let mut split = self.ui.widget(cx, ids!(shell_split));
            let mut slot = self.ui.widget(cx, ids!(agent_pane_slot));
            if effective_dock_bottom {
                let bottom_h = if self.window_width < 1180.0 { 184.0 } else { 224.0 };
                script_apply_eval!(cx, split, {flow: mod.turtle.Down});
                script_apply_eval!(cx, slot, {width: mod.turtle.Fill height: #(bottom_h)});
            } else {
                script_apply_eval!(cx, split, {flow: mod.turtle.Right});
                script_apply_eval!(cx, slot, {width: 400.0 height: mod.turtle.Fill});
            }
        }

        self.ui
            .widget(cx, ids!(agent_pane_slot))
            .set_visible(cx, open);
        if open {
            let page_id = self.pages.selected().unwrap_or("aisle_robot");
            let stage_name = i18n::text(self.language, agent_context::page_label(page_id));
            let robot_name = self.backend.aisle().map_or("Adora Nano", |w| match w.robot {
                Robot::Nano => "Adora Nano",
                Robot::G1 => "Unitree G1",
            });
            let profile_badge = if connected {
                format!(
                    "{} · {}",
                    self.agent_profile.runtime.display_name(),
                    self.agent_profile.model_or_profile
                )
            } else {
                i18n::text(self.language, "Offline · Setup")
            };
            // The same selection a message sent now would carry to the agent. It comes right after
            // the page: the side dock cuts this line off after some thirty characters.
            let subject = self.agent_focus(cx).subject.map(|s| format!(" · {s}")).unwrap_or_default();
            let context_text = format!(
                "{}: {}{} · {}",
                i18n::text(self.language, "Context"),
                stage_name,
                subject,
                robot_name
            );
            let policy_text = self.policy_label(self.agent_profile.policy);
            let (q1, q2) = match page_id {
                "aisle_robot" => (
                    i18n::text(self.language, "Inspect URDF joints"),
                    i18n::text(self.language, "Check robot setup"),
                ),
                "aisle_scene" => (
                    i18n::text(self.language, "Describe a workspace"),
                    i18n::text(self.language, "Validate layout"),
                ),
                "aisle_task" => (
                    i18n::text(self.language, "Define a task"),
                    i18n::text(self.language, "Prepare controller"),
                ),
                "aisle_run" => (
                    i18n::text(self.language, "Start simulation"),
                    i18n::text(self.language, "Check readiness"),
                ),
                _ => (
                    i18n::text(self.language, "Diagnose last trial"),
                    i18n::text(self.language, "Summarize results"),
                ),
            };
            self.ui.agent_pane(cx, ids!(agent_pane)).sync_state(
                cx,
                effective_dock_bottom,
                connected,
                &profile_badge,
                &context_text,
                &policy_text,
                [q1.as_str(), q2.as_str()],
                &self.agent_feed,
                !self.agent_turn_in_flight() && self.pending_approval.is_none() && self.pending_native_actions.is_empty(),
            );
        }

        let mut agent_status = if connected {
            format!(
                "·  ● {} {}",
                self.agent_profile.runtime.display_name(),
                i18n::text(self.language, "connected")
            )
        } else {
            format!("·  ○ {}", i18n::text(self.language, "Agent offline"))
        };
        if self.external_mcp_active {
            agent_status.push_str(&format!(
                "  ·  {}",
                i18n::text(self.language, "External MCP active")
            ));
        }
        if self.agent_profile.policy == AgentPolicy::FullAccess {
            // Always on screen while the agent may act without asking.
            agent_status.push_str(&format!(
                "  ·  ⚠ {}",
                i18n::text(self.language, "Agent has full access")
            ));
        }
        self.ui.label(cx, ids!(shell_agent_dot)).set_text(cx, &agent_status);

        self.ui
            .widget(cx, ids!(approval_modal_slot))
            .set_visible(cx, self.pending_approval.is_some());
        self.ui
            .approval_modal(cx, ids!(approval_modal))
            .sync_pending(cx, self.pending_approval.as_ref());
    }

    fn sync(&mut self, cx: &mut Cx) {
        // The task form queues its video-trace setting for the workbench. Hand it over on every
        // sync, so it cannot wait behind input that never reaches the Task page's own action
        // handler (Save, Delete, Use this task, Cmd+S, the Cmd+1…5 tab shortcuts) and then undo
        // a newer choice made on the Run inspector.
        if let Some((on, fps)) = self
            .ui
            .task_binding(cx, ids!(aisle_task.project_task))
            .take_video_sync()
        {
            self.backend.dispatch(Intent::Aisle(AisleAction::SetRecordVideo(on)));
            self.backend.dispatch(Intent::Aisle(AisleAction::SetRecordVideoFps(fps)));
        }
        self.ui
            .widget(cx, ids!(pages))
            .set_visible(cx, !self.replay && !self.onboarding_open);
        self.ui
            .widget(cx, ids!(page_play))
            .set_visible(cx, self.replay);
        self.ui.widget(cx, ids!(back)).set_visible(cx, self.replay);
        self.ui.widget(cx, ids!(aisle_task.skill_panel)).set_visible(cx, self.task_view == TaskView::Skills);
        self.pages.sync_navigation(cx, Screen::Library);
        if self.replay {
            self.ui
                .play_screen(cx, ids!(page_play))
                .sync(cx, self.backend.playback());
        } else if !self.onboarding_open {
            self.pages.sync(
                cx,
                &PanelContext {
                    backend: &self.backend,
                    rig_editing: false,
                    show_help: false,
                    show_details: false,
                    live_controls: true,
                },
            );
        }
        self.sync_shell_theme(cx);
        let composer = self.ui.widget(cx, ids!(aisle_scene.composer));
        let composer_chrome = !self.replay
            && !self.onboarding_open
            && self.pages.selected() == Some("aisle_scene")
            && composer.visible();
        let modeling = composer_chrome
            && self.ui.scene_editor_pane(cx, ids!(aisle_scene.composer)).expanded();
        self.ui
            .widget(cx, ids!(studio_status_bar))
            .set_visible(cx, !composer_chrome);
        if !composer_chrome {
            if let Some(w) = self.backend.aisle() {
                let raw_msg = if w.status.is_empty() { "Ready" } else { &w.status };
                let msg = localize_shell_status(self.language, raw_msg);
                self.ui.label(cx, ids!(shell_status)).set_text(cx, &msg);
                let scene_ctx = self
                    .bound_status
                    .as_ref()
                    .and_then(|(s, _)| s.split(" · ").next())
                    .map(str::to_owned)
                    .or_else(|| {
                        self.control_bus.as_ref().and_then(|b| {
                            let name = b.scene.lock().unwrap_or_else(|e| e.into_inner()).scene().name.clone();
                            (!name.trim().is_empty() && name != "Untitled room").then_some(name)
                        })
                    })
                    .unwrap_or_else(|| i18n::text(self.language, "Active workspace"));
                let ctrl_ctx = if w.prepared.is_some() {
                    i18n::text(self.language, "Controller ready")
                } else {
                    i18n::text(self.language, "Controller not ready")
                };
                let mode_label = i18n::text(self.language, if self.dark { "Dark" } else { "Light" });
                self.ui.label(cx, ids!(shell_context)).set_text(
                    cx,
                    &format!("·  {} · {} · {} · {}", w.robot.name(), scene_ctx, ctrl_ctx, mode_label),
                );
            }
        }
        self.sync_pipeline_readiness(cx);
        if self.composer_chrome != Some(composer_chrome) {
            self.composer_chrome = Some(composer_chrome);
            self.ui
                .widget(cx, ids!(aisle_scene.status))
                .set_visible(cx, false);
            self.ui.redraw(cx);
        }
        if self.modeling_layout != modeling {
            self.modeling_layout = modeling;
            if !modeling {
                self.agent_in_modeling = false;
            }
            // On macOS real traffic lights occupy the upper left of the client
            // surface when the modeling header is promoted to fullscreen.
            if matches!(cx.os_type(), OsType::Macos) && !cx.in_makepad_studio() {
                let mut rail = composer.widget(cx,ids!(modeling_header));
                let leading = if modeling { 71.0 } else { 7.0 };
                script_apply_eval!(cx,rail,{padding:mod.turtle.Inset{left:#(leading) right:14}});
                let region = modeling.then(|| {
                    let controls = [ids!(focus_editor), ids!(file_menu), ids!(doc_name), ids!(save),
                        ids!(mode_switch), ids!(mesh_apply), ids!(mesh_cancel), ids!(vertices), ids!(edges),
                        ids!(faces), ids!(view_menu), ids!(select_menu), ids!(add_menu), ids!(object_menu),
                        ids!(mesh_menu), ids!(component_menu), ids!(find_tool), ids!(ai_drawer_btn), ids!(local_view), ids!(grid_lock),
                        ids!(wire_overlay), ids!(solid_shading), ids!(flat_shading), ids!(undo), ids!(redo)]
                        .into_iter().map(|id| composer.widget(cx,id)).collect();
                    (composer.widget(cx,ids!(header_stack)), controls)
                });
                self.ui.window(cx,ids!(main_window)).set_drag_region(cx,region);
            }
            self.ui.widget(cx, ids!(main_window.caption_bar)).set_visible(cx, !modeling);
            self.ui.widget(cx, ids!(header)).set_visible(cx, !modeling);
            self.ui.redraw(cx);
        }
        if self.bound_robot != self.backend.aisle().map(|w| w.robot) {
            self.update_bound_status();
        }
        if self.pages.selected() == Some("aisle_task") {
            let has_prepared = self.backend.aisle().is_some_and(|w| w.prepared.is_some());
            let controller_matches = self.backend.aisle().is_some_and(|w| w.prepared.is_some()
                && w.plan["bound_task_sha256"].as_str() == self.bound_digest.as_deref());
            let controller = self.task_view == TaskView::Controller;
            let binding = self.task_view == TaskView::Scene;
            self.ui.widget(cx, ids!(aisle_task.next_run)).set_visible(cx, controller);
            frame::set_button_enabled(cx, &self.ui.widget(cx, ids!(aisle_task.next_run)), has_prepared && controller_matches);
            self.ui.widget(cx, ids!(aisle_task.binding_stale)).set_visible(cx, controller && has_prepared && !controller_matches);
            self.ui.widget(cx, ids!(aisle_task.project_task)).set_visible(cx, binding);
            self.ui.widget(cx, ids!(aisle_task.row)).set_visible(cx, controller);
            for (id, view) in [
                (ids!(aisle_task.task_controller) as &[LiveId], TaskView::Controller),
                (ids!(aisle_task.select_scene), TaskView::Scene),
                (ids!(aisle_task.skill_mode), TaskView::Skills),
            ] {
                frame::sync_nav_button(cx, &self.ui.widget(cx, id), self.task_view == view, frame::light_mode());
            }
            self.ui.label(cx, ids!(aisle_task.task_heading)).set_text(cx, match self.task_view {
                TaskView::Controller => "Robot task",
                TaskView::Scene => "Bind scene task",
                TaskView::Skills => "Task skills",
            });
            let active = self.bound_status.as_ref();
            self.ui
                .widget(cx, ids!(aisle_task.binding_banner))
                .set_visible(cx, controller);
            self.ui
                .button(cx, ids!(aisle_task.select_scene))
                .set_enabled(cx, self.backend.aisle().is_some());
            if let Some((label, _)) = active {
                self.ui.label(cx, ids!(aisle_task.binding_status)).set_text(
                    cx,
                    &format!("✓ {} · {label}", i18n::text(self.language, "Bound scene")),
                );
            } else {
                self.ui.label(cx, ids!(aisle_task.binding_status)).set_text(
                    cx,
                    &format!(
                        "○ {}",
                        i18n::text(self.language, "No scene task bound yet — select or create a task in Scene binding")
                    ),
                );
            }
            self.ui.button(cx, ids!(aisle_task.reference)).set_text(
                cx,
                &i18n::text(self.language, "Generate baseline"),
            );
            // Dynamically bind the Stage 3 primary synthesis CTA to the user's connected local
            // coding agent (Codex / Claude Code / Octos) with crisp non-clipping labels!
            let light = frame::light_mode();
            let codex_primary = self.agent_profile.connected;
            let primary_agent_lbl = if self.agent_profile.connected {
                match self.agent_profile.runtime {
                    RuntimeKind::Codex => i18n::text(self.language, "Ask Codex"),
                    RuntimeKind::ClaudeCode => i18n::text(self.language, "Ask Claude"),
                    RuntimeKind::Octos => i18n::text(self.language, "Ask Octos"),
                }
            } else {
                i18n::text(self.language, "Ask Codex")
            };
            self.ui.button(cx, ids!(aisle_task.codex)).set_text(cx, &primary_agent_lbl);
            let p_codex: f64 = if codex_primary { 1.0 } else { 0.0 };
            let p_ref: f64 = if codex_primary { 0.0 } else { 1.0 };
            let mut codex_btn = self.ui.widget(cx, ids!(aisle_task.codex));
            script_apply_eval!(cx, codex_btn, {
                draw_bg +: { light: #(light), promote: #(p_codex) }
                draw_text +: { light: #(light), promote: #(p_codex) }
            });
            let mut ref_btn = self.ui.widget(cx, ids!(aisle_task.reference));
            script_apply_eval!(cx, ref_btn, {
                draw_bg +: { light: #(light), promote: #(p_ref) }
                draw_text +: { light: #(light), promote: #(p_ref) }
            });
            let revise_lbl = if self.agent_profile.connected {
                match self.agent_profile.runtime {
                    RuntimeKind::Codex => i18n::text(self.language, "Revise · Codex"),
                    RuntimeKind::ClaudeCode => i18n::text(self.language, "Revise · Claude"),
                    RuntimeKind::Octos => i18n::text(self.language, "Revise · Octos"),
                }
            } else {
                i18n::text(self.language, "Revise · Codex")
            };
            self.ui
                .button(cx, ids!(aisle_task.revise_codex))
                .set_text(cx, &revise_lbl);
        }
        if self.pages.selected() == Some("aisle_run") {
            if let Some(w) = self.backend.aisle() {
                let robot_name = match w.robot {
                    Robot::Nano => "Adora Nano",
                    Robot::G1 => "Unitree G1",
                };
                let robot_line = format!(
                    "✓  {} · {}",
                    i18n::text(self.language, "Robot"),
                    robot_name
                );
                let scene_line = if let Some((summary, _)) = &self.bound_status {
                    let scene_name = summary.split(" · ").next().unwrap_or(summary);
                    format!("✓  {} · {}", i18n::text(self.language, "Scene"), scene_name)
                } else {
                    let fallback_scene = self
                        .control_bus
                        .as_ref()
                        .and_then(|b| {
                            let name = b.scene.lock().unwrap_or_else(|e| e.into_inner()).scene().name.clone();
                            (!name.trim().is_empty() && name != "Untitled room").then_some(name)
                        })
                        .unwrap_or_else(|| i18n::text(self.language, "Active workspace"));
                    format!(
                        "○  {} · {}",
                        i18n::text(self.language, "Scene"),
                        fallback_scene
                    )
                };
                let controller_matches = w.prepared.is_some()
                    && w.plan["bound_task_sha256"].as_str() == self.bound_digest.as_deref();
                let task_line = if controller_matches {
                    let joint = w.plan["joint"].as_str().unwrap_or("left_j2_pitch");
                    let delta = w.plan["delta_rad"].as_f64().unwrap_or(0.0);
                    format!(
                        "✓  {} · {} ({joint} {delta:+.3} rad)",
                        i18n::text(self.language, "Task"),
                        i18n::text(self.language, "Ready to run"),
                    )
                } else if w.prepared.is_some() {
                    format!(
                        "⚠  {} · {}",
                        i18n::text(self.language, "Task"),
                        i18n::text(
                            self.language,
                            "Scene binding changed — prepare a matching controller before opening Run."
                        ),
                    )
                } else {
                    format!(
                        "→  {} · {}",
                        i18n::text(self.language, "Task"),
                        i18n::text(
                            self.language,
                            "No controller prepared yet — open Task to define and prepare a controller."
                        )
                    )
                };
                self.ui.label(cx, ids!(aisle_run.ready_robot)).set_text(cx, &robot_line);
                self.ui.label(cx, ids!(aisle_run.ready_scene)).set_text(cx, &scene_line);
                self.ui.label(cx, ids!(aisle_run.ready_task)).set_text(cx, &task_line);
                if w.prepared.is_some() && !controller_matches {
                    frame::set_button_enabled(cx, &self.ui.widget(cx, ids!(aisle_run.start_run)), false);
                }
            }
        }
        self.sync_agent_and_overlays(cx);
        self.localize(cx);
        if std::env::var_os("DOROBOT_UX_REPORT").is_some() {
            if let Some(w) = self.backend.aisle() {
                let last_agent = self.agent_feed.iter().rev().find_map(|item| match item {
                    AgentFeedItem::Assistant { speaker, text } => {
                        Some(serde_json::json!({"speaker": speaker, "text": text}))
                    }
                    AgentFeedItem::Preview { summary, applied } => {
                        Some(serde_json::json!({"preview": summary, "applied": applied}))
                    }
                    _ => None,
                });
                dorobot_studio_core::ux_probe::write(
                    cx,
                    &self.ui,
                    serde_json::json!({"app":"AISLE Studio","page":self.pages.selected(),"replay":self.replay,
                        "dark":self.dark,"language":self.language.code(),
                        "untranslated":self.localizer.untranslated(),
                        "busy":w.busy(),"status":w.status,"controller":w.plan,"result":w.evidence,
                        "selected":w.selected,"progress":w.progress,
                        "agent_connected":self.agent_profile.connected,
                        "agent_runtime":self.agent_profile.runtime.display_name(),
                        "agent_model":self.agent_profile.model_or_profile,
                        "agent_feed_len":self.agent_feed.len(),
                        "agent_last":last_agent,
                        "aisle_loop_stage":self.aisle_loop_stage,
                        "nexus_env":self.build_nexus_env_json()}),
                    &[
                        "tabs.plugin_tab_aisle_robot",
                        "aisle_robot.next_scene",
                        "aisle_task.next_run",
                        "aisle_robot.run_preflight_trial",
                        "aisle_robot.robot_heading",
                        "aisle_robot.joint_mode",
                        "aisle_robot.joint_count",
                        "aisle_robot.calibration_detail",
                        "aisle_robot.calibration_path",
                        "aisle_robot.browse_calibration",
                        "aisle_robot.import_calibration",
                        "aisle_robot.clear_calibration",
                        "aisle_robot.cameras_mode",
                        "aisle_robot.hardware_mode",
                        "aisle_robot.device_title",
                        "aisle_robot.device_replay",
                        "aisle_robot.device_result",
                        "aisle_robot.device_listen",
                        "aisle_robot.device_endpoint",
                        "aisle_robot.inspector",
                        "aisle_scene.conditions_mode",
                        "aisle_scene.next_task",
                        "aisle_run.check_robot",
                        "aisle_run.check_scene",
                        "tabs.plugin_tab_aisle_task",
                        "tabs.plugin_tab_aisle_scene",
                        "tabs.plugin_tab_aisle_run",
                        "tabs.plugin_tab_aisle_evidence",
                        "tabs.plugin_tab_aisle_octos",
                        "aisle_scene.create_bound_task",
                        "aisle_task.binding_status",
                        "aisle_task.binding_stale",
                        "aisle_task.author_hint",
                        "aisle_task.task_controller",
                        "aisle_task.skill_panel",
                        "aisle_task.row",
                        "aisle_task.project_task",
                        "aisle_task.select_scene",
                        "aisle_task.skill_mode",
                        "aisle_task.skill_sources",
                        "aisle_task.skill_clear",
                        "aisle_task.skill_use",
                        "aisle_task.skill_refresh",
                        "aisle_task.skill_contract",
                        "aisle_task.skill_status",
                        "aisle_task.skill_applied",
                        "aisle_task.project_task.task_library",
                        "aisle_task.project_task.new_task",
                        "aisle_task.project_task.save_task",
                        "aisle_task.project_task.save_task_as",
                        "aisle_task.project_task.delete_task",
                        "aisle_task.project_task.library",
                        "aisle_task.project_task.reload_library",
                        "aisle_task.project_task.earlier_scene",
                        "aisle_task.project_task.later_scene",
                        "aisle_task.project_task.scene_label",
                        "aisle_task.project_task.task_name",
                        "aisle_task.project_task.bound_instruction",
                        "aisle_task.project_task.drop_offset",
                        "aisle_task.project_task.point_info",
                        "aisle_task.project_task.bound_criteria",
                        "aisle_task.project_task.binding_inspector",
                        "aisle_task.project_task.pickup",
                        "aisle_task.project_task.placement",
                        "aisle_task.project_task.selection",
                        "aisle_task.project_task.viewport",
                        "aisle_task.project_task.result",
                        "aisle_task.project_task.open_scene_btn",
                        "aisle_task.project_task.activate",
                        "aisle_task.project_task.continue_controller",
                        "aisle_task.instruction",
                        "aisle_task.onboard",
                        "aisle_task.codex",
                        "aisle_task.reference",
                        "aisle_task.revise_codex",
                        "aisle_task.detail",
                        "aisle_run.start_run",
                        "aisle_run.dora_mode",
                        "aisle_run.run_status",
                        "aisle_run.dora_factory_pane.df_status",
                        "aisle_run.dora_factory_pane.df_summary",
                        "aisle_run.dora_factory_pane.df_arena_status",
                        "aisle_run.dora_factory_pane.df_start_arena",
                        "aisle_run.dora_factory_pane.df_replay_btn",
                        "aisle_run.stop_run",
                        "aisle_run.open_evidence",
                        "aisle_run.experiment_mode",
                        "aisle_run.experiment_pane.exp_show_task",
                        "aisle_run.experiment_pane.exp_task_detail",
                        "aisle_run.experiment_pane.exp_advanced",
                        "aisle_run.experiment_pane.exp_variation_title",
                        "aisle_run.experiment_pane.exp_vary_position",
                        "aisle_run.experiment_pane.exp_vary_yaw",
                        "aisle_run.experiment_pane.exp_more",
                        "aisle_run.experiment_pane.exp_less",
                        "aisle_run.experiment_pane.exp_limit_label",
                        "aisle_run.experiment_pane.exp_configs",
                        "aisle_run.experiment_pane.exp_load",
                        "aisle_run.experiment_pane.exp_save",
                        "aisle_run.experiment_pane.exp_start",
                        "aisle_run.experiment_pane.exp_preview",
                        "aisle_run.experiment_pane.exp_preview_status",
                        "aisle_run.experiment_pane.exp_preview_values",
                        "aisle_run.experiment_pane.exp_preview_image",
                        "aisle_run.experiment_pane.exp_preview_prev",
                        "aisle_run.experiment_pane.exp_preview_next",
                        "aisle_run.experiment_pane.exp_batches",
                        "aisle_run.experiment_pane.exp_refresh",
                        "aisle_run.experiment_pane.exp_summary",
                        "aisle_run.experiment_pane.exp_rows",
                        "aisle_run.experiment_pane.exp_prev",
                        "aisle_run.experiment_pane.exp_next",
                        "aisle_run.experiment_pane.exp_cancel",
                        "aisle_run.experiment_pane.exp_retry",
                        "aisle_run.experiment_pane.exp_detail",
                        "aisle_run.experiment_pane.exp_form",
                        "aisle_run.experiment_pane.exp_name",
                        "aisle_run.experiment_pane.exp_worker",
                        "aisle_run.experiment_pane.exp_check_worker",
                        "aisle_run.experiment_pane.exp_worker_info",
                        "aisle_run.experiment_pane.exp_count",
                        "aisle_run.experiment_pane.exp_seed_mode",
                        "aisle_run.experiment_pane.exp_seed",
                        "aisle_run.experiment_pane.exp_scope",
                        "aisle_run.experiment_pane.exp_trace",
                        "aisle_run.experiment_pane.exp_history",
                        "aisle_run.experiment_pane.exp_cameras",
                        "aisle_run.experiment_pane.exp_video_limit",
                        "aisle_run.experiment_pane.exp_video_hint",
                        "aisle_run.experiment_pane.exp_inherit",
                        "aisle_run.experiment_pane.exp_features",
                        "aisle_run.experiment_pane.exp_feature",
                        "aisle_run.experiment_pane.exp_type",
                        "aisle_run.experiment_pane.exp_units",
                        "aisle_run.experiment_pane.exp_binding",
                        "aisle_run.experiment_pane.exp_a",
                        "aisle_run.experiment_pane.exp_b",
                        "aisle_run.experiment_pane.exp_axis",
                        "aisle_run.experiment_pane.exp_default",
                        "aisle_run.experiment_pane.exp_low",
                        "aisle_run.experiment_pane.exp_high",
                        "aisle_run.experiment_pane.exp_choices",
                        "aisle_run.experiment_pane.exp_feature_save",
                        "aisle_run.experiment_pane.exp_feature_delete",
                        "aisle_run.experiment_pane.exp_feedback",
                        "aisle_run.experiment_pane.exp_context",
                        "aisle_run.experiment_pane.exp_area",
                        "aisle_run.experiment_pane.exp_area_toggle",
                        "aisle_run.experiment_pane.exp_rule",
                        "aisle_run.experiment_pane.exp_rule_info",
                        "aisle_run.experiment_pane.exp_rule_toggle",
                        "aisle_robot.inspect",
                        "aisle_scene.asset_mode",
                        "aisle_scene.composer_mode",
                        "aisle_scene.composer.library",
                        "aisle_scene.composer.open_scene",
                        "aisle_scene.composer.new_scene",
                        "aisle_scene.composer.scene_name",
                        "aisle_scene.composer.save",
                        "aisle_scene.composer.save_scene_btn",
                        "aisle_scene.composer.save_as",
                        "aisle_scene.composer.header",
                        "aisle_scene.composer.doc_name",
                        "aisle_scene.composer.focus_editor",
                        "aisle_scene.composer.top_view",
                        "aisle_scene.composer.undo",
                        "aisle_scene.composer.redo",
                        "aisle_scene.composer.viewpoint",
                        "aisle_scene.composer.room_photo_panel",
                        "aisle_scene.composer.photo_source.video_area.frame_image",
                        "aisle_scene.composer.photo_back",
                        "aisle_scene.composer.photo_width",
                        "aisle_scene.composer.photo_depth",
                        "aisle_scene.composer.photo_height",
                        "aisle_scene.composer.photo_instruction",
                        "aisle_scene.composer.photo_filename",
                        "aisle_scene.composer.photo_error",
                        "aisle_scene.composer.photo_place",
                        "aisle_scene.composer.photo_cancel",
                        "aisle_scene.composer.photo_rectified",
                        "aisle_scene.composer.mesh_panel",
                        "aisle_scene.composer.place_parts",
                        "aisle_scene.composer.mesh_create",
                        "aisle_scene.composer.mesh_import",
                        "aisle_scene.composer.primitive",
                        "aisle_scene.composer.mesh_name",
                        "aisle_scene.composer.mesh_parts",
                        "aisle_scene.composer.vertices",
                        "aisle_scene.composer.edges",
                        "aisle_scene.composer.faces",
                        "aisle_scene.composer.mesh_selection",
                        "aisle_scene.composer.mesh_stats",
                        "aisle_scene.composer.measure_title",
                        "aisle_scene.composer.measure_value",
                        "aisle_scene.composer.mesh_target",
                        "aisle_scene.composer.mesh_extent",
                        "aisle_scene.composer.mesh_identity_name",
                        "aisle_scene.composer.properties_title",
                        "aisle_scene.composer.center_fold",
                        "aisle_scene.composer.center_fields",
                        "aisle_scene.composer.center_x",
                        "aisle_scene.composer.world_x",
                        "aisle_scene.composer.world_y",
                        "aisle_scene.composer.world_z",
                        "aisle_scene.composer.world_row",
                        "aisle_scene.composer.center_y",
                        "aisle_scene.composer.center_z",
                        "aisle_scene.composer.mesh_tools",
                        "aisle_scene.composer.mesh_axis",
                        "aisle_scene.composer.mesh_value",
                        "aisle_scene.composer.mesh_grip",
                        "aisle_scene.composer.shortcuts",
                        "aisle_scene.composer.mode_hint",
                        "aisle_scene.composer.mesh_unit",
                        "aisle_scene.composer.mesh_color",
                        "aisle_scene.composer.finish_title",
                        "aisle_scene.composer.finish_roughness",
                        "aisle_scene.composer.finish_metallic",
                        "aisle_scene.composer.apply_finish",
                        "aisle_scene.composer.mesh_run",
                        "aisle_scene.composer.mesh_help",
                        "aisle_scene.composer.mesh_apply",
                        "aisle_scene.composer.mesh_cancel",
                        "aisle_scene.composer.local_fold",
                        "aisle_scene.composer.pose_fold",
                        "aisle_scene.composer.size_fold",
                        "aisle_scene.composer.size_x",
                        "aisle_scene.composer.size_y",
                        "aisle_scene.composer.size_z",
                        "aisle_scene.composer.apply_size",
                        "aisle_scene.composer.placement_fold",
                        "aisle_scene.composer.object_transform",
                        "aisle_scene.composer.object_axis",
                        "aisle_scene.composer.object_amount",
                        "aisle_scene.composer.apply_object",
                        "aisle_scene.composer.section_height",
                        "aisle_scene.composer.section_view",
                        "aisle_scene.composer.sketch",
                        "aisle_scene.composer.sketch_z",
                        "aisle_scene.composer.sketch_end",
                        "aisle_scene.composer.focus_object",
                        "aisle_scene.composer.hide_object",
                        "aisle_scene.composer.reveal_objects",
                        "aisle_scene.composer.outliner_options",
                        "aisle_scene.composer.tree_options_panel",
                        "aisle_scene.composer.tree_visibility",
                        "aisle_scene.composer.pick_column",
                        "aisle_scene.composer.grid_lock",
                        "aisle_scene.composer.fit_view",
                        "aisle_scene.composer.tool_shelf",
                        "aisle_scene.composer.shelf_labels",
                        "aisle_scene.composer.local_view",
                        "aisle_scene.composer.mesh_preview",
                        "aisle_scene.composer.nav_zoom",
                        "aisle_scene.composer.solid_shading",
                        "aisle_scene.composer.flat_shading",
                        "aisle_scene.composer.file_menu",
                        "aisle_scene.composer.tool_orbit",
                        "aisle_scene.composer.tool_pan",
                        "aisle_scene.composer.side",
                        "aisle_scene.composer.view_menu",
                        "aisle_scene.composer.wire_overlay",
                        "aisle_scene.composer.select_menu",
                        "aisle_scene.composer.add_menu",
                        "aisle_scene.composer.object_menu",
                        "aisle_scene.composer.mesh_menu",
                        "aisle_scene.composer.component_menu",
                        "aisle_scene.composer.side_grip",
                        "aisle_scene.composer.tree_grip",
                        "aisle_scene.composer.outliner",
                        "aisle_scene.composer.tree_filter",
                        "aisle_scene.composer.move_collection",
                        "aisle_scene.composer.collection_bar",
                        "aisle_scene.composer.collection_target",
                        "aisle_scene.composer.collection_choices",
                        "aisle_scene.composer.collection_name",
                        "aisle_scene.composer.collection_cancel",
                        "aisle_scene.composer.collection_apply",
                        "aisle_scene.composer.tree_fold",
                        "aisle_scene.composer.tree_count",
                        "aisle_scene.composer.selection_fold",
                        "aisle_scene.composer.selection_details",
                        "aisle_scene.composer.props_object",
                        "aisle_scene.composer.mesh_tool_tab",
                        "aisle_scene.composer.mesh_model_tab",
                        "aisle_scene.composer.mesh_color_tab",
                        "aisle_scene.composer.material_gold",
                        "aisle_scene.composer.props_asset",
                        "aisle_scene.composer.template_kind",
                        "aisle_scene.composer.template_x",
                        "aisle_scene.composer.template_y",
                        "aisle_scene.composer.template_z",
                        "aisle_scene.composer.template_mass",
                        "aisle_scene.composer.template_slab",
                        "aisle_scene.composer.template_leg",
                        "aisle_scene.composer.template_reset",
                        "aisle_scene.composer.template_preview",
                        "aisle_scene.composer.template_place",
                        "aisle_scene.composer.template_tile",
                        "aisle_scene.composer.template_status",
                        "aisle_scene.composer.asset_drawer",
                        "aisle_scene.composer.asset_grid",
                        "aisle_scene.composer.asset_filter",
                        "aisle_scene.composer.asset_count",
                        "aisle_scene.composer.asset_empty",
                        "aisle_scene.composer.selected_asset_info",
                        "aisle_scene.composer.place_cursor",
                        "aisle_scene.composer.asset_detail_preview",
                        "aisle_scene.composer.close_browser",
                        "aisle_scene.composer.edit_library_asset",
                        "aisle_scene.composer.props_room",
                        "aisle_scene.composer.mode_switch",
                        "aisle_scene.composer.tool_select",
                        "aisle_scene.composer.box_select",
                        "aisle_scene.composer.find_tool",
                        "aisle_scene.composer.ai_drawer_btn",
                        "aisle_scene.composer.tool_search",
                        "aisle_scene.composer.tool_move",
                        "aisle_scene.composer.tool_rotate",
                        "aisle_scene.composer.tool_scale",
                        "aisle_scene.composer.tool_extrude",
                        "aisle_scene.composer.tool_inset",
                        "aisle_scene.composer.tool_bevel",
                        "aisle_scene.composer.tool_loop",
                        "aisle_scene.composer.tool_pan",
                        "aisle_scene.composer.tool_orbit",
                        "aisle_scene.composer.tool_frame",
                        "aisle_scene.composer.context_popup",
                        "aisle_scene.composer.context_title",
                        "aisle_scene.composer.context_a",
                        "aisle_scene.composer.context_b",
                        "aisle_scene.composer.context_c",
                        "aisle_scene.composer.context_d",
                        "aisle_scene.composer.context_e",
                        "aisle_scene.composer.context_f",
                        "aisle_scene.composer.viewport_context",
                        "aisle_scene.composer.tool_hint",
                        "aisle_scene.composer.mesh_edit",
                        "aisle_scene.composer.component_bar",
                        "aisle_scene.composer.transform_panel",
                        "aisle_scene.composer.transform_readout",
                        "aisle_scene.composer.transform_value",
                        "aisle_scene.composer.room_panel",
                        "aisle_scene.composer.assets_panel",
                        "aisle_scene.composer.canvas",
                        "aisle_scene.composer.instruction",
                        "aisle_scene.composer.propose",
                        "aisle_scene.composer.proposal_provider",
                        "aisle_scene.composer.reference_prompt",
                        "aisle_scene.composer.reference_choices",
                        "aisle_scene.composer.confirm_reference",
                        "aisle_scene.composer.source_label",
                        "aisle_scene.composer.summary",
                        "aisle_scene.composer.apply",
                        "aisle_scene.composer.cancel",
                        "aisle_scene.composer.room_w",
                        "aisle_scene.composer.room_d",
                        "aisle_scene.composer.apply_room",
                        "aisle_scene.composer.registration_mode",
                        "aisle_scene.composer.robot_start",
                        "aisle_scene.composer.camera_poses",
                        "aisle_scene.composer.apply_registration",
                        "aisle_scene.composer.palette",
                        "aisle_scene.composer.reload",
                        "aisle_scene.composer.palette_tile",
                        "aisle_scene.composer.add",
                        "aisle_scene.composer.inspector",
                        "aisle_scene.composer.selected_name",
                        "aisle_scene.composer.x",
                        "aisle_scene.composer.y",
                        "aisle_scene.composer.z",
                        "aisle_scene.composer.yaw",
                        "aisle_scene.composer.tilt_x",
                        "aisle_scene.composer.tilt_y",
                        "aisle_scene.composer.scale_x",
                        "aisle_scene.composer.scale_y",
                        "aisle_scene.composer.scale_z",
                        "aisle_scene.composer.object_actions",
                        "aisle_scene.composer.update",
                        "aisle_scene.composer.duplicate",
                        "aisle_scene.composer.remove",
                        "aisle_scene.composer.pin",
                        "aisle_scene.composer.support",
                        "aisle_scene.composer.area_support",
                        "aisle_scene.composer.area_x_min",
                        "aisle_scene.composer.area_x_max",
                        "aisle_scene.composer.area_y_min",
                        "aisle_scene.composer.area_y_max",
                        "aisle_scene.composer.area_save",
                        "aisle_scene.composer.area_clear",
                        "aisle_scene.composer.area_status",
                        "aisle_scene.composer.rule_list",
                        "aisle_scene.composer.rule_name",
                        "aisle_scene.composer.rule_property",
                        "aisle_scene.composer.rule_target",
                        "aisle_scene.composer.rule_min",
                        "aisle_scene.composer.rule_max",
                        "aisle_scene.composer.rule_apply",
                        "aisle_scene.composer.rule_delete",
                        "aisle_scene.composer.snap",
                        "aisle_scene.composer.next_issue",
                        "aisle_scene.composer.validation",
                        "aisle_scene.composer.discard",
                        "aisle_scene.composer.feedback",
                        "aisle_scene.composer.photo_map_message",
                        "aisle_scene.composer.photo_map_dismiss",
                        "aisle_scene.project_survey.pick",
                        "aisle_scene.project_survey.build_photo_scene",
                        "aisle_scene.project_survey.ai_photo_scene",
                        "aisle_scene.project_survey.photo_map_notes",
                        "aisle_scene.project_survey.photo_map_status",
                        "aisle_scene.project_survey.photo_map_stage",
                        "aisle_scene.project_survey.photo_map_meter",
                        "aisle_scene.project_survey.photo_map_elapsed",
                        "aisle_scene.project_survey.edit_assets",
                        "aisle_scene.project_survey.room_name",
                        "aisle_scene.project_survey.assign_room",
                        "aisle_scene.project_survey.asset_name",
                        "aisle_scene.project_survey.category",
                        "aisle_scene.project_survey.outline",
                        "aisle_scene.project_survey.floor_ref",
                        "aisle_scene.project_survey.dimension",
                        "aisle_scene.project_survey.axis_label",
                        "aisle_scene.project_survey.next_axis",
                        "aisle_scene.project_survey.previous_axis",
                        "aisle_scene.project_survey.length_value",
                        "aisle_scene.project_survey.length_unit",
                        "aisle_scene.project_survey.apply_length",
                        "aisle_scene.project_survey.clear_marks",
                        "aisle_scene.project_survey.save_asset",
                        "aisle_scene.project_survey.save_asset_as",
                        "aisle_scene.project_survey.asset_version",
                        "aisle_scene.project_survey.mark_hint",
                        "aisle_scene.project_survey.measured_values",
                        "aisle_scene.project_survey.asset_feedback",
                        "aisle_scene.project_survey.edit_suggestions",
                        "aisle_scene.project_survey.suggest_instruction",
                        "aisle_scene.project_survey.suggest_scale",
                        "aisle_scene.project_survey.suggest_axis",
                        "aisle_scene.project_survey.suggest_codex",
                        "aisle_scene.project_survey.suggest_groups",
                        "aisle_scene.project_survey.suggest_source",
                        "aisle_scene.project_survey.suggest_photo",
                        "aisle_scene.project_survey.suggest_outline",
                        "aisle_scene.project_survey.suggest_fields",
                        "aisle_scene.project_survey.suggest_value",
                        "aisle_scene.project_survey.suggest_apply",
                        "aisle_scene.project_survey.suggest_reject",
                        "aisle_scene.project_survey.suggest_status",
                        "aisle_scene.project_survey.edit_marks",
                        "aisle_scene.project_survey.edit_physics",
                        "aisle_scene.project_survey.asset_shape",
                        "aisle_scene.project_survey.movable",
                        "aisle_scene.project_survey.material",
                        "aisle_scene.project_survey.friction",
                        "aisle_scene.project_survey.restitution",
                        "aisle_scene.project_survey.mass",
                        "aisle_scene.project_survey.appearance",
                        "aisle_scene.project_survey.graspable",
                        "aisle_scene.project_survey.surface_name",
                        "aisle_scene.project_survey.top_thickness",
                        "aisle_scene.project_survey.leg_width",
                        "aisle_scene.project_survey.geometry_view",
                        "aisle_scene.project_survey.geometry_info",
                        "aisle_scene.project_survey.rotate_geometry",
                        "aisle_scene.project_survey.form_scroll",
                        "aisle_scene.project_survey.preview_physics",
                        "aisle_scene.project_survey.new_asset",
                        "aisle_scene.project_survey.older_asset",
                        "aisle_scene.project_survey.next_asset",
                        "aisle_scene.project_survey.photo_canvas.video_area.frame_image",
                        "aisle_scene.project_survey.thumb0.select",
                        "aisle_scene.project_survey.thumb1.select",
                        "aisle_scene.project_survey.thumb2.select",
                        "aisle_scene.project_survey.photo_canvas",
                        "aisle_scene.project_survey.file_label",
                        "aisle_scene.project_survey.import_result",
                        "aisle_scene.project_survey.previous_photo",
                        "aisle_scene.project_survey.next_photo",
                        "aisle_scene.project_survey.delete_photo",
                        "aisle_scene.project_survey.delete_prompt",
                        "aisle_scene.project_survey.delete_message",
                        "aisle_scene.project_survey.cancel_delete",
                        "aisle_scene.project_survey.confirm_delete",
                        "aisle_scene.project_survey.empty_photos",
                        "aisle_robot.compact_visuals",
                        "aisle_evidence.ev_mode",
                        "aisle_evidence.qa_mode",
                        "aisle_evidence.qa_panel",
                        "aisle_evidence.qa_selector",
                        "aisle_evidence.qa_refresh",
                        "aisle_evidence.qa_scope",
                        "aisle_evidence.qa_identity",
                        "aisle_evidence.qa_register",
                        "aisle_evidence.qa_run",
                        "aisle_evidence.qa_verify",
                        "aisle_evidence.qa_result",
                        "aisle_evidence.qa_inspect",
                        "aisle_evidence.qa_inspector",
                        "aisle_evidence.qa_case_selector",
                        "aisle_evidence.qa_case_summary",
                        "aisle_evidence.qa_case_coverage",
                        "aisle_evidence.qa_exposure_count",
                        "aisle_evidence.qa_exposure_caption",
                        "aisle_evidence.qa_exposure_rgb",
                        "aisle_evidence.qa_previous_exposure",
                        "aisle_evidence.qa_next_exposure",
                        "aisle_evidence.qa_failures",
                        "aisle_evidence.qa_cases",
                        "aisle_evidence.qa_replay_case",
                        "aisle_evidence.qa_comparison",
                        "aisle_evidence.qa_inspect_retry",
                        "aisle_evidence.qa_export",
                        "aisle_evidence.qa_reviewer",
                        "aisle_evidence.qa_reason",
                        "aisle_evidence.qa_approve",
                        "aisle_evidence.qa_reject",
                        "aisle_evidence.qa_decision",
                        "aisle_evidence.qa_status",
                        "aisle_evidence.device_mode",
                        "aisle_evidence.device_replay",
                        "aisle_evidence.device_result",
                        "aisle_evidence.ev_catalog.ev_search",
                        "aisle_evidence.ev_catalog.ev_filter",
                        "aisle_evidence.ev_catalog.ev_refresh",
                        "aisle_evidence.ev_catalog.ev_entries",
                        "aisle_evidence.ev_catalog.ev_identity",
                        "aisle_evidence.ev_catalog.ev_camera",
                        "aisle_evidence.ev_catalog.ev_clock",
                        "aisle_evidence.ev_catalog.ev_image",
                        "aisle_evidence.ev_catalog.ev_scrub",
                        "aisle_evidence.ev_catalog.ev_play",
                        "aisle_evidence.ev_catalog.ev_back",
                        "aisle_evidence.ev_catalog.ev_forward",
                        "aisle_evidence.ev_catalog.ev_phase",
                        "aisle_evidence.ev_catalog.ev_trace",
                        "aisle_evidence.ev_catalog.ev_channels",
                        "aisle_evidence.ev_catalog.ev_inspector",
                        "aisle_evidence.ev_catalog.ev_verdict",
                        "aisle_evidence.ev_catalog.ev_lineage",
                        "aisle_evidence.ev_catalog.ev_parent",
                        "aisle_evidence.ev_catalog.ev_original",
                        "aisle_evidence.ev_catalog.ev_name",
                        "aisle_evidence.ev_catalog.ev_notes",
                        "aisle_evidence.ev_catalog.ev_tags",
                        "aisle_evidence.browse_archive",
                        "aisle_evidence.browse_baseline",
                        "aisle_scene.browse_survey",
                        "aisle_evidence.ev_catalog.ev_meta_summary",
                        "aisle_evidence.ev_catalog.ev_meta_key",
                        "aisle_evidence.ev_catalog.ev_meta_val",
                        "aisle_evidence.ev_catalog.ev_meta_set",
                        "aisle_evidence.ev_catalog.ev_meta_del",
                        "aisle_evidence.ev_catalog.ev_json_toggle",
                        "aisle_evidence.ev_catalog.ev_fields",
                        "aisle_evidence.ev_catalog.ev_param_summary",
                        "aisle_evidence.ev_catalog.ev_param_key",
                        "aisle_evidence.ev_catalog.ev_param_val",
                        "aisle_evidence.ev_catalog.ev_param_set",
                        "aisle_evidence.ev_catalog.ev_param_del",
                        "aisle_evidence.ev_catalog.ev_params_json_toggle",
                        "aisle_evidence.ev_catalog.ev_edit_scene",
                        "aisle_evidence.task_filter",
                        "aisle_evidence.range_filter",
                        "aisle_evidence.previous",
                        "aisle_evidence.next",
                        "aisle_evidence.trial_selector",
                        "aisle_evidence.run_scrubber.scrub",
                        "aisle_evidence.run_scrubber.play",
                        "aisle_evidence.run_scrubber.back",
                        "aisle_evidence.run_scrubber.forward",
                        "aisle_evidence.run_scrubber.clock",
                        "aisle_run.worker_choice",
                        "aisle_evidence.ev_catalog.ev_save_notes",
                        "aisle_evidence.ev_catalog.ev_revisions",
                        "aisle_evidence.ev_catalog.ev_revision_detail",
                        "aisle_evidence.ev_catalog.ev_variant_name",
                        "aisle_evidence.ev_catalog.ev_object",
                        "aisle_evidence.ev_catalog.ev_axis",
                        "aisle_evidence.ev_catalog.ev_position",
                        "aisle_evidence.ev_catalog.ev_seed",
                        "aisle_evidence.ev_catalog.ev_options",
                        "aisle_evidence.ev_catalog.ev_task_source",
                        "aisle_evidence.ev_catalog.ev_logs",
                        "aisle_evidence.ev_catalog.ev_capture",
                        "aisle_evidence.ev_catalog.ev_params",
                        "aisle_evidence.ev_catalog.ev_save_variant",
                        "aisle_evidence.ev_catalog.ev_variants",
                        "aisle_evidence.ev_catalog.ev_diff",
                        "aisle_evidence.ev_catalog.ev_edited",
                        "aisle_evidence.ev_catalog.ev_events",
                        "aisle_evidence.ev_catalog.ev_event_detail",
                        "aisle_evidence.ev_catalog.ev_feedback",
                        "aisle_evidence.verdict",
                        "aisle_evidence.export",
                        "aisle_evidence.generate_skill",
                        "aisle_evidence.choose_skill_data",
                        "aisle_evidence.open_skill",
                        "aisle_evidence.skill_note",
                        "aisle_octos.conn_badge",
                        "aisle_octos.btn_provider",
                        "aisle_octos.q_demo",
                        "aisle_octos.q_dual",
                        "aisle_octos.q_bin",
                        "aisle_octos.btn_mode",
                        "aisle_octos.btn_chat_mode",
                        "aisle_octos.btn_live_mode",
                        "aisle_octos.q_live_bin",
                        "aisle_octos.hardware_row",
                        "aisle_octos.btn_hardware",
                        "aisle_octos.chat_input",
                        "aisle_octos.btn_send",
                        "aisle_octos.turn_status",
                        "aisle_octos.btn_new_session",
                        "aisle_octos.session_label",
                        "aisle_evidence.replay",
                        "aisle_evidence.trial_mode",
                        "aisle_evidence.evaluation_mode",
                        "aisle_evidence.prepare_evidence",
                        "aisle_run.prepare_run",
                        "aisle_run.empty_run",
                        "aisle_run.ready_robot",
                        "aisle_run.ready_scene",
                        "aisle_run.ready_task",
                        "aisle_run.review_robot_empty",
                        "aisle_run.review_scene_empty",
                        "aisle_robot.robot_choice",
                        "aisle_robot.joint_slider",
                        "aisle_robot.joint_pose_val",
                        "aisle_robot.joint_reset",
                        "aisle_scene.composer.delete_scene",
                        "aisle_scene.composer.empty_starter",
                        "aisle_scene.composer.starter_agent",
                        "aisle_scene.composer.starter_cube",
                        "aisle_scene.composer.starter_photo",
                        "aisle_scene.composer.starter_skip",
                        "aisle_scene.composer.starter_dismiss",
                        "aisle_evidence.diagnose_ev",
                        "aisle_evidence.archive_path",
                        "aisle_evidence.baseline_path",
                        "aisle_evidence.verify_archive",
                        "aisle_evidence.compare_archives",
                        "aisle_evidence.cohort_verdict",
                        "aisle_evidence.cohort_detail",
                        "aisle_evidence.failure_detail",
                        "agent_setup_btn",
                        "agent_toggle_btn",
                        "agent_pane_slot",
                        "agent_pane",
                        "agent_pane.btn_dock",
                        "agent_pane.btn_setup",
                        "agent_pane.btn_close",
                        "agent_pane.qchip_1",
                        "agent_pane.qchip_2",
                        "agent_pane.chat_input",
                        "agent_pane.btn_send",
                        "agent_pane.btn_new_session",
                        "agent_onboarding_slot",
                        "agent_onboarding",
                        "agent_onboarding.ob_status_pill.chip_text",
                        "agent_onboarding.btn_back_ws",
                        "agent_onboarding.account_status",
                        "agent_onboarding.account_sub",
                        "agent_onboarding.btn_connect",
                        "agent_onboarding.btn_check",
                        "agent_onboarding.btn_adv_toggle",
                        "agent_onboarding.btn_save",
                        "approval_modal_slot",
                        "approval_modal",
                        "approval_modal.btn_deny",
                        "approval_modal.btn_approve",
                        "shell_stop_all",
                        "shell_agent_dot",
                        "shell_status",
                        "shell_context",
                        "aisle_scene.row.inspector",
                        "aisle_task.row.model_card.robot",
                        "aisle_robot.row.model_card.robot",
                        "aisle_task.form_scroll",
                        "aisle_task.controller_section",
                        "aisle_task.revision_history",
                        "aisle_task.task_heading",
                        "aisle_task.preview_title",
                        "aisle_run.local_run",
                        "aisle_robot.robot_mode",
                        "aisle_run.workers",
                        "aisle_evidence.ev_heading",
                        "aisle_scene.scene_heading",
                        "aisle_run.run_heading",
                        "back",
                        "lang_toggle",
                        "theme_toggle",
                    ],
                );
            }
        }
    }
}

impl MatchEvent for App {
    fn handle_startup(&mut self, cx: &mut Cx) {
        let prefs = load_preferences();
        self.dark = prefs.dark;
        self.language = prefs.language;
        i18n::set_language(self.language);
        frame::set_light_mode(if self.dark { 0.0 } else { 1.0 });
        dorobot_studio_core::sync_appearance(cx, !self.dark);
        let startup_survey = dorobot_studio_core::survey::Survey::new(
            dorobot_studio_core::runtime::user_data().join("aisle/survey"),
        );
        let _ = startup_survey.ensure_default_scenes();
        let _ = startup_survey.ensure_default_tasks();
        if let Some(page) = self.backend.aisle().and_then(|w| w.last_page()) {
            let _ = self.pages.select(&page);
        }
        self.update_bound_status();
        self.pages
            .mount(cx, &self.ui.widget(cx, ids!(pages)))
            .expect("Mount pages");
        self.pages
            .mount_tabs(cx, &self.ui.widget(cx, ids!(tabs)))
            .expect("Mount navigation");
        self.apply_tab_symbols(cx);
        self.provider_probes = probe_all_runtimes();
        (self.agent_profile, self.account_preference) = load_agent_profile(&self.provider_probes);
        // Hagency-style first-run onboarding on interactive desktop launches when no saved profile exists.
        if self.account_preference == AccountPreference::FirstVerified
            && std::env::var_os("DOROBOT_UX_REPORT").is_none()
        {
            self.agent_profile.connected = false;
            self.set_onboarding_open(true);
        }
        self.spawn_native_qualification(RuntimeKind::ALL.to_vec());
        self.init_control_bus();
        self.seed_initial_agent_feed();
        self.started = true;
        self.timer = cx.start_interval(1.0 / 30.0);
        self.sync(cx);
    }

    fn handle_timer(&mut self, cx: &mut Cx, event: &TimerEvent) {
        if self.timer.is_timer(event).is_none() {
            return;
        }
        let was_running = self.pages.selected() == Some("aisle_run")
            && self.backend.aisle().is_some_and(|w| w.running_local_trial());
        self.backend.poll();
        if was_running && self.backend.aisle().is_some_and(|w| {
            !w.busy() && w.evidence["kind"] == "nano-room-mobile-pick"
                && (w.evidence["video_frames"].as_u64().unwrap_or(0) > 0 || !w.trace.is_empty())
        }) {
            self.navigate("aisle_evidence");
        }
        self.apply_agent_focus(cx);
        let agent_changed = self.poll_agent_bridge();
        self.execute_native_agent_actions(cx);
        self.persist_agent_session_if_changed();
        let bus_changed = self.drain_control_bus(cx) || agent_changed;
        let now = std::time::Instant::now();
        if let Some(previous) = self.last_tick.replace(now) {
            let state = self.backend.playback();
            if self.replay && state.is_playing {
                let t = state.current_time + (now - previous).as_secs_f64() * state.speed;
                let end = state.stats.duration_s;
                self.backend.dispatch(Intent::Seek(t.min(end)));
                if t >= end {
                    self.backend.dispatch(Intent::TogglePlay);
                }
            }
        }
        // Pointer events already update the local editor. Only external workspace changes need polling here.
        if !bus_changed
            && self.modeling_layout
            && !self.replay
            && std::env::var_os("DOROBOT_UX_REPORT").is_none()
            && self.backend.aisle().is_some_and(|w| !w.busy())
        {
            if self.last_idle_model_sync.is_some_and(|last| now.duration_since(last).as_secs_f64() < 0.5) {
                return;
            }
            self.last_idle_model_sync = Some(now);
        }
        self.sync(cx);
    }

    fn handle_actions(&mut self, cx: &mut Cx, actions: &Actions) {
        // Typing a message, each IME composition step included, changes nothing else on
        // screen until it is sent. A full sync per keystroke made Chinese input lag.
        let chat_input = self.ui.text_input(cx, ids!(agent_pane.chat_input)).widget_uid();
        if !actions.is_empty()
            && actions
                .iter()
                .all(|a| a.as_widget_action().is_some_and(|a| a.widget_uid == chat_input))
        {
            return;
        }
        if self.ui.button(cx, ids!(shell_stop_all)).clicked(actions) {
            self.stop_agent_work();
            if let Some(bus) = &self.control_bus {
                bus.run.lock().unwrap_or_else(|e| e.into_inner()).stop_all_runs();
                self.last_stop_counter = bus
                    .shell
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .trigger_stop_all();
            }
            self.backend.dispatch(Intent::Aisle(AisleAction::Stop));
            self.sync(cx);
            return;
        }
        if self.ui.button(cx, ids!(agent_setup_btn)).clicked(actions) {
            self.set_onboarding_open(!self.onboarding_open);
            if self.onboarding_open {
                let any_verified = self.provider_probes.iter().any(|p| p.auth_verified);
                if !any_verified {
                    self.spawn_native_qualification(RuntimeKind::ALL.to_vec());
                } else {
                    let rt = self.setup_profile().runtime;
                    if !self.provider_probes.iter().any(|p| p.runtime == rt && p.auth_verified) {
                        self.spawn_native_qualification(vec![rt]);
                    }
                }
            }
            self.sync(cx);
            return;
        }
        if self.ui.button(cx, ids!(agent_toggle_btn)).clicked(actions) {
            let currently_open = self.agent_visible();
            self.set_agent_open(cx, !currently_open, false);
            self.sync(cx);
            return;
        }
        match self.ui.approval_modal(cx, ids!(approval_modal)).action(actions) {
            ApprovalModalAction::Deny => {
                self.deny_pending_approval();
                self.sync(cx);
                return;
            }
            ApprovalModalAction::ApproveOnce => {
                self.approve_pending_approval();
                self.sync(cx);
                return;
            }
            ApprovalModalAction::None => {}
        }
        match self.ui.agent_onboarding_pane(cx, ids!(agent_onboarding)).action(actions) {
            OnboardingAction::Back | OnboardingAction::Cancel => {
                // Leaving without Save drops every edit made on the page.
                self.set_onboarding_open(false);
                self.sync(cx);
                return;
            }
            OnboardingAction::SelectRuntime(rt) => {
                let models = agent_onboarding::runtime_models(rt, &self.provider_probes);
                // The page shows the runtime chosen: it is connected only if that is the one the
                // operator connected. Another runtime has to be connected with its own button.
                let connected = rt == self.agent_profile.runtime && self.agent_profile.connected;
                let draft = self.setup_profile_mut();
                draft.runtime = rt;
                draft.connected = connected;
                if let Some((first_id, _)) = models.first() {
                    draft.model_or_profile = first_id.clone();
                }
                draft.reasoning_effort = "medium".into();
                self.sync(cx);
                return;
            }
            OnboardingAction::SelectModel(model) => {
                self.setup_profile_mut().model_or_profile = model;
                self.sync(cx);
                return;
            }
            OnboardingAction::SelectEffort(effort) => {
                self.setup_profile_mut().reasoning_effort = effort;
                self.sync(cx);
                return;
            }
            OnboardingAction::SelectPolicy(policy) => {
                // A choice only: it is enforced, shown in the agent panel and stored on Save.
                self.setup_profile_mut().policy = policy;
                self.sync(cx);
                return;
            }
            OnboardingAction::SelectYolo(enabled) => {
                let draft = self.setup_profile_mut();
                let rt = draft.runtime;
                if enabled {
                    draft.yolo_runtimes.insert(rt);
                } else {
                    draft.yolo_runtimes.remove(&rt);
                }
                self.sync(cx);
                return;
            }
            OnboardingAction::ConnectLocal => {
                let rt = self.setup_profile().runtime;
                self.account_preference = AccountPreference::Selected;
                if self.account_checks.iter().any(|(pending, _)| *pending == rt) {
                    return;
                }
                let verified = self
                    .provider_probes
                    .iter()
                    .any(|p| p.runtime == rt && p.auth_verified);
                if verified {
                    // Connecting is an action on the account shown, not an edit: it takes the
                    // runtime, model and effort on the page; the policy still waits for Save.
                    let shown = self.setup_profile().clone();
                    self.setup_profile_mut().connected = true;
                    if self.agent_profile.runtime != shown.runtime {
                        self.stop_agent_turn("the safety policy or the agent changed");
                        self.agent_conversation = Default::default();
                        self.chat_model.codex_thread = None;
                        self.persist_agent_session();
                        if self.agent_profile.policy == AgentPolicy::FullAccess {
                            // Full access was saved for the other agent. For this one it has to
                            // be chosen and saved again: Connect never puts it in force.
                            self.agent_profile.policy = AgentPolicy::default();
                            if let Some(disp) = &self.security_dispatcher {
                                disp.audit_operator_event(
                                    "operator.set_policy",
                                    "policy_changed:FullAccess->PreviewFirst (another agent was connected)",
                                );
                            }
                            self.agent_feed.push(AgentFeedItem::Tool {
                                name: "Safety policy".into(),
                                detail: "Full access was switched off because another agent was connected. Choose it again and save to use it with this agent.".into(),
                                warn: true,
                            });
                        }
                    }
                    self.agent_profile.runtime = shown.runtime;
                    self.agent_profile.model_or_profile = shown.model_or_profile;
                    self.agent_profile.reasoning_effort = shown.reasoning_effort;
                    self.agent_profile.connected = true;
                    self.store_agent_profile();
                    self.sync_bus_profile();
                } else {
                    let cwd = dorobot_studio_core::runtime::root();
                    match dorobot_agent_bridge::start_provider_login(rt, &cwd) {
                        Ok(msg) => {
                            if let Some(p) =
                                self.provider_probes.iter_mut().find(|p| p.runtime == rt)
                            {
                                p.auth_detail = Some(msg);
                            }
                        }
                        Err(err) => {
                            if let Some(p) =
                                self.provider_probes.iter_mut().find(|p| p.runtime == rt)
                            {
                                p.auth_detail = Some(format!("Login launch error: {err}"));
                            }
                        }
                    }
                    self.spawn_native_qualification(vec![rt]);
                }
                self.sync(cx);
                return;
            }
            OnboardingAction::CheckLocal | OnboardingAction::RefreshModels => {
                let rt = self.setup_profile().runtime;
                self.spawn_native_qualification(vec![rt]);
                self.sync(cx);
                return;
            }
            OnboardingAction::ToggleAdvanced => {
                self.onboarding_advanced = !self.onboarding_advanced;
                self.sync(cx);
                return;
            }
            OnboardingAction::DisconnectLocal => {
                self.account_preference = AccountPreference::Disconnected;
                self.setup_profile_mut().connected = false;
                self.agent_profile.connected = false;
                self.stop_agent_turn("the agent was disconnected");
                self.agent_conversation = Default::default();
                self.chat_model.codex_thread = None;
                self.persist_agent_session();
                self.store_agent_profile();
                self.sync(cx);
                return;
            }
            OnboardingAction::WorkspaceChanged(ws) => {
                self.setup_profile_mut().custom_workspace = (!ws.trim().is_empty()).then_some(ws);
                self.sync(cx);
                return;
            }
            OnboardingAction::Save => {
                if !self.setup_can_save() {
                    return;
                }
                let before = self.agent_profile.policy;
                let runtime_before = self.agent_profile.runtime;
                let yolo_before = self.agent_profile.yolo_runtimes.clone();
                if let Some(draft) = self.onboarding_draft.take() {
                    self.agent_profile = draft;
                }
                if self.agent_profile.connected {
                    self.account_preference = AccountPreference::Selected;
                }
                let after = self.agent_profile.policy;
                let yolo_changed = self.agent_profile.yolo_runtimes != yolo_before;
                if after != before || self.agent_profile.runtime != runtime_before || yolo_changed {
                    // A turn keeps the sandbox it was started with, so it does not outlive the
                    // policy, permissions, or agent it was started under.
                    self.stop_agent_turn("the safety policy or the agent changed");
                    self.agent_conversation = Default::default();
                    self.chat_model.codex_thread = None;
                    self.persist_agent_session();
                }
                self.store_agent_profile();
                // In force at once, for the in-app agent and for tool clients alike.
                self.sync_bus_profile();
                if yolo_changed {
                    let rt = self.agent_profile.runtime;
                    let enabled = self.agent_profile.yolo_runtimes.contains(&rt);
                    if let Some(disp) = &self.security_dispatcher {
                        disp.audit_operator_event(
                            "operator.set_runtime_permissions",
                            &format!(
                                "{}:{}",
                                rt.default_binary(),
                                if enabled { "yolo" } else { "standard" }
                            ),
                        );
                    }
                }
                if after != before {
                    if let Some(disp) = &self.security_dispatcher {
                        disp.audit_operator_event(
                            "operator.set_policy",
                            &format!("policy_changed:{before:?}->{after:?}"),
                        );
                    }
                    self.agent_feed.push(AgentFeedItem::Tool {
                        name: i18n::text(self.language, "Safety policy"),
                        detail: self.policy_label(after),
                        warn: after == AgentPolicy::FullAccess,
                    });
                }
                self.set_onboarding_open(false);
                self.agent_open_override = Some(true);
                self.sync(cx);
                return;
            }
            OnboardingAction::None => {}
        }
        match self.ui.agent_pane(cx, ids!(agent_pane)).action(actions) {
            AgentPaneAction::Send(prompt) | AgentPaneAction::QuickPrompt(prompt) => {
                self.submit_agent_prompt(cx, prompt);
                self.sync(cx);
                return;
            }
            AgentPaneAction::NewSession => {
                self.start_new_agent_chat(cx);
                self.sync(cx);
                return;
            }
            AgentPaneAction::ToggleDock => {
                self.agent_dock_bottom = !self.agent_dock_bottom;
                self.agent_open_override = Some(true);
                self.sync(cx);
                return;
            }
            AgentPaneAction::OpenSetup => {
                self.set_onboarding_open(true);
                let rt = self.agent_profile.runtime;
                if !self.provider_probes.iter().any(|p| p.runtime == rt && p.auth_verified) {
                    self.spawn_native_qualification(vec![rt]);
                }
                self.sync(cx);
                return;
            }
            AgentPaneAction::Close => {
                self.set_agent_open(cx, false, false);
                self.sync(cx);
                return;
            }
            AgentPaneAction::UndoApplied => {
                if let (Some(disp), Some(bus)) = (self.security_dispatcher.clone(), self.control_bus.clone()) {
                    let rev = bus.scene.lock().unwrap_or_else(|e| e.into_inner()).state_rev();
                    if disp
                        .dispatch_tool(
                            "scene.undo",
                            &serde_json::json!({ "expected_state_rev": rev }),
                            Some(rev),
                            None,
                        )
                        .is_ok()
                    {
                        let export = bus
                            .scene
                            .lock()
                            .unwrap_or_else(|e| e.into_inner())
                            .export_for_ui();
                        self.last_synced_scene_rev = export.state_rev;
                        self.ui
                            .scene_editor_pane(cx, ids!(aisle_scene.composer))
                            .apply_store_export(cx, &export);
                    }
                }
                self.agent_feed.push(AgentFeedItem::Assistant {
                    speaker: "Studio Agent".into(),
                    text: "Reverted the previous scene change transaction.".into(),
                });
                self.persist_agent_session();
                self.sync(cx);
                return;
            }
            AgentPaneAction::ReviewApproval(feed_index) => {
                self.review_approval(feed_index);
                self.sync(cx);
                return;
            }
            AgentPaneAction::None => {}
        }
        if self.ui.button(cx, ids!(aisle_scene.composer.starter_agent)).clicked(actions)
            || self.ui.button(cx, ids!(aisle_scene.composer.ai_drawer_btn)).clicked(actions)
        {
            // Also in fullscreen modeling, where the panel is otherwise kept out of the way.
            self.set_agent_open(cx, true, true);
            self.sync(cx);
            self.apply_agent_focus(cx);
            return;
        }
        if self.ui.button(cx, ids!(aisle_evidence.diagnose_ev)).clicked(actions) {
            let has_trial = self
                .backend
                .aisle()
                .is_some_and(|w| w.evidence["task_success"].is_boolean());
            if !has_trial {
                self.agent_open_override = Some(true);
                self.agent_feed.push(AgentFeedItem::Assistant {
                    speaker: "Studio Agent".into(),
                    text: if self.language == Language::Chinese {
                        "当前还没有已完成的仿真记录，无法诊断。请先在「任务」页准备控制器并在「运行」页执行仿真（或直接让我启动仿真）。".into()
                    } else {
                        "No completed simulation trial to diagnose yet. Prepare a controller in Task and run Nexus 3D first (or ask me to start simulation).".into()
                    },
                });
                self.sync(cx);
                return;
            }
            let failed = self
                .backend
                .aisle()
                .is_some_and(|w| w.evidence["task_success"].as_bool() == Some(false));
            let has_obstacle_contact = self.backend.aisle().is_some_and(|w| {
                w.evidence["environment_contacts"]
                    .as_object()
                    .is_some_and(|m| !m.is_empty())
            });
            let prompt = if failed && has_obstacle_contact {
                "Diagnose the obstacle contact failure from last_run contacts and nexus_env, reposition the colliding obstacle safely out of the robot's path using move_object, and re-run using start_simulation."
            } else if failed {
                "Diagnose why the last trial failed from its telemetry (check kp, kd, fixture, tracking error) and repair & re-run the controller using repair_and_rerun so it passes."
            } else {
                "Diagnose the last trial telemetry and suggest any controller or scene improvements."
            };
            self.submit_agent_prompt(cx, prompt.into());
            self.sync(cx);
            return;
        }
        if self.ui.button(cx, ids!(aisle_task.edit_binding_btn)).clicked(actions) {
            if self.task_view != TaskView::Scene {
                self.select_task_view(cx, TaskView::Scene);
                self.ui
                    .task_binding(cx, ids!(aisle_task.project_task))
                    .browse(cx, None, self.bound_robot.unwrap_or(Robot::Nano));
            }
            self.sync(cx);
            return;
        }
        if self.ui.button(cx, ids!(lang_toggle)).clicked(actions) {
            self.toggle_language(cx);
            return;
        }
        if self.ui.button(cx, ids!(theme_toggle)).clicked(actions) {
            self.toggle_theme(cx);
            return;
        }
        if self.ui.button(cx, ids!(aisle_task.next_run)).clicked(actions)
            || self.ui.button(cx, ids!(aisle_robot.run_preflight_trial)).clicked(actions) {
            self.navigate("aisle_run");
        } else if self.ui.button(cx, ids!(aisle_run.open_evidence)).clicked(actions) {
            self.navigate("aisle_evidence");
        } else if self.ui.button(cx, ids!(aisle_evidence.ev_catalog.ev_edit_scene)).clicked(actions) {
            if let Some(name) = self
                .ui
                .trial_evidence(cx, ids!(aisle_evidence.ev_catalog))
                .selected_scene_name()
            {
                self.ui
                    .scene_editor_pane(cx, ids!(aisle_scene.composer))
                    .open_by_name(cx, &name);
            }
            self.navigate("aisle_scene");
        } else if self.ui.button(cx, ids!(aisle_robot.next_scene)).clicked(actions)
            || self.ui.button(cx, ids!(aisle_run.check_scene)).clicked(actions)
            || self.ui.button(cx, ids!(aisle_run.review_scene_empty)).clicked(actions)
            || self.ui.button(cx, ids!(aisle_task.project_task.open_scene_btn)).clicked(actions) {
            self.navigate("aisle_scene");
        } else if self.ui.button(cx, ids!(aisle_run.check_robot)).clicked(actions)
            || self.ui.button(cx, ids!(aisle_run.review_robot_empty)).clicked(actions) {
            self.navigate("aisle_robot");
        } else if self.ui.button(cx, ids!(aisle_run.prepare_run)).clicked(actions)
            || self.ui.button(cx, ids!(aisle_scene.next_task)).clicked(actions) {
            self.select_task_view(cx, TaskView::Controller);
            self.navigate("aisle_task");
        } else if self.ui.button(cx, ids!(aisle_task.project_task.continue_controller)).clicked(actions) {
            self.select_task_view(cx, TaskView::Controller);
        } else if self.ui.button(cx, ids!(aisle_evidence.prepare_evidence)).clicked(actions) {
            let ready = self.backend.aisle().is_some_and(|w| w.prepared.is_some());
            self.navigate(if ready { "aisle_run" } else { "aisle_task" });
        } else if self
            .ui
            .button(cx, ids!(aisle_scene.create_bound_task))
            .clicked(actions)
        {
            if let Some(pin) = self
                .ui
                .scene_editor_pane(cx, ids!(aisle_scene.composer))
                .task_scene()
            {
                self.navigate("aisle_task");
                self.select_task_view(cx, TaskView::Scene);
                self.sync(cx);
                self.ui
                    .task_binding(cx, ids!(aisle_task.project_task))
                    .browse(cx, Some(pin), self.bound_robot.unwrap_or(Robot::Nano));
            }
        } else if self
            .ui
            .button(cx, ids!(aisle_task.select_scene))
            .clicked(actions)
        {
            if self.task_view != TaskView::Scene {
                self.select_task_view(cx, TaskView::Scene);
                self.ui.task_binding(cx, ids!(aisle_task.project_task))
                    .browse(cx, None, self.bound_robot.unwrap_or(Robot::Nano));
            }
        } else if self.ui.button(cx, ids!(aisle_task.task_controller)).clicked(actions) {
            self.select_task_view(cx, TaskView::Controller);
        } else if self.ui.button(cx, ids!(aisle_task.skill_mode)).clicked(actions) {
            self.select_task_view(cx, TaskView::Skills);
        } else if self.ui.button(cx, ids!(aisle_task.project_task.activate)).clicked(actions)
            || self.ui.button(cx, ids!(aisle_task.project_task.save_task)).clicked(actions)
            || self.ui.button(cx, ids!(aisle_task.project_task.save_task_as)).clicked(actions)
            || self.ui.button(cx, ids!(aisle_task.project_task.delete_task)).clicked(actions)
        {
            self.update_bound_status();
            self.persist_nexus_environment();
        } else if let Some(page) = self.pages.tab_selection(actions) {
            self.navigate(page.id);
            if page.id == "aisle_task" && self.task_view == TaskView::Scene {
                self.ui
                    .task_binding(cx, ids!(aisle_task.project_task))
                    .browse(cx, None, self.bound_robot.unwrap_or(Robot::Nano));
            }
        } else if self.ui.button(cx, ids!(back)).clicked(actions) {
            self.replay = false;
            self.navigate("aisle_evidence");
        } else if self.replay {
            let play = self.ui.play_screen(cx, ids!(page_play));
            let _ = play.handle_toolbar_actions(cx, actions);
            for action in actions.iter().filter_map(|a| a.as_widget_action()) {
                let intent = match action.cast::<TimelineAction>() {
                    TimelineAction::Seek(t) => Some(Intent::Seek(t)),
                    TimelineAction::SpeedChanged(v) => Some(Intent::SetSpeed(v)),
                    TimelineAction::Play | TimelineAction::Pause => Some(Intent::TogglePlay),
                    TimelineAction::StepForward => Some(Intent::StepFrames(1)),
                    TimelineAction::StepBackward => Some(Intent::StepFrames(-1)),
                    _ => match action.cast::<PlaybackAction>() {
                        PlaybackAction::Play | PlaybackAction::Pause => Some(Intent::TogglePlay),
                        PlaybackAction::StepForward => Some(Intent::StepFrames(1)),
                        PlaybackAction::StepBackward => Some(Intent::StepFrames(-1)),
                        _ => None,
                    },
                };
                if let Some(i) = intent {
                    self.backend.dispatch(i);
                }
            }
            if let Some(ep) = play.clicked_episode(cx, actions) {
                self.backend.dispatch(Intent::SelectEpisode(ep));
            }
            let current_ep = self.backend.playback().selected;
            if let Some(intent) = play.curation_intent(cx, actions, current_ep) {
                self.backend.dispatch(intent);
            }
            if let Some(intent) = play.speed_intent(cx, actions, self.backend.playback()) {
                self.backend.dispatch(intent);
            }
            if play.view_mode_clicked(cx, actions) {
                play.toggle_room_view(cx, self.backend.playback());
            }
        } else {
            let open = ["replay", "previous_change", "current_change"]
                .iter()
                .any(|name| {
                    self.ui
                        .button(cx, &[live_id!(aisle_evidence), LiveId::from_str(name)])
                        .clicked(actions)
                });
            if open {
                // Only a click that opens a dataset switches to Replay. The backend stays on
                // its Play screen after an earlier open, so leave that screen before asking:
                // the same buttons also start an export, which keeps the operator on Evidence.
                self.backend.dispatch(Intent::Navigate(Screen::Library));
            }
            self.pages.handle_actions(cx, actions, &mut self.backend);
            self.replay = open
                && self.backend.screen() == Screen::Play
                && self.backend.dataset_id().is_some();
            if self.replay {
                // This shell has no second replay window, so the button for one is not offered.
                self.ui.widget(cx, ids!(page_play.new_window)).set_visible(cx, false);
            }
        }
        self.sync(cx);
    }
}

impl AppMain for App {
    fn script_mod(vm: &mut ScriptVm) -> ScriptValue {
        static INIT_THEME: std::sync::Once = std::sync::Once::new();
        INIT_THEME.call_once(|| {
            let prefs = load_preferences();
            frame::set_light_mode(if prefs.dark { 0.0 } else { 1.0 });
        });
        dorobot_studio_core::register_ui_with_theme(vm, frame::light_mode() > 0.5);
        registry().register_widgets(vm);
        agent_panel::script_mod(vm);
        agent_onboarding::script_mod(vm);
        approval_modal::script_mod(vm);
        self::script_mod(vm)
    }
    fn handle_event(&mut self, cx: &mut Cx, event: &Event) {
        if let Event::WindowGeomChange(geom) = event {
            let w = geom.new_geom.inner_size.x;
            if w > 0.0 && (self.window_width - w).abs() > 1.0 {
                self.window_width = w;
                if self.started {
                    self.sync(cx);
                }
            }
        }
        if matches!(event, Event::LiveEdit | Event::ScriptReapply) && self.started {
            self.pages.reapply(cx);
            let pages = self.ui.widget(cx, ids!(pages));
            let tabs = self.ui.widget(cx, ids!(tabs));
            if let Err(error) = self
                .pages
                .mount(cx, &pages)
                .and_then(|_| self.pages.mount_tabs(cx, &tabs))
            {
                log!("Plugin reload failed: {}", error);
            }
            self.apply_tab_symbols(cx);
            frame::bump_theme_revision();
            self.applied_theme_rev = 0;
            self.composer_chrome = None;
            self.sync(cx);
            return;
        }
        if matches!(event, Event::Signal) && self.started {
            let agent_changed = self.poll_agent_bridge();
            let pending_ready = !self.pending_native_actions.is_empty()
                && !self.backend.aisle().is_some_and(|w| w.busy())
                && self.aisle_loop_stage == 0;
            if self.drain_control_bus(cx) || agent_changed || pending_ready {
                self.sync(cx);
            }
        }
        if self.started && self.pending_approval.is_some() && approval_sheet_owns(event) {
            // The approval sheet is modal: while it is up, pointer and keyboard input reach the
            // sheet and nothing behind or around it. Esc is the same as Deny.
            if matches!(event, Event::KeyDown(key) if key.key_code == KeyCode::Escape) {
                self.deny_pending_approval();
                self.sync(cx);
                return;
            }
            self.ui
                .widget(cx, ids!(approval_modal_slot))
                .handle_event(cx, event, &mut Scope::empty());
            return;
        }
        if let Event::KeyDown(key) = event {
            let primary = if cfg!(target_os = "macos") {
                key.modifiers.logo && !key.modifiers.control
            } else {
                (key.modifiers.control || key.modifiers.logo) && !(key.modifiers.control && key.modifiers.logo)
            };
            if (primary && !key.modifiers.shift && !key.modifiers.alt && key.key_code == KeyCode::KeyJ)
                || key.key_code == KeyCode::F8
            {
                let open = self.agent_visible();
                self.set_agent_open(cx, !open, false);
                self.sync(cx);
                return;
            }
            if primary && key.modifiers.shift && !key.modifiers.alt && key.key_code == KeyCode::KeyL {
                self.toggle_theme(cx);
                return;
            }
            if self.replay
                && key.key_code == KeyCode::KeyZ
                && (key.modifiers.logo || key.modifiers.control)
                && !key.modifiers.shift
                && !key.modifiers.alt
                && !cx.text_input_has_focus()
            {
                // Replay tells the operator that Ctrl/Cmd+Z brings an excluded episode back.
                self.backend.dispatch(Intent::UndoExclude);
                self.sync(cx);
                return;
            }
            if primary && !key.modifiers.shift && !key.modifiers.alt {
                let page = match key.key_code {
                    KeyCode::Key1 => Some("aisle_robot"),
                    KeyCode::Key2 => Some("aisle_scene"),
                    KeyCode::Key3 => Some("aisle_task"),
                    KeyCode::Key4 => Some("aisle_run"),
                    KeyCode::Key5 => Some("aisle_evidence"),
                    KeyCode::Key6 => Some("aisle_octos"),
                    _ => None,
                };
                if let Some(page) = page {
                    self.navigate(page);
                    self.sync(cx);
                    return;
                }
            }
            if key.key_code == KeyCode::Space
                && key.modifiers.shift
                && !key.modifiers.logo
                && !key.modifiers.control
                && !key.modifiers.alt
                && !self.replay
                && self.pages.selected() == Some("aisle_scene")
                && !cx.text_input_has_focus()
                && self.ui.widget(cx, ids!(aisle_scene.composer)).visible()
                && self
                    .ui
                    .scene_editor_pane(cx, ids!(aisle_scene.composer))
                    .toggle_fullscreen(cx)
            {
                self.sync(cx);
                return;
            }
        }
        self.match_event(cx, event);
        self.ui.handle_event(cx, event, &mut Scope::empty());
    }
}
