//! Dedicated Local Agent Onboarding & Profile Page (Hagency Desktop model, ADR 0003 Rev 4).
use dorobot_agent_bridge::{AgentPolicy, LocalAgentProfile, ProviderProbe, RuntimeKind};
use dorobot_studio_core::{i18n, ui::frame};
use makepad_widgets::*;

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub enum OnboardingAction {
    #[default]
    None,
    Back,
    SelectRuntime(RuntimeKind),
    SelectModel(String),
    SelectEffort(String),
    SelectYolo(bool),
    SelectPolicy(AgentPolicy),
    ConnectLocal,
    CheckLocal,
    RefreshModels,
    ToggleAdvanced,
    DisconnectLocal,
    WorkspaceChanged(String),
    Save,
    Cancel,
}

script_mod! {
    use mod.prelude.widgets.*
    use mod.widgets.*

    mod.widgets.AgentOnboardingBase = #(AgentOnboardingPane::register_widget(vm))

    let ObChoice = DropDownFlat{
        width: Fill height: 32
        padding: Inset{left: 11 right: 28 top: 3 bottom: 3}
        margin: 0.0
        popup_menu: PopupMenu{
            width: Fit{max: FitBound.Rel{base: Base.Full factor: 0.94}}
            padding: 4 draw_bg.border_radius: 6.
            menu_item: PopupMenuItem{
                padding: Inset{left: 14 right: 14 top: 6 bottom: 6}
                draw_bg.border_radius: 4.
            }
        }
        draw_bg +: {
            light: instance(0.0)
            pixel: fn() {
                let sdf = Sdf2d.viewport(self.pos * self.rect_size)
                sdf.box(0.5, 0.5, self.rect_size.x - 1.0, self.rect_size.y - 1.0, 6.0)
                let idle = mix(#x1B1D22, #xFFFFFF, self.light)
                let dis = mix(#x1F2127, #xF3F5F8, self.light)
                let hov = mix(#x242730, #xF5F8FC, self.light)
                let base = mix(idle, dis, self.disabled)
                let edge0 = mix(#x30343D, #xD9DDE5, self.light)
                let acc = mix(#x0A84FF, #x007AFF, self.light)
                sdf.fill_keep(mix(base, hov, self.hover * (1.0 - self.disabled)))
                sdf.stroke(mix(edge0, acc, max(self.focus, self.active) * (1.0 - self.disabled)), 1.0)
                let x = self.rect_size.x - 13.0
                let y = self.rect_size.y * 0.5
                sdf.move_to(x - 3.5, y - 1.6)
                sdf.line_to(x, y + 1.8)
                sdf.line_to(x + 3.5, y - 1.6)
                sdf.stroke(mix(#xAEB5C2, #x4B525E, self.light), 1.3)
                return sdf.result
            }
        }
        draw_text +: {
            max_lines: 1 text_overflow: Ellipsis
            text_style: mod.widgets.ux.FONT_MEDIUM{font_size: 12.0}
        }
    }

    let ObFieldLabel = Label{
        width: Fill max_lines: 1 text: ""
        draw_text +: {
            light: instance(0.0)
            text_style: mod.widgets.ux.FONT_MEDIUM{font_size: 11.0}
            get_color: fn() { return mix(#xAEB5C2, #x4B525E, self.light) }
        }
    }

    let ObMuted = Label{
        width: Fill max_lines: 4 text: ""
        draw_text +: {
            light: instance(0.0)
            text_style: mod.widgets.ux.FONT_REGULAR{font_size: 11.5}
            get_color: fn() { return mix(#x9DA4B2, #x5C6472, self.light) }
        }
    }

    let ObCardTitle = Label{
        width: Fill max_lines: 1 text: ""
        draw_text +: {
            light: instance(0.0)
            text_style: mod.widgets.ux.FONT_BOLD{font_size: 13.0}
            get_color: fn() { return mix(#xEEF0F4, #x1C1E23, self.light) }
        }
    }

    let ObKvBox = View{
        width: Fill height: Fit padding: Inset{left: 9 right: 9 top: 6 bottom: 6}
        show_bg: true
        draw_bg +: {
            light: instance(0.0)
            pixel: fn() {
                let sdf = Sdf2d.viewport(self.pos * self.rect_size)
                sdf.box(0.5, 0.5, self.rect_size.x - 1.0, self.rect_size.y - 1.0, 5.0)
                sdf.fill_keep(mix(#x1B1D22, #xFFFFFF, self.light))
                sdf.stroke(mix(#x30343D, #xD9DDE5, self.light), 1.0)
                return sdf.result
            }
        }
        val := Label{
            width: Fill max_lines: 1 text_overflow: Ellipsis text: ""
            draw_text +: {
                light: instance(0.0)
                text_style: mod.widgets.ux.FONT_REGULAR{font_size: 11.0}
                get_color: fn() { return mix(#xEEF0F4, #x1C1E23, self.light) }
            }
        }
    }

    mod.widgets.AgentOnboardingPane = set_type_default() do mod.widgets.AgentOnboardingBase{
        width: Fill height: Fill flow: Down spacing: 0
        show_bg: true
        draw_bg +: {
            light: instance(0.0)
            pixel: fn() { return mix(#x18191D, #xF2F2F7, self.light) }
        }

        // Row 2 ground-blended sub-header matching mockup.
        ob_subbar := View{
            width: Fill height: 40 flow: Right align: Align{y: 0.5}
            padding: Inset{left: 16 right: 16 top: 0 bottom: 0}
            spacing: 10
            show_bg: true
            draw_bg +: {
                light: instance(0.0)
                pixel: fn() {
                    let base = mix(#x18191D, #xF2F2F7, self.light)
                    let edge = mix(#x272A31, #xE1E4EB, self.light)
                    let t = step(self.rect_size.y - 1.0, self.pos.y * self.rect_size.y)
                    return mix(base, edge, t)
                }
            }
            ob_mode_pill := mod.widgets.ux.MockupChip{
                draw_bg +: {tone: 2.0}
                chip_text +: {text: "Local Agent Onboarding" draw_text +: {tone: 2.0}}
            }
            View{width: Fill height: 1}
            ob_status_pill := mod.widgets.ux.MockupChip{
                draw_bg +: {tone: 1.0}
                chip_text +: {text: "✓ Codex · gpt-5.4" draw_text +: {tone: 1.0}}
            }
            btn_back_ws := mod.widgets.ux.ToolButton{
                height: 30 min_height: 30
                padding: Inset{left: 12 right: 12 top: 0 bottom: 0}
                text: "← Back to Workspace"
            }
        }

        ob_scroll := ScrollYView{
            width: Fill height: Fill flow: Down
            padding: Inset{left: 24 right: 24 top: 8 bottom: 10}
            align: Align{x: 0.5}

            ob_wrap := View{
                width: 760 height: Fit flow: Down spacing: 8

                // Top Banner Card (blue/teal soft gradient border)
                ob_banner := View{
                    width: Fill height: Fit flow: Right align: Align{y: 0.0}
                    padding: Inset{left: 14 right: 14 top: 9 bottom: 9}
                    spacing: 12
                    show_bg: true
                    draw_bg +: {
                        light: instance(0.0)
                        pixel: fn() {
                            let sdf = Sdf2d.viewport(self.pos * self.rect_size)
                            sdf.box(0.5, 0.5, self.rect_size.x - 1.0, self.rect_size.y - 1.0, 10.0)
                            let left = mix(#x192B40, #xE4F0FF, self.light)
                            let right = mix(#x172B30, #xE3F5F4, self.light)
                            sdf.fill_keep(mix(left, right, self.pos.x))
                            sdf.stroke(mix(#x2A5B8E, #x8EBDF7, self.light), 1.0)
                            return sdf.result
                        }
                    }
                    View{
                        width: Fill height: Fit flow: Down spacing: 4
                        banner_title := Label{
                            width: Fill max_lines: 2 text: "Connect a Local Agent on This Device"
                            draw_text +: {
                                light: instance(0.0)
                                text_style: mod.widgets.ux.FONT_BOLD{font_size: 15.0}
                                get_color: fn() { return mix(#xEEF0F4, #x1C1E23, self.light) }
                            }
                        }
                        banner_sub := ObMuted{
                            text: "AISLE Studio never stores your credentials. Connect an existing local agent installed on this device, then choose its model, reasoning effort, and safety policy."
                        }
                    }
                    banner_chip := mod.widgets.ux.MockupChip{
                        draw_bg +: {tone: 1.0}
                        chip_text +: {text: "✓ Local account connected" draw_text +: {tone: 1.0}}
                    }
                }

                // Card 1: 1. Local Agent Runtime & Account
                card_runtime := mod.widgets.ux.Card{
                    width: Fill height: Fit flow: Down padding: 11 spacing: 7
                    View{
                        width: Fill height: Fit flow: Right align: Align{y: 0.5} spacing: 8
                        rt_card_title := ObCardTitle{text: "1. Local Agent Runtime & Account"}
                        rt_card_hint := ObMuted{width: Fit max_lines: 1 text: "Uses your local sign-in"}
                    }
                    View{
                        width: Fill height: Fit flow: Right spacing: 12
                        View{
                            width: Fill height: Fit flow: Down spacing: 4
                            rt_lbl := ObFieldLabel{text: "Local agent runtime"}
                            ob_runtime := ObChoice{
                                labels: [
                                    "Codex (OpenAI Codex CLI)"
                                    "Claude Code (Anthropic CLI)"
                                    "Octos (Local Octos Profiles)"
                                ]
                            }
                        }
                        View{
                            width: Fill height: Fit flow: Down spacing: 4
                            permissions_lbl := ObFieldLabel{text: "Runtime permissions"}
                            ob_permissions := ObChoice{labels: ["Standard" "YOLO · Bypass permissions"]}
                        }
                    }
                    account_box := View{
                        width: Fill height: Fit flow: Right align: Align{y: 0.5} spacing: 12
                        padding: Inset{left: 12 right: 12 top: 9 bottom: 9}
                        show_bg: true
                        draw_bg +: {
                            light: instance(0.0)
                            connected: instance(1.0)
                            pixel: fn() {
                                let sdf = Sdf2d.viewport(self.pos * self.rect_size)
                                sdf.box(0.5, 0.5, self.rect_size.x - 1.0, self.rect_size.y - 1.0, 8.0)
                                let bg_ok = mix(#x152F21, #xE7F6EC, self.light)
                                let ed_ok = mix(#x286640, #x8CD2A3, self.light)
                                let bg_off = mix(#x2B2E35, #xEEF1F6, self.light)
                                let ed_off = mix(#x30343D, #xD9DDE5, self.light)
                                sdf.fill_keep(mix(bg_off, bg_ok, self.connected))
                                sdf.stroke(mix(ed_off, ed_ok, self.connected), 1.0)
                                return sdf.result
                            }
                        }
                        View{
                            width: Fill height: Fit flow: Down spacing: 2
                            account_status := Label{
                                width: Fill max_lines: 2 text: ""
                                draw_text +: {
                                    light: instance(0.0)
                                    connected: instance(1.0)
                                    text_style: mod.widgets.ux.FONT_BOLD{font_size: 12.5}
                                    get_color: fn() {
                                        let good = mix(#x30D158, #x248A3D, self.light)
                                        let off = mix(#xEEF0F4, #x1C1E23, self.light)
                                        return mix(off, good, self.connected)
                                    }
                                }
                            }
                            account_sub := ObMuted{text: ""}
                        }
                        btn_connect := mod.widgets.ux.PrimaryButton{
                            visible: false height: 30 min_height: 30
                            padding: Inset{left: 12 right: 12 top: 0 bottom: 0}
                            text: "Connect my local account"
                        }
                        btn_check := mod.widgets.ux.ToolButton{
                            height: 30 min_height: 30
                            padding: Inset{left: 12 right: 12 top: 0 bottom: 0}
                            text: "Check local account"
                        }
                    }
                }

                // Card 2: 2. Model, Reasoning Effort & Safety Policy
                card_policy := mod.widgets.ux.Card{
                    width: Fill height: Fit flow: Down padding: 11 spacing: 7
                    View{
                        width: Fill height: Fit flow: Right align: Align{y: 0.5} spacing: 8
                        pol_card_title := ObCardTitle{text: "2. Model, Reasoning Effort & Safety Policy"}
                        btn_refresh_models := mod.widgets.ux.ToolButton{
                            height: 26 min_height: 26
                            padding: Inset{left: 10 right: 10 top: 0 bottom: 0}
                            text: "Refresh available models"
                        }
                    }
                    View{
                        width: Fill height: Fit flow: Right spacing: 12
                        View{
                            width: Fill height: Fit flow: Down spacing: 4
                            model_lbl := ObFieldLabel{text: "Local model or Octos profile"}
                            ob_model := ObChoice{labels: ["gpt-5.4 (Default)" "gpt-5.3-codex" "gpt-5.4-mini"]}
                        }
                        View{
                            width: Fill height: Fit flow: Down spacing: 4
                            effort_lbl := ObFieldLabel{text: "Reasoning effort"}
                            ob_effort := ObChoice{labels: ["Low" "Medium (default)" "High" "Xhigh"]}
                        }
                    }
                    View{
                        width: Fill height: Fit flow: Down spacing: 4
                        policy_lbl := ObFieldLabel{text: "Studio edit and approval policy"}
                        // Opens under the control, or over it when the window ends first, so
                        // every policy is on screen at once (the control sits low on the page).
                        ob_policy := ObChoice{
                            popup_menu_position: #(makepad_widgets::drop_down::PopupMenuPosition::BelowInput)
                            labels: [
                                "Preview draft edits first · Ask operator on hardware/release (Recommended)"
                                "Auto-apply draft edits (+1-click Undo) · Ask operator on hardware/release"
                                "Read-only advisor (inspect & diagnose only)"
                                "Full access · no confirmations, no simulation limit · Ask operator on hardware/release"
                            ]
                        }
                        // Shown only while Full access is the choice on this page.
                        policy_warning := Label{
                            visible: false width: Fill
                            padding: Inset{top: 4}
                            text: ""
                            draw_text +: {
                                light: instance(0.0)
                                text_style: mod.widgets.ux.FONT_MEDIUM{font_size: 11.0}
                                get_color: fn() { return mix(#xFF9F0A, #xB25E00, self.light) }
                            }
                        }
                    }

                    // Collapsible Advanced Settings
                    btn_adv_toggle := mod.widgets.ux.QuietButton{
                        width: Fit height: 24 min_height: 24
                        padding: Inset{left: 4 right: 8 top: 0 bottom: 0}
                        text: "▸ Advanced settings"
                    }
                    adv_box := View{
                        visible: false width: Fill height: Fit flow: Down spacing: 10
                        padding: Inset{left: 14 right: 14 top: 12 bottom: 12}
                        show_bg: true
                        draw_bg +: {
                            light: instance(0.0)
                            pixel: fn() {
                                let sdf = Sdf2d.viewport(self.pos * self.rect_size)
                                sdf.box(0.5, 0.5, self.rect_size.x - 1.0, self.rect_size.y - 1.0, 8.0)
                                sdf.fill_keep(mix(#x2B2E35, #xEEF1F6, self.light))
                                sdf.stroke(mix(#x30343D, #xD9DDE5, self.light), 1.0)
                                return sdf.result
                            }
                        }
                        View{
                            width: Fill height: Fit flow: Right align: Align{y: 0.5} spacing: 10
                            View{
                                width: Fill height: Fit flow: Down spacing: 2
                                adv_conn_title := ObFieldLabel{text: "Local account connection"}
                                adv_conn_sub := ObMuted{text: "Disconnecting here keeps your local runtime signed in."}
                            }
                            btn_disconnect := mod.widgets.ux.ToolButton{
                                height: 30 min_height: 30
                                text: "Disconnect local account"
                            }
                        }
                        View{
                            width: Fill height: Fit flow: Down spacing: 5
                            adv_ws_lbl := ObFieldLabel{text: "Agent workspace on this device"}
                            ob_workspace := TextInput{
                                width: Fill height: 34 is_multiline: false
                                padding: Inset{left: 10 right: 10 top: 7 bottom: 7}
                                empty_text: "Automatic: private workspace for this Studio project"
                            }
                        }
                        View{
                            width: Fill height: Fit flow: Right align: Align{y: 0.5} spacing: 10
                            adv_tr_lbl := ObMuted{width: 84 text: "Transport"}
                            adv_transport := ObKvBox{}
                        }
                        View{
                            width: Fill height: Fit flow: Right align: Align{y: 0.5} spacing: 10
                            adv_br_lbl := ObMuted{width: 84 text: "Tool bridge"}
                            adv_bridge := ObKvBox{}
                        }
                    }
                }
            }
        }

        // Sticky bottom action bar — always visible even when Advanced settings is expanded.
        ob_footer := View{
            width: Fill height: 52 flow: Right align: Align{x: 0.5 y: 0.5}
            padding: Inset{left: 24 right: 24 top: 0 bottom: 0}
            show_bg: true
            draw_bg +: {
                light: instance(0.0)
                pixel: fn() {
                    let base = mix(#x1C1E23, #xFFFFFF, self.light)
                    let edge = mix(#x2B2E36, #xDFE2E8, self.light)
                    let top = 1.0 - step(1.0, self.pos.y * self.rect_size.y)
                    return mix(base, edge, top)
                }
            }
            View{
                width: 760 height: Fit flow: Right align: Align{y: 0.5} spacing: 8
                footer_hint := ObMuted{text: "Saved profile is used automatically in the Studio Agent panel."}
                btn_cancel := mod.widgets.ux.ToolButton{height: 32 min_height: 32 text: "Cancel"}
                btn_save := mod.widgets.ux.PrimaryButton{height: 32 min_height: 32 padding: Inset{left: 14 right: 14} text: "Save local agent profile"}
            }
        }
    }
}

#[derive(Script, ScriptHook, Widget)]
pub struct AgentOnboardingPane {
    #[deref]
    view: View,
    #[rust]
    model_ids: Vec<String>,
    #[rust]
    effort_ids: Vec<String>,
    #[rust]
    runtime_statuses: Option<[Option<bool>; 3]>,
    #[rust]
    applied_theme_rev: u64,
    #[rust]
    applied_lang: Option<i18n::Language>,
}

impl Widget for AgentOnboardingPane {
    fn handle_event(&mut self, cx: &mut Cx, event: &Event, scope: &mut Scope) {
        if !self.view.visible {
            return;
        }
        let uid = self.widget_uid();
        let actions = cx.capture_actions(|cx| self.view.handle_event(cx, event, scope));

        if self.view.button(cx, ids!(btn_back_ws)).clicked(&actions) {
            cx.widget_action(uid, OnboardingAction::Back);
        }
        if let Some(idx) = self.view.drop_down(cx, ids!(ob_runtime)).selected(&actions) {
            let rt = match idx {
                1 => RuntimeKind::ClaudeCode,
                2 => RuntimeKind::Octos,
                _ => RuntimeKind::Codex,
            };
            cx.widget_action(uid, OnboardingAction::SelectRuntime(rt));
        }
        if let Some(idx) = self.view.drop_down(cx, ids!(ob_model)).selected(&actions) {
            if let Some(id) = self.model_ids.get(idx).cloned() {
                cx.widget_action(uid, OnboardingAction::SelectModel(id));
            }
        }
        if let Some(idx) = self.view.drop_down(cx, ids!(ob_effort)).selected(&actions) {
            if let Some(id) = self.effort_ids.get(idx).cloned() {
                cx.widget_action(uid, OnboardingAction::SelectEffort(id));
            }
        }
        if let Some(idx) = self.view.drop_down(cx, ids!(ob_permissions)).selected(&actions) {
            cx.widget_action(uid, OnboardingAction::SelectYolo(idx == 1));
        }
        if let Some(idx) = self.view.drop_down(cx, ids!(ob_policy)).selected(&actions) {
            let policy = match idx {
                1 => AgentPolicy::AutoApplyWithUndo,
                2 => AgentPolicy::ReadOnlyAdvisor,
                3 => AgentPolicy::FullAccess,
                _ => AgentPolicy::PreviewFirst,
            };
            cx.widget_action(uid, OnboardingAction::SelectPolicy(policy));
        }
        if self.view.button(cx, ids!(btn_connect)).clicked(&actions) {
            cx.widget_action(uid, OnboardingAction::ConnectLocal);
        }
        if self.view.button(cx, ids!(btn_check)).clicked(&actions) {
            cx.widget_action(uid, OnboardingAction::CheckLocal);
        }
        if self.view.button(cx, ids!(btn_refresh_models)).clicked(&actions) {
            cx.widget_action(uid, OnboardingAction::RefreshModels);
        }
        if self.view.button(cx, ids!(btn_adv_toggle)).clicked(&actions) {
            cx.widget_action(uid, OnboardingAction::ToggleAdvanced);
        }
        if self.view.button(cx, ids!(btn_disconnect)).clicked(&actions) {
            cx.widget_action(uid, OnboardingAction::DisconnectLocal);
        }
        if let Some(ws) = self.view.text_input(cx, ids!(ob_workspace)).changed(&actions) {
            cx.widget_action(uid, OnboardingAction::WorkspaceChanged(ws));
        }
        if self.view.button(cx, ids!(btn_cancel)).clicked(&actions) {
            cx.widget_action(uid, OnboardingAction::Cancel);
        }
        if self.view.button(cx, ids!(btn_save)).clicked(&actions) {
            cx.widget_action(uid, OnboardingAction::Save);
        }
        cx.extend_actions(actions);
    }

    fn draw_walk(&mut self, cx: &mut Cx2d, scope: &mut Scope, walk: Walk) -> DrawStep {
        let light = frame::light_mode();
        let rev = frame::theme_revision();
        if self.applied_theme_rev != rev {
            self.applied_theme_rev = rev;
            script_apply_eval!(cx, self.view, {draw_bg +: {light: #(light)}});
            frame::apply_light_in(
                cx,
                &mut self.view,
                &[
                    (ids!(ob_subbar), frame::Themed::Bg),
                    (ids!(ob_mode_pill), frame::Themed::Bg),
                    (ids!(ob_mode_pill.chip_text), frame::Themed::Text),
                    (ids!(ob_status_pill), frame::Themed::Bg),
                    (ids!(ob_status_pill.chip_text), frame::Themed::Text),
                    (ids!(btn_back_ws), frame::Themed::Both),
                    (ids!(ob_banner), frame::Themed::Bg),
                    (ids!(banner_title), frame::Themed::Text),
                    (ids!(banner_sub), frame::Themed::Text),
                    (ids!(banner_chip), frame::Themed::Bg),
                    (ids!(banner_chip.chip_text), frame::Themed::Text),
                    (ids!(card_runtime), frame::Themed::Bg),
                    (ids!(rt_card_title), frame::Themed::Text),
                    (ids!(rt_card_hint), frame::Themed::Text),
                    (ids!(rt_lbl), frame::Themed::Text),
                    (ids!(ob_runtime), frame::Themed::Bg),
                    (ids!(account_box), frame::Themed::Bg),
                    (ids!(account_status), frame::Themed::Text),
                    (ids!(account_sub), frame::Themed::Text),
                    (ids!(btn_connect), frame::Themed::Both),
                    (ids!(btn_check), frame::Themed::Both),
                    (ids!(card_policy), frame::Themed::Bg),
                    (ids!(pol_card_title), frame::Themed::Text),
                    (ids!(btn_refresh_models), frame::Themed::Both),
                    (ids!(model_lbl), frame::Themed::Text),
                    (ids!(effort_lbl), frame::Themed::Text),
                    (ids!(policy_lbl), frame::Themed::Text),
                    (ids!(permissions_lbl), frame::Themed::Text),
                    (ids!(ob_permissions), frame::Themed::Bg),
                    (ids!(policy_warning), frame::Themed::Text),
                    (ids!(ob_model), frame::Themed::Bg),
                    (ids!(ob_effort), frame::Themed::Bg),
                    (ids!(ob_policy), frame::Themed::Bg),
                    (ids!(btn_adv_toggle), frame::Themed::Both),
                    (ids!(adv_box), frame::Themed::Bg),
                    (ids!(adv_conn_title), frame::Themed::Text),
                    (ids!(adv_conn_sub), frame::Themed::Text),
                    (ids!(btn_disconnect), frame::Themed::Both),
                    (ids!(adv_ws_lbl), frame::Themed::Text),
                    (ids!(adv_tr_lbl), frame::Themed::Text),
                    (ids!(adv_br_lbl), frame::Themed::Text),
                    (ids!(adv_transport), frame::Themed::Bg),
                    (ids!(adv_transport.val), frame::Themed::Text),
                    (ids!(adv_bridge), frame::Themed::Bg),
                    (ids!(adv_bridge.val), frame::Themed::Text),
                    (ids!(ob_footer), frame::Themed::Bg),
                    (ids!(footer_hint), frame::Themed::Text),
                    (ids!(btn_cancel), frame::Themed::Both),
                    (ids!(btn_save), frame::Themed::Both),
                ],
                light,
            );
        }
        self.view.draw_walk(cx, scope, walk)
    }
}

pub fn runtime_models(runtime: RuntimeKind, probes: &[ProviderProbe]) -> Vec<(String, String)> {
    if let Some(probe) = probes.iter().find(|p| p.runtime == runtime) {
        if !probe.live_models.is_empty() {
            return probe.live_models.clone();
        }
    }
    match runtime {
        RuntimeKind::Codex => vec![
            ("gpt-5.4".into(), "gpt-5.4 (Default)".into()),
            ("gpt-5.3-codex".into(), "gpt-5.3-codex (Code & Tooling)".into()),
            ("gpt-5.4-mini".into(), "gpt-5.4-mini (Fast layout turns)".into()),
        ],
        RuntimeKind::ClaudeCode => vec![
            ("claude-sonnet-4-6".into(), "claude-sonnet-4-6 (Default)".into()),
            ("claude-opus-4-6".into(), "claude-opus-4-6 (Deep reasoning)".into()),
            ("claude-haiku-4-5".into(), "claude-haiku-4-5 (Low latency)".into()),
        ],
        RuntimeKind::Octos => {
            let discovered = probes
                .iter()
                .find(|p| p.runtime == RuntimeKind::Octos)
                .map(|p| p.discovered_profiles.clone())
                .unwrap_or_default();
            if discovered.is_empty() {
                vec![
                    ("default".into(), "Profile: default (DeepSeek V3)".into()),
                    ("work".into(), "Profile: work (Claude Sonnet)".into()),
                ]
            } else {
                discovered
                    .into_iter()
                    .map(|p| (p.clone(), format!("Profile: {p}")))
                    .collect()
            }
        }
    }
}

pub fn runtime_efforts(runtime: RuntimeKind) -> Vec<(String, String)> {
    match runtime {
        RuntimeKind::Codex => vec![
            ("low".into(), "Low".into()),
            ("medium".into(), "Medium (default)".into()),
            ("high".into(), "High".into()),
            ("xhigh".into(), "Xhigh".into()),
        ],
        RuntimeKind::ClaudeCode => vec![
            ("low".into(), "Low".into()),
            ("medium".into(), "Medium (default)".into()),
            ("high".into(), "High".into()),
        ],
        RuntimeKind::Octos => vec![
            ("medium".into(), "Medium (default)".into()),
            ("high".into(), "High".into()),
        ],
    }
}

/// What Full access lets the agent do, said before the operator saves it.
pub fn full_access_warning(runtime: RuntimeKind) -> &'static str {
    match runtime {
        RuntimeKind::Codex => "⚠ Full access: the agent changes scenes and tasks and starts simulations without asking, with no limit on runs. Codex also runs without its sandbox: it can run any command, change any file your account can change, and use the network. Hardware and release sign-off still ask you. Nothing changes until you save.",
        _ => "⚠ Full access: the agent changes scenes and tasks and starts simulations without asking, with no limit on runs. Only Codex is started without its sandbox; this runtime keeps its own. Hardware and release sign-off still ask you. Nothing changes until you save.",
    }
}

impl AgentOnboardingPaneRef {
    pub fn action(&self, actions: &Actions) -> OnboardingAction {
        if let Some(item) = actions.find_widget_action(self.widget_uid()) {
            item.cast()
        } else {
            OnboardingAction::None
        }
    }

    pub fn sync_profile(
        &self,
        cx: &mut Cx,
        profile: &LocalAgentProfile,
        probes: &[ProviderProbe],
        advanced_open: bool,
        can_save: bool,
    ) {
        let Some(mut inner) = self.borrow_mut() else {
            return;
        };
        inner.view.set_visible(cx, true);
        let light = frame::light_mode();
        let connected = profile.connected;
        let conn_f = if connected { 1.0 } else { 0.0 };
        let tone_f = if connected { 1.0 } else { 0.0 };

        let probe = probes.iter().find(|p| p.runtime == profile.runtime);
        let version = probe
            .and_then(|p| p.version.as_deref())
            .unwrap_or("CLI");

        // Header status pill
        let mut status_pill = inner.view.widget(cx, ids!(ob_status_pill));
        script_apply_eval!(cx, status_pill, {draw_bg +: {light: #(light), tone: #(tone_f)}});
        let mut status_txt = inner.view.widget(cx, ids!(ob_status_pill.chip_text));
        script_apply_eval!(cx, status_txt, {draw_text +: {light: #(light), tone: #(tone_f)}});
        let status_label = if connected {
            format!("✓ {} · {}", profile.runtime.display_name(), profile.model_or_profile)
        } else {
            format!("○ {}", i18n::tr("Offline · No agent connected"))
        };
        inner.view.label(cx, ids!(ob_status_pill.chip_text)).set_text(cx, &status_label);

        // Banner chip
        let mut banner_chip = inner.view.widget(cx, ids!(banner_chip));
        script_apply_eval!(cx, banner_chip, {draw_bg +: {light: #(light), tone: #(tone_f)}});
        let mut banner_txt = inner.view.widget(cx, ids!(banner_chip.chip_text));
        script_apply_eval!(cx, banner_txt, {draw_text +: {light: #(light), tone: #(tone_f)}});
        inner.view.label(cx, ids!(banner_chip.chip_text)).set_text(
            cx,
            &if connected {
                format!("✓ {}", i18n::tr("Local account connected"))
            } else {
                format!("○ {}", i18n::tr("Optional · Studio works offline"))
            },
        );

        // Runtime dropdown
        let cur_lang = i18n::language();
        let lang_changed = inner.applied_lang != Some(cur_lang);
        let statuses = RuntimeKind::ALL.map(|rt| {
            probes
                .iter()
                .find(|p| p.runtime == rt && p.installed)
                .map(|p| p.auth_verified)
        });
        let rt_drop = inner.view.drop_down(cx, ids!(ob_runtime));
        if inner.runtime_statuses != Some(statuses) || lang_changed {
            let labels = RuntimeKind::ALL
                .into_iter()
                .zip(statuses)
                .map(|(rt, status)| {
                    let status = match status {
                        Some(true) if rt == RuntimeKind::Octos => "Local profile ready",
                        Some(true) => "Local account ready",
                        Some(false) => "Detected locally",
                        None => "Not detected",
                    };
                    format!("{} · {}", rt.display_name(), i18n::tr(status))
                })
                .collect();
            rt_drop.set_labels(cx, labels);
            inner.runtime_statuses = Some(statuses);
        }
        let rt_idx = match profile.runtime {
            RuntimeKind::Codex => 0,
            RuntimeKind::ClaudeCode => 1,
            RuntimeKind::Octos => 2,
        };
        if rt_drop.selected_item() != rt_idx {
            rt_drop.set_selected_item(cx, rt_idx);
        }

        // Account status box
        let mut acc_box = inner.view.widget(cx, ids!(account_box));
        script_apply_eval!(cx, acc_box, {draw_bg +: {light: #(light), connected: #(conn_f)}});
        let mut acc_st = inner.view.widget(cx, ids!(account_status));
        script_apply_eval!(cx, acc_st, {draw_text +: {light: #(light), connected: #(conn_f)}});
        let clean_ver = version
            .trim_start_matches("codex-cli ")
            .trim_start_matches("codex ")
            .trim_start_matches("claude ")
            .trim_start_matches("octos ");
        let auth_verified = probe.is_some_and(|p| p.auth_verified);
        let acct_label = probe.and_then(|p| p.account_label.as_deref());
        let status_line = if connected && auth_verified {
            match acct_label {
                Some(acct) => format!(
                    "✓ {} {} · {}",
                    profile.runtime.display_name(),
                    clean_ver,
                    acct
                ),
                None => format!(
                    "✓ {} CLI {} · {}",
                    profile.runtime.display_name(),
                    clean_ver,
                    i18n::tr("Signed in locally")
                ),
            }
        } else if connected {
            format!(
                "✓ {} CLI {} · {}",
                profile.runtime.display_name(),
                clean_ver,
                i18n::tr("Verifying local account via native bridge…")
            )
        } else if auth_verified {
            match acct_label {
                Some(acct) => format!(
                    "✓ {} {} · {} ({})",
                    profile.runtime.display_name(),
                    clean_ver,
                    acct,
                    i18n::tr("Ready to connect")
                ),
                None => format!(
                    "✓ {} CLI {} · {}",
                    profile.runtime.display_name(),
                    clean_ver,
                    i18n::tr("Account verified · Ready to connect")
                ),
            }
        } else if probe.is_some_and(|p| p.installed) {
            format!(
                "{} CLI {} · {}",
                profile.runtime.display_name(),
                clean_ver,
                i18n::tr("Sign-in not verified yet")
            )
        } else {
            format!(
                "{} · {}",
                profile.runtime.display_name(),
                i18n::tr("CLI not found locally")
            )
        };
        let checking = probe.is_some_and(|p| p.installed && p.auth_detail.is_none());
        let sub_line = if checking {
            i18n::tr("Checking your existing local account…")
        } else if let Some(detail) = probe.and_then(|p| p.auth_detail.as_deref()) {
            let cleaned = detail.replace('`', "");
            i18n::tr(&cleaned)
        } else if connected {
            i18n::tr("Connected via native stdio bridge (no MCP required). Ready across Robot, Scene, Task, Run, Evidence, and the AISLE loop.")
        } else {
            match profile.runtime {
                RuntimeKind::Codex => i18n::tr("Sign in on OpenAI's page (codex login), then click Check local account."),
                RuntimeKind::ClaudeCode => i18n::tr("Sign in via Claude Code (claude auth login), then click Check local account."),
                RuntimeKind::Octos => i18n::tr("Configure a local Octos profile (octos init), then click Check local account."),
            }
        };
        inner.view.label(cx, ids!(account_status)).set_text(cx, &status_line);
        inner.view.label(cx, ids!(account_sub)).set_text(cx, &sub_line);
        let connect_btn_lbl = if checking {
            i18n::tr("Checking local account…")
        } else if auth_verified {
            i18n::tr("Connect verified account")
        } else {
            i18n::tr("Sign in on provider's page")
        };
        inner.view.button(cx, ids!(btn_connect)).set_text(cx, &connect_btn_lbl);
        frame::set_button_enabled(
            cx,
            &inner.view.widget(cx, ids!(btn_connect)),
            !checking && probe.is_some_and(|p| p.installed),
        );
        inner.view.widget(cx, ids!(btn_connect)).set_visible(cx, !connected);

        if lang_changed {
            inner.applied_lang = Some(cur_lang);
            inner.view.drop_down(cx, ids!(ob_permissions)).set_labels(cx, vec![
                i18n::tr("Standard"), i18n::tr("YOLO · Bypass permissions"),
            ]);
            let pol_labels = vec![
                i18n::tr("Preview draft edits first · Ask operator on hardware/release (Recommended)"),
                i18n::tr("Auto-apply draft edits (+1-click Undo) · Ask operator on hardware/release"),
                i18n::tr("Read-only advisor (inspect & diagnose only)"),
                i18n::tr("Full access · no confirmations, no simulation limit · Ask operator on hardware/release"),
            ];
            inner.view.drop_down(cx, ids!(ob_policy)).set_labels(cx, pol_labels);
        }

        // Models dropdown
        let models = runtime_models(profile.runtime, probes);
        let ids_vec: Vec<String> = models.iter().map(|(id, _)| id.clone()).collect();
        if inner.model_ids != ids_vec || lang_changed {
            inner.model_ids = ids_vec;
            let labels: Vec<String> = models
                .iter()
                .map(|(_, lbl)| {
                    if cur_lang == i18n::Language::Chinese {
                        lbl.replace("(Default)", "（默认）").replace("(default)", "（默认）")
                    } else {
                        lbl.clone()
                    }
                })
                .collect();
            inner.view.drop_down(cx, ids!(ob_model)).set_labels(cx, labels);
        }
        let m_idx = inner
            .model_ids
            .iter()
            .position(|id| id == &profile.model_or_profile)
            .unwrap_or(0);
        let m_drop = inner.view.drop_down(cx, ids!(ob_model));
        if m_drop.selected_item() != m_idx {
            m_drop.set_selected_item(cx, m_idx);
        }
        m_drop.set_disabled(cx, !connected);

        // Effort dropdown
        let efforts = runtime_efforts(profile.runtime);
        let eff_ids: Vec<String> = efforts.iter().map(|(id, _)| id.clone()).collect();
        if inner.effort_ids != eff_ids || lang_changed {
            inner.effort_ids = eff_ids;
            let labels: Vec<String> = efforts.iter().map(|(_, lbl)| i18n::tr(lbl)).collect();
            inner.view.drop_down(cx, ids!(ob_effort)).set_labels(cx, labels);
        }
        let e_idx = inner
            .effort_ids
            .iter()
            .position(|id| id == &profile.reasoning_effort)
            .unwrap_or(0);
        let e_drop = inner.view.drop_down(cx, ids!(ob_effort));
        if e_drop.selected_item() != e_idx {
            e_drop.set_selected_item(cx, e_idx);
        }
        e_drop.set_disabled(cx, !connected);

        let permissions = inner.view.drop_down(cx, ids!(ob_permissions));
        let selected = usize::from(profile.yolo_runtimes.contains(&profile.runtime));
        if permissions.selected_item() != selected {
            permissions.set_selected_item(cx, selected);
        }

        // Policy dropdown
        let p_idx = match profile.policy {
            AgentPolicy::PreviewFirst => 0,
            AgentPolicy::AutoApplyWithUndo => 1,
            AgentPolicy::ReadOnlyAdvisor => 2,
            AgentPolicy::FullAccess => 3,
        };
        let p_drop = inner.view.drop_down(cx, ids!(ob_policy));
        if p_drop.selected_item() != p_idx {
            p_drop.set_selected_item(cx, p_idx);
        }
        let full_access = profile.policy == AgentPolicy::FullAccess;
        inner.view.widget(cx, ids!(policy_warning)).set_visible(cx, full_access);
        if full_access {
            inner.view.label(cx, ids!(policy_warning)).set_text(
                cx,
                &i18n::tr(full_access_warning(profile.runtime)),
            );
        }
        // Next to Save, where it cannot be scrolled out of sight.
        inner.view.label(cx, ids!(footer_hint)).set_text(
            cx,
            &i18n::tr(if full_access {
                "⚠ Full access will be in force as soon as you save."
            } else {
                "Saved profile is used automatically in the Studio Agent panel."
            }),
        );
        // The workspace field shows the profile on the page; while the operator types, the two
        // are the same text, so this only acts when the page opens on another profile.
        let workspace = profile.custom_workspace.as_deref().unwrap_or("");
        let ws_input = inner.view.text_input(cx, ids!(ob_workspace));
        if ws_input.text().trim() != workspace.trim() {
            ws_input.set_text(cx, workspace);
        }

        // Advanced settings disclosure
        inner.view.button(cx, ids!(btn_adv_toggle)).set_text(
            cx,
            if advanced_open {
                "▾ Advanced settings"
            } else {
                "▸ Advanced settings"
            },
        );
        inner.view.widget(cx, ids!(adv_box)).set_visible(cx, advanced_open);
        inner.view.button(cx, ids!(btn_disconnect)).set_enabled(cx, connected);
        let transport_str = profile.runtime.transport_summary();
        inner.view.label(cx, ids!(adv_transport.val)).set_text(cx, transport_str);
        inner.view.label(cx, ids!(adv_bridge.val)).set_text(
            cx,
            &i18n::tr("Native Rust stdio bridge (no MCP required · zero credentials stored)"),
        );
        // Save is offered for a connected account, and for a policy, runtime-permission or
        // workspace change, which need no account (the policy also governs external tool clients).
        frame::set_button_enabled(cx, &inner.view.widget(cx, ids!(btn_save)), can_save);
    }

    pub fn force_theme_refresh(&self, cx: &mut Cx) {
        if let Some(mut inner) = self.borrow_mut() {
            inner.applied_theme_rev = 0;
            inner.view.redraw(cx);
        }
    }
}
