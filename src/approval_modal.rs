//! Host-owned Operator Approval Modal Sheet (ADR 0003 Rev 4).
//!
//! Safety-critical hardware & release-boundary actions always pass through this
//! host-owned modal with default-deny semantics and Esc cancellation.
use dorobot_studio_core::{i18n, ui::frame};
use makepad_widgets::*;

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PendingApprovalView {
    pub request_id: String,
    pub action: String,
    pub target: String,
    pub risk_scope: String,
    pub reversible: String,
    pub origin_label: String,
    pub payload_json: String,
    pub remaining_secs: u64,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub enum ApprovalModalAction {
    #[default]
    None,
    Deny,
    ApproveOnce,
}

script_mod! {
    use mod.prelude.widgets.*
    use mod.widgets.*

    mod.widgets.ApprovalModalBase = #(ApprovalModal::register_widget(vm))

    let ImpactKey = Label{
        width: 104 max_lines: 1 text: ""
        draw_text +: {
            light: instance(0.0)
            text_style: mod.widgets.ux.FONT_MEDIUM{font_size: 11.0}
            get_color: fn() { return mix(#x767E8E, #x7E8694, self.light) }
        }
    }

    let ImpactVal = Label{
        width: Fill max_lines: 3 text: ""
        draw_text +: {
            light: instance(0.0)
            text_style: mod.widgets.ux.FONT_MEDIUM{font_size: 12.0}
            get_color: fn() { return mix(#xEEF0F4, #x1C1E23, self.light) }
        }
    }

    mod.widgets.ApprovalModal = set_type_default() do mod.widgets.ApprovalModalBase{
        visible: false
        width: Fill height: Fill
        align: Align{x: 0.5 y: 0.5}
        padding: 20
        show_bg: true
        draw_bg +: {
            pixel: fn() { return #x0A0C10B8 }
        }

        sheet := View{
            width: 560 height: Fit flow: Down spacing: 0
            show_bg: true
            draw_bg +: {
                light: instance(0.0)
                pixel: fn() {
                    let sdf = Sdf2d.viewport(self.pos * self.rect_size)
                    sdf.box(0.5, 0.5, self.rect_size.x - 1.0, self.rect_size.y - 1.0, 12.0)
                    sdf.fill_keep(mix(#x22242A, #xFFFFFF, self.light))
                    sdf.stroke(mix(#xB87314, #xD98B1E, self.light), 1.3)
                    return sdf.result
                }
            }

            sheet_head := View{
                width: Fill height: Fit flow: Right align: Align{y: 0.5} spacing: 10
                padding: Inset{left: 18 right: 18 top: 14 bottom: 14}
                show_bg: true
                draw_bg +: {
                    light: instance(0.0)
                    pixel: fn() {
                        let sdf = Sdf2d.viewport(self.pos * self.rect_size)
                        sdf.box(1.0, 1.0, self.rect_size.x - 2.0, self.rect_size.y, 11.0)
                        sdf.fill(mix(#x332512, #xFEF3E0, self.light))
                        sdf.rect(1.0, self.rect_size.y - 1.0, self.rect_size.x - 2.0, 1.0)
                        sdf.fill(mix(#x6E4916, #xECC282, self.light))
                        return sdf.result
                    }
                }
                head_title := Label{
                    width: Fill max_lines: 1 text: "⚠ Operator Approval Required"
                    draw_text +: {
                        light: instance(0.0)
                        text_style: mod.widgets.ux.FONT_BOLD{font_size: 13.0}
                        get_color: fn() { return mix(#xFF9F0A, #xB25E00, self.light) }
                    }
                }
                timeout_chip := mod.widgets.ux.MockupChip{
                    draw_bg +: {tone: 3.0}
                    chip_text +: {text: "Default deny · 09:58" draw_text +: {tone: 3.0}}
                }
            }

            sheet_body := View{
                width: Fill height: Fit flow: Down spacing: 11
                padding: Inset{left: 18 right: 18 top: 16 bottom: 16}

                desc := Label{
                    width: Fill max_lines: 3
                    text: "The agent requested a hardware or release-boundary action. Only you can authorize it."
                    draw_text +: {
                        light: instance(0.0)
                        text_style: mod.widgets.ux.FONT_REGULAR{font_size: 12.0}
                        get_color: fn() { return mix(#xAEB5C2, #x4B525E, self.light) }
                    }
                }

                impact_card := View{
                    width: Fill height: Fit flow: Down spacing: 8
                    padding: Inset{left: 13 right: 13 top: 11 bottom: 11}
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
                    View{width: Fill height: Fit flow: Right spacing: 10 imp_k1 := ImpactKey{text: "Action"} imp_action := ImpactVal{}}
                    View{width: Fill height: Fit flow: Right spacing: 10 imp_k2 := ImpactKey{text: "Target"} imp_target := ImpactVal{}}
                    View{width: Fill height: Fit flow: Right spacing: 10 imp_k3 := ImpactKey{text: "Risk & Scope"} imp_risk := ImpactVal{}}
                    View{width: Fill height: Fit flow: Right spacing: 10 imp_k4 := ImpactKey{text: "Reversible"} imp_rev := ImpactVal{}}
                }

                tech_wrap := View{
                    width: Fill height: Fit flow: Down spacing: 0
                    show_bg: true
                    draw_bg +: {
                        light: instance(0.0)
                        pixel: fn() {
                            let sdf = Sdf2d.viewport(self.pos * self.rect_size)
                            sdf.box(0.5, 0.5, self.rect_size.x - 1.0, self.rect_size.y - 1.0, 7.0)
                            sdf.fill_keep(mix(#x1B1D22, #xFFFFFF, self.light))
                            sdf.stroke(mix(#x30343D, #xD9DDE5, self.light), 1.0)
                            return sdf.result
                        }
                    }
                    View{
                        width: Fill height: Fit flow: Right align: Align{y: 0.5}
                        padding: Inset{left: 10 right: 10 top: 4 bottom: 4}
                        btn_tech := mod.widgets.ux.QuietButton{
                            width: Fit height: 24 min_height: 24
                            padding: Inset{left: 2 right: 6 top: 0 bottom: 0}
                            text: "▸ Technical details (JSON)"
                        }
                        View{width: Fill height: 1}
                        host_boundary := Label{
                            width: Fit max_lines: 1 text: "Host-enforced boundary"
                            draw_text +: {
                                light: instance(0.0)
                                text_style: mod.widgets.ux.FONT_REGULAR{font_size: 10.5}
                                get_color: fn() { return mix(#x767E8E, #x7E8694, self.light) }
                            }
                        }
                    }
                    // A fixed, scrolling window on the raw request: however long the arguments
                    // are, Deny and Approve stay on screen.
                    tech_scroll := ScrollYView{
                        visible: false width: Fill height: 132 flow: Down
                        scroll_bars +:{scroll_bar_y +:{bar_size:8.0 bar_side_margin:2.0}}
                        tech_payload := Label{
                            width: Fill
                            padding: Inset{left: 12 right: 12 top: 6 bottom: 10}
                            text: ""
                            draw_text +: {
                                light: instance(0.0)
                                text_style: mod.widgets.ux.FONT_REGULAR{font_size: 11.0}
                                get_color: fn() { return mix(#xD4DAE6, #x232933, self.light) }
                            }
                        }
                    }
                }

                audit_note := Label{
                    width: Fill max_lines: 2
                    text: "Enforced by AISLE Studio host security boundary · Decision recorded in local audit log."
                    draw_text +: {
                        light: instance(0.0)
                        text_style: mod.widgets.ux.FONT_REGULAR{font_size: 10.5}
                        get_color: fn() { return mix(#x767E8E, #x7E8694, self.light) }
                    }
                }
            }

            sheet_foot := View{
                width: Fill height: Fit flow: Right align: Align{y: 0.5} spacing: 8
                padding: Inset{left: 18 right: 18 top: 12 bottom: 12}
                show_bg: true
                draw_bg +: {
                    light: instance(0.0)
                    pixel: fn() {
                        let sdf = Sdf2d.viewport(self.pos * self.rect_size)
                        sdf.box(1.0, 0.0, self.rect_size.x - 2.0, self.rect_size.y - 1.0, 11.0)
                        sdf.fill(mix(#x202227, #xF6F7F9, self.light))
                        sdf.rect(1.0, 0.0, self.rect_size.x - 2.0, 1.0)
                        sdf.fill(mix(#x30343D, #xD9DDE5, self.light))
                        return sdf.result
                    }
                }
                origin_lbl := Label{
                    width: Fill max_lines: 1 text_overflow: Ellipsis text: ""
                    draw_text +: {
                        light: instance(0.0)
                        text_style: mod.widgets.ux.FONT_REGULAR{font_size: 11.0}
                        get_color: fn() { return mix(#x767E8E, #x7E8694, self.light) }
                    }
                }
                btn_deny := mod.widgets.ux.ToolButton{
                    height: 34 min_height: 34
                    padding: Inset{left: 15 right: 15 top: 0 bottom: 0}
                    text: "Deny (Esc)"
                    draw_bg +: {
                        pixel: fn() {
                            let sdf = Sdf2d.viewport(self.pos * self.rect_size)
                            sdf.box(0.5, 0.5, self.rect_size.x - 1.0, self.rect_size.y - 1.0, 6.0)
                            let base = mix(#x2B2E35, #xEEF1F6, self.light)
                            let hov = mix(#x343842, #xE3E7F0, self.light)
                            sdf.fill_keep(mix(base, hov, self.hover))
                            sdf.stroke(mix(#xAEB5C2, #x4B525E, self.light), 1.4)
                            return sdf.result
                        }
                    }
                }
                btn_approve := mod.widgets.ux.ToolButton{
                    height: 34 min_height: 34
                    padding: Inset{left: 14 right: 14 top: 0 bottom: 0}
                    text: "Approve once"
                    draw_bg +: {
                        pixel: fn() {
                            let sdf = Sdf2d.viewport(self.pos * self.rect_size)
                            sdf.box(0.5, 0.5, self.rect_size.x - 1.0, self.rect_size.y - 1.0, 6.0)
                            let base = mix(#x362814, #xFEF3E0, self.light)
                            let hov = mix(#xFF9F0A, #xD97706, self.light)
                            sdf.fill_keep(mix(base, hov, self.hover))
                            sdf.stroke(mix(#xB87314, #xD97706, self.light), 1.1)
                            return sdf.result
                        }
                    }
                    draw_text +: {
                        get_color: fn() {
                            let idle = mix(#xFF9F0A, #xB25E00, self.light)
                            return mix(idle, #x111111, self.hover)
                        }
                    }
                }
            }
        }
    }
}

#[derive(Script, ScriptHook, Widget)]
pub struct ApprovalModal {
    #[deref]
    view: View,
    #[rust]
    tech_open: bool,
    /// The request the sheet shows; a new request always opens with the details folded.
    #[rust]
    shown_request: Option<String>,
    #[rust]
    applied_theme_rev: u64,
}

impl ApprovalModal {
    fn set_tech_open(&mut self, cx: &mut Cx, open: bool) {
        self.tech_open = open;
        self.view.widget(cx, ids!(tech_scroll)).set_visible(cx, open);
        self.view.button(cx, ids!(btn_tech)).set_text(
            cx,
            if open {
                "▾ Technical details (JSON)"
            } else {
                "▸ Technical details (JSON)"
            },
        );
    }
}

impl Widget for ApprovalModal {
    fn handle_event(&mut self, cx: &mut Cx, event: &Event, scope: &mut Scope) {
        if !self.view.visible {
            return;
        }
        let uid = self.widget_uid();
        if matches!(event, Event::KeyDown(k) if k.key_code == KeyCode::Escape) {
            cx.widget_action(uid, ApprovalModalAction::Deny);
            return;
        }
        let actions = cx.capture_actions(|cx| self.view.handle_event(cx, event, scope));
        if self.view.button(cx, ids!(btn_tech)).clicked(&actions) {
            self.set_tech_open(cx, !self.tech_open);
        }
        if self.view.button(cx, ids!(btn_deny)).clicked(&actions) {
            cx.widget_action(uid, ApprovalModalAction::Deny);
        }
        if self.view.button(cx, ids!(btn_approve)).clicked(&actions) {
            cx.widget_action(uid, ApprovalModalAction::ApproveOnce);
        }
        cx.extend_actions(actions);
    }

    fn draw_walk(&mut self, cx: &mut Cx2d, scope: &mut Scope, walk: Walk) -> DrawStep {
        let light = frame::light_mode();
        let rev = frame::theme_revision();
        if self.applied_theme_rev != rev {
            self.applied_theme_rev = rev;
            frame::apply_light_in(
                cx,
                &mut self.view,
                &[
                    (ids!(sheet), frame::Themed::Bg),
                    (ids!(sheet_head), frame::Themed::Bg),
                    (ids!(head_title), frame::Themed::Text),
                    (ids!(timeout_chip), frame::Themed::Bg),
                    (ids!(timeout_chip.chip_text), frame::Themed::Text),
                    (ids!(desc), frame::Themed::Text),
                    (ids!(impact_card), frame::Themed::Bg),
                    (ids!(imp_k1), frame::Themed::Text),
                    (ids!(imp_k2), frame::Themed::Text),
                    (ids!(imp_k3), frame::Themed::Text),
                    (ids!(imp_k4), frame::Themed::Text),
                    (ids!(imp_action), frame::Themed::Text),
                    (ids!(imp_target), frame::Themed::Text),
                    (ids!(imp_risk), frame::Themed::Text),
                    (ids!(imp_rev), frame::Themed::Text),
                    (ids!(tech_wrap), frame::Themed::Bg),
                    (ids!(btn_tech), frame::Themed::Both),
                    (ids!(host_boundary), frame::Themed::Text),
                    (ids!(tech_payload), frame::Themed::Text),
                    (ids!(audit_note), frame::Themed::Text),
                    (ids!(sheet_foot), frame::Themed::Bg),
                    (ids!(origin_lbl), frame::Themed::Text),
                    (ids!(btn_deny), frame::Themed::Both),
                    (ids!(btn_approve), frame::Themed::Both),
                ],
                light,
            );
        }
        self.view.draw_walk(cx, scope, walk)
    }
}

impl ApprovalModalRef {
    pub fn action(&self, actions: &Actions) -> ApprovalModalAction {
        if let Some(item) = actions.find_widget_action(self.widget_uid()) {
            item.cast()
        } else {
            ApprovalModalAction::None
        }
    }

    pub fn sync_pending(&self, cx: &mut Cx, pending: Option<&PendingApprovalView>) {
        let Some(mut inner) = self.borrow_mut() else {
            return;
        };
        inner.view.set_visible(cx, pending.is_some());
        let request = pending.map(|p| p.request_id.clone());
        if inner.shown_request != request {
            inner.shown_request = request;
            inner.set_tech_open(cx, false);
        }
        let Some(p) = pending else {
            return;
        };
        let mins = p.remaining_secs / 60;
        let secs = p.remaining_secs % 60;
        inner.view.label(cx, ids!(timeout_chip.chip_text)).set_text(
            cx,
            &format!("{} · {:02}:{:02}", i18n::tr("Default deny"), mins, secs),
        );
        inner.view.label(cx, ids!(imp_action)).set_text(cx, &p.action);
        inner.view.label(cx, ids!(imp_target)).set_text(cx, &p.target);
        inner.view.label(cx, ids!(imp_risk)).set_text(cx, &p.risk_scope);
        inner.view.label(cx, ids!(imp_rev)).set_text(cx, &p.reversible);
        inner.view.label(cx, ids!(tech_payload)).set_text(cx, &p.payload_json);
        inner.view.label(cx, ids!(origin_lbl)).set_text(
            cx,
            &format!("{}: {}", i18n::tr("Requested by"), p.origin_label),
        );
    }

    pub fn force_theme_refresh(&self, cx: &mut Cx) {
        if let Some(mut inner) = self.borrow_mut() {
            inner.applied_theme_rev = 0;
            inner.view.redraw(cx);
        }
    }
}
