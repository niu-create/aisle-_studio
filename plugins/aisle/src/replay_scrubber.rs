//! Shared replay cursor and transport scrubber used across Run evidence and Experiment trials.
use dorobot_studio_core::ui::frame;
use dorobot_studio_plugin::*;
use std::time::Instant;

/// Pure playback and frame/sample scrubbing state machine shared by all Evidence replay surfaces.
#[derive(Clone, Debug, Default)]
pub struct ReplayCursor {
    pub len: usize,
    pub index: usize,
    pub playing_since: Option<Instant>,
}

impl ReplayCursor {
    pub fn reset(&mut self, len: usize) {
        self.len = len;
        self.index = 0;
        self.playing_since = None;
    }

    pub fn set_len(&mut self, len: usize) {
        self.len = len;
        if len == 0 {
            self.index = 0;
            self.playing_since = None;
        } else {
            self.index = self.index.min(len - 1);
            if len <= 1 {
                self.playing_since = None;
            }
        }
    }

    pub fn is_playing(&self) -> bool {
        self.playing_since.is_some()
    }

    pub fn normalized(&self) -> f64 {
        if self.len <= 1 {
            0.0
        } else {
            self.index as f64 / (self.len - 1) as f64
        }
    }

    pub fn seek_norm(&mut self, value: f64) -> usize {
        if self.len == 0 {
            self.index = 0;
            return 0;
        }
        let clamped = value.clamp(0.0, 1.0);
        self.index = (clamped * (self.len - 1) as f64).round() as usize;
        self.index
    }

    pub fn seek_index(&mut self, index: usize) -> usize {
        self.index = if self.len == 0 {
            0
        } else {
            index.min(self.len - 1)
        };
        self.index
    }

    pub fn step_back(&mut self) -> usize {
        self.playing_since = None;
        self.index = self.index.saturating_sub(1);
        self.index
    }

    pub fn step_forward(&mut self) -> usize {
        self.playing_since = None;
        if self.len > 0 {
            self.index = (self.index + 1).min(self.len - 1);
        }
        self.index
    }

    pub fn toggle_play(&mut self, now: Instant) -> bool {
        if self.len == 0 {
            self.playing_since = None;
            return false;
        }
        if self.playing_since.is_some() {
            self.playing_since = None;
            false
        } else {
            if self.index + 1 >= self.len {
                self.index = 0;
            }
            self.playing_since = Some(now);
            true
        }
    }

    pub fn pause(&mut self) {
        self.playing_since = None;
    }

    /// Advance the playhead according to elapsed wall time. Returns `true` when the cursor
    /// index or playing state changed.
    pub fn advance(&mut self, now: Instant, interval_ms: u64) -> bool {
        let Some(since) = self.playing_since else {
            return false;
        };
        let step_ms = interval_ms.max(1) as u128;
        let elapsed_steps = now.saturating_duration_since(since).as_millis() / step_ms;
        if elapsed_steps == 0 {
            return false;
        }
        if self.len == 0 {
            self.playing_since = None;
            return true;
        }
        let next = self.index.saturating_add(elapsed_steps as usize);
        if next + 1 >= self.len {
            self.index = self.len - 1;
            self.playing_since = None;
        } else {
            self.index = next;
            // Keep the part of a step that has already elapsed. Restarting the clock at `now`
            // dropped it on every redraw, so playback ran slower than `interval_ms` says, by
            // more the shorter the step is.
            let consumed = (elapsed_steps * step_ms).min(u128::from(u64::MAX)) as u64;
            self.playing_since = Some(since + std::time::Duration::from_millis(consumed));
        }
        true
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub enum ReplayScrubberAction {
    #[default]
    None,
    Seek(f64),
    TogglePlay,
    StepBack,
    StepForward,
}

script_mod! {
    use mod.prelude.widgets.*
    use mod.widgets.*
    mod.widgets.ReplayScrubberBase = #(ReplayScrubber::register_widget(vm))
    mod.widgets.ReplayScrubber = set_type_default() do mod.widgets.ReplayScrubberBase {
        width: Fill height: Fit flow: Down spacing: 6
        scrub := Slider {
            width: Fill height: 30 min: 0 max: 1
            text_input +: { visible: false }
            draw_bg +: {
                color: #(if frame::light_mode() > 0.5 { vec4(0.847, 0.882, 0.922, 1.0) } else { vec4(0.204, 0.220, 0.259, 1.0) })
                color_hover: #(if frame::light_mode() > 0.5 { vec4(0.800, 0.847, 0.902, 1.0) } else { vec4(0.247, 0.267, 0.314, 1.0) })
                color_focus: #(if frame::light_mode() > 0.5 { vec4(0.800, 0.847, 0.902, 1.0) } else { vec4(0.247, 0.267, 0.314, 1.0) })
                color_drag: #(if frame::light_mode() > 0.5 { vec4(0.761, 0.820, 0.886, 1.0) } else { vec4(0.278, 0.302, 0.357, 1.0) })
                val_color: #(if frame::light_mode() > 0.5 { vec4(0.0, 0.478, 1.0, 1.0) } else { vec4(0.039, 0.518, 1.0, 1.0) })
                val_color_hover: #(if frame::light_mode() > 0.5 { vec4(0.0, 0.400, 0.850, 1.0) } else { vec4(0.250, 0.620, 1.0, 1.0) })
                val_color_focus: #(if frame::light_mode() > 0.5 { vec4(0.0, 0.478, 1.0, 1.0) } else { vec4(0.039, 0.518, 1.0, 1.0) })
                val_color_drag: #(if frame::light_mode() > 0.5 { vec4(0.0, 0.400, 0.850, 1.0) } else { vec4(0.250, 0.620, 1.0, 1.0) })
                handle_color: #(if frame::light_mode() > 0.5 { vec4(0.0, 0.478, 1.0, 1.0) } else { vec4(0.392, 0.710, 1.0, 1.0) })
                handle_color_hover: #(if frame::light_mode() > 0.5 { vec4(0.0, 0.360, 0.800, 1.0) } else { vec4(0.550, 0.800, 1.0, 1.0) })
                handle_color_focus: #(if frame::light_mode() > 0.5 { vec4(0.0, 0.478, 1.0, 1.0) } else { vec4(0.392, 0.710, 1.0, 1.0) })
                handle_color_drag: #(if frame::light_mode() > 0.5 { vec4(0.0, 0.360, 0.800, 1.0) } else { vec4(0.550, 0.800, 1.0, 1.0) })
                border_color: #(if frame::light_mode() > 0.5 { vec4(0.796, 0.835, 0.882, 1.0) } else { vec4(0.243, 0.259, 0.294, 1.0) })
                border_color_2: #(if frame::light_mode() > 0.5 { vec4(0.796, 0.835, 0.882, 1.0) } else { vec4(0.243, 0.259, 0.294, 1.0) })
            }
        }
        View { width: Fill height: Fit flow: Right spacing: 6 align: Align { y: 0.5 }
            play := mod.widgets.ux.ToolButton { text: "Play" }
            back := mod.widgets.ux.ToolButton { text: "Previous" }
            forward := mod.widgets.ux.ToolButton { text: "Next" }
            clock := Label { width: Fill height: Fit max_lines: 1 text_overflow: Ellipsis }
        }
    }
}

#[derive(Script, ScriptHook, Widget)]
pub struct ReplayScrubber {
    #[deref]
    view: View,
}

impl Widget for ReplayScrubber {
    fn handle_event(&mut self, cx: &mut Cx, event: &Event, scope: &mut Scope) {
        if !self.view.visible {
            return;
        }
        let uid = self.widget_uid();
        let actions = cx.capture_actions(|cx| self.view.handle_event(cx, event, scope));
        if let Some(value) = self.view.slider(cx, ids!(scrub)).slided(&actions) {
            cx.widget_action(uid, ReplayScrubberAction::Seek(value));
        }
        if self.view.button(cx, ids!(play)).clicked(&actions) {
            cx.widget_action(uid, ReplayScrubberAction::TogglePlay);
        }
        if self.view.button(cx, ids!(back)).clicked(&actions) {
            cx.widget_action(uid, ReplayScrubberAction::StepBack);
        }
        if self.view.button(cx, ids!(forward)).clicked(&actions) {
            cx.widget_action(uid, ReplayScrubberAction::StepForward);
        }
        cx.extend_actions(actions);
    }

    fn draw_walk(&mut self, cx: &mut Cx2d, scope: &mut Scope, walk: Walk) -> DrawStep {
        self.view.draw_walk(cx, scope, walk)
    }
}

impl ReplayScrubberRef {
    pub fn sync(&self, cx: &mut Cx, cursor: &ReplayCursor, clock_text: &str) {
        let Some(inner) = self.borrow() else {
            return;
        };
        let has_data = cursor.len > 0;
        inner.view.slider(cx, ids!(scrub)).set_value(cx, cursor.normalized());
        inner
            .view
            .button(cx, ids!(play))
            .set_text(cx, if cursor.is_playing() { "Pause" } else { "Play" });
        for id in [ids!(play) as &[LiveId], ids!(back), ids!(forward)] {
            frame::set_button_enabled(cx, &inner.view.widget(cx, id), has_data);
        }
        inner.view.label(cx, ids!(clock)).set_text(cx, clock_text);
    }

    pub fn action(&self, actions: &Actions) -> ReplayScrubberAction {
        if let Some(item) = actions.find_widget_action(self.widget_uid()) {
            item.cast()
        } else {
            ReplayScrubberAction::None
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    #[test]
    fn scrubber_seeks_steps_and_normalizes_bounds() {
        let mut c = ReplayCursor::default();
        c.reset(11);
        assert_eq!(c.index, 0);
        assert_eq!(c.normalized(), 0.0);

        assert_eq!(c.seek_norm(0.5), 5);
        assert!((c.normalized() - 0.5).abs() < 1e-9);

        assert_eq!(c.step_forward(), 6);
        assert_eq!(c.step_back(), 5);

        assert_eq!(c.seek_norm(2.0), 10);
        assert_eq!(c.step_forward(), 10);
        assert_eq!(c.seek_norm(-1.0), 0);
        assert_eq!(c.step_back(), 0);
    }

    #[test]
    fn playback_advances_and_stops_at_end_then_restarts() {
        let t0 = Instant::now();
        let mut c = ReplayCursor::default();
        c.reset(4);

        assert!(c.toggle_play(t0));
        assert!(c.is_playing());
        assert!(!c.advance(t0 + Duration::from_millis(50), 100));
        assert_eq!(c.index, 0);

        assert!(c.advance(t0 + Duration::from_millis(250), 100));
        assert_eq!(c.index, 2);
        assert!(c.is_playing());

        assert!(c.advance(t0 + Duration::from_millis(500), 100));
        assert_eq!(c.index, 3);
        assert!(!c.is_playing());

        // Playing again from the final frame restarts at index 0.
        assert!(c.toggle_play(t0 + Duration::from_millis(600)));
        assert_eq!(c.index, 0);
        assert!(c.is_playing());
    }

    #[test]
    fn playback_keeps_time_when_redraws_do_not_line_up_with_steps() {
        // 25 steps of 50 ms, polled every 16 ms like a 60 Hz redraw: 1.2 s of content must take
        // 1.2 s, not 1.2 s plus the part of a step lost at each poll.
        let t0 = Instant::now();
        let mut c = ReplayCursor::default();
        c.reset(25);
        assert!(c.toggle_play(t0));
        let mut finished_at = None;
        for tick in 1..=200u64 {
            let now = t0 + Duration::from_millis(tick * 16);
            c.advance(now, 50);
            if !c.is_playing() {
                finished_at = Some(tick * 16);
                break;
            }
            assert_eq!(c.index as u64, tick * 16 / 50);
        }
        assert_eq!(c.index, 24);
        assert_eq!(finished_at, Some(1200));
    }
}
