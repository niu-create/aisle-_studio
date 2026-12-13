//! Time Series Plot Widget for observation.state and action visualization

use dorobot_ux::tokens::pal;
use makepad_app_shell::theme::get_global_dark_mode;
use makepad_widgets::*;

script_mod! {
    use mod.prelude.widgets.*
    use mod.widgets.*

    // Drawing primitive for plot lines
    let DrawPlotLine = set_type_default() do #(DrawPlotLine::script_shader(vm)){
        ..mod.draw.DrawQuad
        pixel: fn() {
            return self.color
        }
    }

    // Main time series plot widget
    mod.widgets.TimeSeriesPlotBase = #(TimeSeriesPlot::register_widget(vm))
    mod.widgets.TimeSeriesPlot = set_type_default() do mod.widgets.TimeSeriesPlotBase{
        width: Fill
        height: 150

        flow: Down

        draw_line: DrawPlotLine{}

        // Header with channel toggles
        header := View{
            width: Fill
            height: 28
            padding: Inset{left: 8. right: 8.}
            spacing: 8
            align: Align{y: 0.5}

            show_bg: true
            draw_bg +: {
                dark_mode: instance(0.0)
                pixel: fn() {
                    let light_bg = vec4(0.898, 0.898, 0.918, 1.0)
                    let dark_bg = vec4(0.110, 0.110, 0.118, 1.0)
                    return mix(light_bg, dark_bg, self.dark_mode)
                }
            }

            title := Label{
                width: Fit
                draw_text +: {
                    text_style: mod.widgets.flex.TEXT_PANEL_TITLE{}
                    dark_mode: instance(0.0)
                    get_color: fn() {
                        let light_text = vec4(0.110, 0.110, 0.118, 1.0)
                        let dark_text = vec4(0.898, 0.898, 0.918, 1.0)
                        return mix(light_text, dark_text, self.dark_mode)
                    }
                }
                text: "observation.state"
            }

            View{ width: Fill }  // Spacer
        }

        // Content area: Y-axis on left, plot on right
        content := View{
            width: Fill
            height: Fill
            flow: Right

            // Y-axis labels (left side)
            y_axis := View{
                width: 48
                height: Fill
                flow: Down
                padding: Inset{left: 6. top: 6. bottom: 6.}

                show_bg: true
                draw_bg +: {
                    dark_mode: instance(0.0)
                    pixel: fn() {
                        let light_bg = vec4(0.949, 0.949, 0.969, 1.0)
                        let dark_bg = vec4(0.110, 0.110, 0.118, 1.0)
                        return mix(light_bg, dark_bg, self.dark_mode)
                    }
                }

                max_label := Label{
                    padding: 0
                    draw_text +: {
                        text_style: mod.widgets.flex.TEXT_SMALL{}
                        dark_mode: instance(0.0)
                        get_color: fn() {
                            let light_text = vec4(0.388, 0.388, 0.400, 1.0)
                            let dark_text = vec4(0.682, 0.682, 0.698, 1.0)
                            return mix(light_text, dark_text, self.dark_mode)
                        }
                    }
                    text: "1.0"
                }

                View{ height: Fill }

                min_label := Label{
                    padding: 0
                    draw_text +: {
                        text_style: mod.widgets.flex.TEXT_SMALL{}
                        dark_mode: instance(0.0)
                        get_color: fn() {
                            let light_text = vec4(0.388, 0.388, 0.400, 1.0)
                            let dark_text = vec4(0.682, 0.682, 0.698, 1.0)
                            return mix(light_text, dark_text, self.dark_mode)
                        }
                    }
                    text: "-1.0"
                }
            }

            // Plot area
            plot_area := View{
                width: Fill
                height: Fill

                show_bg: true
                draw_bg +: {
                    dark_mode: instance(0.0)
                    pixel: fn() {
                        let light_bg = vec4(1.000, 1.000, 1.000, 1.0)
                        let dark_bg = vec4(0.110, 0.110, 0.118, 1.0)
                        return mix(light_bg, dark_bg, self.dark_mode)
                    }
                }
            }
        }
    }

    // Channel legend item
    mod.widgets.ChannelLegendItem = View{
        width: Fit
        height: 20
        spacing: 4
        align: Align{y: 0.5}

        color_dot := View{
            width: 8
            height: 8
            show_bg: true
            draw_bg +: {
                color: instance(mod.widgets.flex.COLOR_CHANNEL_0)
                border_radius: uniform(4.0)
                pixel: fn() {
                    let sdf = Sdf2d.viewport(self.pos * self.rect_size)
                    sdf.box(0., 0., self.rect_size.x, self.rect_size.y, self.border_radius)
                    sdf.fill(self.color)
                    return sdf.result
                }
            }
        }

        name := Label{
            width: Fit
            draw_text +: {
                text_style: mod.widgets.flex.TEXT_SMALL{}
                dark_mode: instance(0.0)
                get_color: fn() {
                    let light_text = vec4(0.388, 0.388, 0.400, 1.0)
                    let dark_text = vec4(0.682, 0.682, 0.698, 1.0)
                    return mix(light_text, dark_text, self.dark_mode)
                }
            }
            text: "ch0"
        }
    }
}

// Channel colors for up to 14 channels
/// Series identity comes from the shared validated palette. What was here was
/// 14 hand-picked hues cycled by channel index; measured all-pairs under
/// protan/deutan simulation, five is the most that stay mutually
/// distinguishable in both themes, so channel 6+ repeats a hue and carries a
/// dash pattern instead. See dorobot_ux::tokens::pal::SERIES_MAX.
fn channel_style(i: usize, light: f32) -> (Vec4f, usize) {
    let th = pal::Th { l: light };
    (th.series(i), i / pal::SERIES_MAX)
}

// Drawing primitive for plot lines
#[derive(Script, ScriptHook)]
#[repr(C)]
pub struct DrawPlotLine {
    #[deref]
    draw_super: DrawQuad,
    #[live]
    color: Vec4f,
}

#[derive(Clone, Debug)]
pub struct TimeSeriesChannel {
    pub name: String,
    pub data: Vec<(f64, f64)>, // (timestamp, value)
    pub color: Vec4f,
    /// 0 = solid. Above that the channel reuses a hue and this pattern is what
    /// tells the two apart.
    pub dash: usize,
    pub visible: bool,
}

#[derive(Script, ScriptHook, Widget)]
pub struct TimeSeriesPlot {
    #[deref]
    view: View,

    // Drawing primitive for lines
    #[live]
    draw_line: DrawPlotLine,

    /// Theme: 0 dark, 1 light. Series colours are stepped per theme — a mark
    /// tuned against charcoal loses its contrast against bone.
    #[live(0.0)]
    light: f32,

    // Data
    #[rust]
    channels: Vec<TimeSeriesChannel>,
    #[rust]
    title: String,

    // Full data range (entire episode)
    #[rust]
    data_time_range: (f64, f64), // Full data range

    // Visible time range (sliding window)
    #[rust]
    time_range: (f64, f64), // (start, end) in seconds - what's visible
    #[rust((-1.0, 1.0))]
    value_range: (f64, f64), // (min, max) - default to -1..1 for normalized data
    #[rust(true)]
    auto_scale_y: bool,

    // Sliding window settings
    #[rust]
    window_size: f64, // Window size in seconds (0 = show all)
    #[rust]
    follow_cursor: bool, // Whether to follow cursor position

    // Cursor
    #[rust]
    cursor_time: f64,
    #[rust]
    show_cursor: bool,

    // Cached plot area for drawing
    #[rust]
    plot_rect: Rect,
}

impl Widget for TimeSeriesPlot {
    fn handle_event(&mut self, cx: &mut Cx, event: &Event, scope: &mut Scope) {
        // Hit the plot before its children so a cursor-bearing View cannot
        // consume the press. Resolve the current area after parent layout.
        let area = self.view.view(cx, ids!(content.plot_area)).area();
        match event.hits(cx, area) {
            Hit::FingerDown(fe) => {
                // Convert mouse X to time
                let rect = self.view.view(cx, ids!(content.plot_area)).area().rect(cx);
                if !rect.contains(fe.abs) || rect.size.x <= 0.0 {
                    return;
                }
                let rel_x = (fe.abs.x - rect.pos.x) / rect.size.x;
                let time =
                    self.time_range.0 + rel_x as f64 * (self.time_range.1 - self.time_range.0);
                self.cursor_time = time.clamp(self.time_range.0, self.time_range.1);
                self.show_cursor = true;

                // Emit cursor changed action
                cx.widget_action(
                    self.widget_uid(),
                    TimeSeriesPlotAction::CursorMoved(self.cursor_time),
                );

                self.view.redraw(cx);
            }
            Hit::FingerMove(fe) => {
                // Convert mouse X to time
                let rect = self.view.view(cx, ids!(content.plot_area)).area().rect(cx);
                if rect.size.x <= 0.0 {
                    return;
                }
                let rel_x = (fe.abs.x - rect.pos.x) / rect.size.x;
                let time =
                    self.time_range.0 + rel_x as f64 * (self.time_range.1 - self.time_range.0);
                self.cursor_time = time.clamp(self.time_range.0, self.time_range.1);
                self.show_cursor = true;

                // Emit cursor changed action
                cx.widget_action(
                    self.widget_uid(),
                    TimeSeriesPlotAction::CursorMoved(self.cursor_time),
                );

                self.view.redraw(cx);
            }
            Hit::FingerHoverIn(_) | Hit::FingerHoverOver(_) => {
                cx.set_cursor(MouseCursor::Hand);
            }
            _ => {}
        }
        self.view.handle_event(cx, event, scope);
    }

    fn draw_walk(&mut self, cx: &mut Cx2d, scope: &mut Scope, walk: Walk) -> DrawStep {
        // Apply theme
        let dm = get_global_dark_mode();
        let light = (1.0 - dm) as f32;
        if self.light != light {
            self.light = light;
            for (i, channel) in self.channels.iter_mut().enumerate() {
                (channel.color, channel.dash) = channel_style(i, light);
            }
        }
        let mut header = self.view.view(cx, ids!(header));
        script_apply_eval!(cx, header, { draw_bg +: { dark_mode: #(dm) } });
        let mut title = self.view.label(cx, ids!(header.title));
        script_apply_eval!(cx, title, { draw_text +: { dark_mode: #(dm) } });
        let mut y_axis = self.view.view(cx, ids!(content.y_axis));
        script_apply_eval!(cx, y_axis, { draw_bg +: { dark_mode: #(dm) } });
        let mut max_label = self.view.label(cx, ids!(content.y_axis.max_label));
        script_apply_eval!(cx, max_label, { draw_text +: { dark_mode: #(dm) } });
        let mut min_label = self.view.label(cx, ids!(content.y_axis.min_label));
        script_apply_eval!(cx, min_label, { draw_text +: { dark_mode: #(dm) } });
        let mut plot_area = self.view.view(cx, ids!(content.plot_area));
        script_apply_eval!(cx, plot_area, { draw_bg +: { dark_mode: #(dm) } });

        // First draw the view (background, header, etc.)
        let _ = self.view.draw_walk(cx, scope, walk);

        // Get the plot area rect for drawing waveforms
        let plot_area = self.view.view(cx, ids!(content.plot_area));
        self.plot_rect = plot_area.area().rect(cx);

        // Draw the waveforms on top of the plot area
        if !self.channels.is_empty() && self.plot_rect.size.x > 10.0 && self.plot_rect.size.y > 10.0
        {
            self.draw_waveforms(cx);
            self.draw_playhead(cx);
        }

        DrawStep::done()
    }
}

#[derive(Clone, Debug, Default)]
pub enum TimeSeriesPlotAction {
    CursorMoved(f64),
    #[default]
    None,
}

impl TimeSeriesPlot {
    fn draw_playhead(&mut self, cx: &mut Cx2d) {
        if !self.show_cursor {
            return;
        }
        let span = self.time_range.1 - self.time_range.0;
        if span <= 0.0 {
            return;
        }
        let rect = self.plot_rect;
        let fraction = ((self.cursor_time - self.time_range.0) / span).clamp(0.0, 1.0);
        let x = rect.pos.x + fraction * (rect.size.x - 1.5).max(0.0);
        self.draw_line.color = pal::Th { l: self.light }.hot();
        self.draw_line.draw_abs(
            cx,
            Rect {
                pos: dvec2(x, rect.pos.y),
                size: dvec2(1.5, rect.size.y),
            },
        );
    }

    /// Set the plot title
    pub fn set_title(&mut self, cx: &mut Cx, title: &str) {
        self.title = title.to_string();
        self.view.label(cx, ids!(header.title)).set_text(cx, title);
    }

    /// Set placeholder text
    pub fn set_placeholder_text(&mut self, cx: &mut Cx, text: &str) {
        self.view
            .label(cx, ids!(plot_area.placeholder.placeholder_label))
            .set_text(cx, text);
    }

    /// Set the full data time range (x-axis)
    pub fn set_time_range(&mut self, start: f64, end: f64) {
        self.data_time_range = (start, end);
        // If no window set, show all data
        if self.window_size <= 0.0 {
            self.time_range = (start, end);
        } else {
            // Initialize window at start
            self.time_range = (start, (start + self.window_size).min(end));
        }
    }

    /// Set the sliding window size in seconds
    /// Set to 0 to show all data (no sliding window)
    pub fn set_window_size(&mut self, seconds: f64) {
        self.window_size = seconds;
        self.follow_cursor = seconds > 0.0;

        // Update visible range
        if seconds > 0.0 {
            let center = self.cursor_time;
            self.update_window_position(center);
        } else {
            self.time_range = self.data_time_range;
        }
    }

    /// Update window position to center on given time
    fn update_window_position(&mut self, center_time: f64) {
        if self.window_size <= 0.0 {
            return;
        }

        let half_window = self.window_size / 2.0;
        let (data_start, data_end) = self.data_time_range;
        let data_duration = data_end - data_start;

        // If window is larger than data, show all data
        if self.window_size >= data_duration {
            self.time_range = (data_start, data_end);
            return;
        }

        // Calculate window bounds, clamping to data range
        let mut win_start = center_time - half_window;
        let mut win_end = center_time + half_window;

        // Clamp to data bounds
        if win_start < data_start {
            win_start = data_start;
            win_end = data_start + self.window_size;
        } else if win_end > data_end {
            win_end = data_end;
            win_start = data_end - self.window_size;
        }

        self.time_range = (win_start, win_end);
    }

    /// Set the value range (y-axis)
    pub fn set_value_range(&mut self, min: f64, max: f64) {
        self.value_range = (min, max);
        self.auto_scale_y = false;
    }

    /// Enable auto-scaling for Y axis
    pub fn set_auto_scale_y(&mut self, enabled: bool) {
        self.auto_scale_y = enabled;
    }

    /// Add or update a channel
    pub fn set_channel_data(&mut self, channel_idx: usize, name: &str, data: Vec<(f64, f64)>) {
        let (color, dash) = channel_style(channel_idx, self.light);

        if channel_idx < self.channels.len() {
            self.channels[channel_idx].name = name.to_string();
            self.channels[channel_idx].data = data;
        } else {
            // Add new channel
            while self.channels.len() < channel_idx {
                self.channels.push(TimeSeriesChannel {
                    name: format!("ch{}", self.channels.len()),
                    data: vec![],
                    color: channel_style(self.channels.len(), self.light).0,
                    dash: channel_style(self.channels.len(), self.light).1,
                    visible: true,
                });
            }
            self.channels.push(TimeSeriesChannel {
                name: name.to_string(),
                data,
                color,
                dash,
                visible: true,
            });
        }

        // Auto-scale if enabled
        if self.auto_scale_y {
            self.compute_auto_scale();
        }
    }

    /// Clear all channels
    pub fn clear(&mut self) {
        self.channels.clear();
    }

    /// Set cursor position (from external sync)
    pub fn set_cursor_time(&mut self, cx: &mut Cx, time: f64) {
        self.cursor_time = time;
        self.show_cursor = true;

        // Update sliding window position if following cursor
        if self.follow_cursor && self.window_size > 0.0 {
            self.update_window_position(time);
            // Recompute Y-axis scale for the visible window so waveforms fill vertical space
            if self.auto_scale_y {
                self.compute_auto_scale();
                self.update_y_axis_labels(cx);
            }
        }

        self.view.redraw(cx);
    }

    /// Get interpolated values at a given time
    pub fn get_values_at_time(&self, time: f64) -> Vec<(String, f64)> {
        let mut values = Vec::new();

        for channel in &self.channels {
            if !channel.visible || channel.data.is_empty() {
                continue;
            }

            // Binary search for nearest samples
            let idx = channel.data.partition_point(|(t, _)| *t < time);

            let value = if idx == 0 {
                channel.data[0].1
            } else if idx >= channel.data.len() {
                channel.data.last().unwrap().1
            } else {
                // Linear interpolation
                let (t0, v0) = channel.data[idx - 1];
                let (t1, v1) = channel.data[idx];
                let t = (time - t0) / (t1 - t0);
                v0 + t * (v1 - v0)
            };

            values.push((channel.name.clone(), value));
        }

        values
    }

    fn compute_auto_scale(&mut self) {
        // Use visible window range so waveforms fill the vertical space
        self.compute_auto_scale_for_range(self.time_range.0, self.time_range.1);
    }

    fn compute_auto_scale_for_range(&mut self, time_start: f64, time_end: f64) {
        let mut min_val = f64::MAX;
        let mut max_val = f64::MIN;

        for channel in &self.channels {
            for (t, v) in &channel.data {
                // Only consider values within the visible time range
                if *t >= time_start && *t <= time_end {
                    min_val = min_val.min(*v);
                    max_val = max_val.max(*v);
                }
            }
        }

        if max_val - min_val > 1e-6 && min_val.is_finite() && max_val.is_finite() {
            // Add 5% padding
            let padding = (max_val - min_val) * 0.05;
            self.value_range = (min_val - padding, max_val + padding);
        } else if !self.channels.is_empty() {
            // Fallback: if all values are the same, center around that value
            if min_val != f64::MAX {
                self.value_range = (min_val - 0.5, min_val + 0.5);
            }
        }
    }

    /// Force recompute Y-axis scale based on current data
    pub fn recompute_scale(&mut self, cx: &mut Cx) {
        if self.auto_scale_y {
            self.compute_auto_scale();
        }
        // Update Y-axis labels to reflect the actual value range
        self.update_y_axis_labels(cx);
    }

    /// Update Y-axis labels to show actual value range
    fn update_y_axis_labels(&mut self, cx: &mut Cx) {
        let clean = |v: f64| if v.abs() < 0.005 { 0.0 } else { v };
        let max_text = format!("{:.2}", clean(self.value_range.1));
        let min_text = format!("{:.2}", clean(self.value_range.0));
        self.view
            .label(cx, ids!(content.y_axis.max_label))
            .set_text(cx, &max_text);
        self.view
            .label(cx, ids!(content.y_axis.min_label))
            .set_text(cx, &min_text);
    }

    /// Draw waveforms for all visible channels
    fn draw_waveforms(&mut self, cx: &mut Cx2d) {
        let rect = self.plot_rect;
        let time_span = self.time_range.1 - self.time_range.0;
        let value_span = self.value_range.1 - self.value_range.0;

        if time_span <= 0.0 || value_span <= 0.0 || rect.size.x <= 0.0 || rect.size.y <= 0.0 {
            return;
        }

        // Use full height with small padding
        let padding = 6.0;
        let draw_top = rect.pos.y + padding;
        let draw_height = rect.size.y - (padding * 2.0);

        if draw_height <= 0.0 {
            return;
        }

        let visible_start = self.time_range.0;
        let visible_end = self.time_range.1;

        // Draw each channel as a smooth continuous polyline using 2px interpolated steps
        // so sparse 20-30 Hz trajectories never break into chunky blocks or dropped segments.
        for channel in &self.channels {
            if !channel.visible || channel.data.is_empty() {
                continue;
            }

            self.draw_line.color = channel.color;

            let dash_period = match channel.dash {
                0 => 0.0,
                1 => 8.0,
                2 => 5.0,
                _ => 3.0,
            };
            let mut run = 0.0_f64;

            let mut prev_y: Option<f64> = None;
            let mut prev_x: Option<f64> = None;

            for (t, v) in &channel.data {
                // Skip points outside visible range
                if *t < visible_start || *t > visible_end {
                    prev_y = None;
                    prev_x = None;
                    continue;
                }

                // Map time to x coordinate
                let x = rect.pos.x + ((*t - visible_start) / time_span) * rect.size.x;

                // Map value to y coordinate (inverted: high values at top)
                let y_norm = ((*v - self.value_range.0) / value_span).clamp(0.0, 1.0);
                let y = draw_top + (1.0 - y_norm) * draw_height;

                if let (Some(py), Some(px)) = (prev_y, prev_x) {
                    let dx = x - px;
                    let dy = y - py;
                    let dist = dx.hypot(dy);
                    let steps = (dist / 2.0).ceil().clamp(1.0, 64.0) as usize;
                    let stroke = 2.2;
                    for s in 0..steps {
                        let t0 = s as f64 / steps as f64;
                        let t1 = (s + 1) as f64 / steps as f64;
                        let x0 = px + dx * t0;
                        let y0 = py + dy * t0;
                        let x1 = px + dx * t1;
                        let y1 = py + dy * t1;
                        let seg_len = (x1 - x0).hypot(y1 - y0).max(0.5);
                        run += seg_len;
                        let gap =
                            dash_period > 0.0 && ((run / dash_period).floor() as i64) % 2 == 1;
                        if !gap {
                            let rx = x0.min(x1);
                            let ry = y0.min(y1);
                            let rw = (x1 - x0).abs().max(stroke);
                            let rh = (y1 - y0).abs().max(stroke);
                            self.draw_line.draw_abs(
                                cx,
                                Rect {
                                    pos: dvec2(rx, ry - stroke * 0.5),
                                    size: dvec2(rw, rh),
                                },
                            );
                        }
                    }
                }

                prev_y = Some(y);
                prev_x = Some(x);
            }
        }
    }
}

impl TimeSeriesPlotRef {
    /// Read-only plot evidence, enabled by the application UX probe.
    pub fn probe(&self, cx: &mut Cx) -> serde_json::Value {
        let Some(inner) = self.borrow() else {
            return serde_json::Value::Null;
        };
        let r = inner.view.view(cx, ids!(content.plot_area)).area().rect(cx);
        serde_json::json!({
            "channels": inner.channels.iter().map(|c| serde_json::json!({"name":c.name,"points":c.data.len()})).collect::<Vec<_>>(),
            "cursor_time":inner.cursor_time, "show_cursor":inner.show_cursor,
            "time_range":inner.time_range, "value_range":inner.value_range,
            "values":inner.get_values_at_time(inner.cursor_time),
            "rect":[r.pos.x,r.pos.y,r.size.x,r.size.y]
        })
    }

    pub fn set_title(&self, cx: &mut Cx, title: &str) {
        if let Some(mut inner) = self.borrow_mut() {
            inner.set_title(cx, title);
        }
    }

    pub fn set_placeholder_text(&self, cx: &mut Cx, text: &str) {
        if let Some(mut inner) = self.borrow_mut() {
            inner.set_placeholder_text(cx, text);
        }
    }

    pub fn set_channel_data(&self, channel_idx: usize, name: &str, data: Vec<(f64, f64)>) {
        if let Some(mut inner) = self.borrow_mut() {
            inner.set_channel_data(channel_idx, name, data);
        }
    }

    pub fn set_cursor_time(&self, cx: &mut Cx, time: f64) {
        if let Some(mut inner) = self.borrow_mut() {
            inner.set_cursor_time(cx, time);
        }
    }

    pub fn set_time_range(&self, start: f64, end: f64) {
        if let Some(mut inner) = self.borrow_mut() {
            inner.set_time_range(start, end);
        }
    }

    pub fn set_auto_scale_y(&self, enabled: bool) {
        if let Some(mut inner) = self.borrow_mut() {
            inner.set_auto_scale_y(enabled);
        }
    }

    pub fn set_window_size(&self, seconds: f64) {
        if let Some(mut inner) = self.borrow_mut() {
            inner.set_window_size(seconds);
        }
    }

    pub fn recompute_scale(&self, cx: &mut Cx) {
        if let Some(mut inner) = self.borrow_mut() {
            inner.recompute_scale(cx);
        }
    }

    pub fn clear(&self) {
        if let Some(mut inner) = self.borrow_mut() {
            inner.clear();
        }
    }
}
