//! Opt-in, read-only observations for real-input UI acceptance tests.
//! No commands are accepted and no user data is sent over the network.
use makepad_widgets::*;
use serde_json::{Map, Value};
use std::collections::HashSet;

fn bounds(rect: Rect) -> [f64; 4] {
    [rect.pos.x, rect.pos.y, rect.size.x, rect.size.y]
}

fn rendered_buttons(cx: &Cx, widget: &WidgetRef, path: &str,
                    visited: &mut HashSet<WidgetUid>, buttons: &mut Map<String, Value>) {
    if !widget.visible() || !visited.insert(widget.widget_uid()) {
        return;
    }
    if let Some(button) = widget.borrow::<Button>() {
        let label = button.text();
        let visible = widget.area().clipped_rect(cx);
        if !label.is_empty() && visible.size.x > 0.0 && visible.size.y > 0.0 {
            buttons.insert(path.to_owned(), serde_json::json!({
                "text": label, "visible": true, "rect": bounds(widget.area().rect(cx)),
                "visible_rect": bounds(visible), "label_rect": bounds(button.draw_text.area().rect_union(cx)),
            }));
        }
        return;
    }
    widget.children(&mut |id, child| {
        rendered_buttons(cx, &child, &format!("{path}.{id}#{}", child.widget_uid().0), visited, buttons);
    });
}

pub fn write(cx: &mut Cx, ui: &WidgetRef, state: serde_json::Value, paths: &[&str]) {
    let Some(path) = std::env::var_os("DOROBOT_UX_REPORT") else {
        return;
    };
    let path = std::path::PathBuf::from(path);
    let mut controls = serde_json::Map::new();
    for path in paths {
        let ids: Vec<_> = path.split('.').map(LiveId::from_str).collect();
        // Unqualified replay controls refer to the main window; a monitor can
        // contain the same ids. Explicit paths still address either window.
        let main = ui.widget(cx, ids!(page_play));
        let local = main.widget(cx, &ids);
        let widget = if local.is_empty() {
            ui.widget(cx, &ids)
        } else {
            local
        };
        let rect = widget.area().rect(cx);
        let clipped = widget.area().clipped_rect(cx);
        controls.insert(
            (*path).into(),
            serde_json::json!({
                "visible": widget.visible(),
                "text": widget.text(),
                "selected_label": widget.borrow::<DropDown>().map(|d| d.selected_item_label()),
                "palette": widget.borrow::<CommandPalette>().map(|p| serde_json::json!({"open":p.is_open(),"matches":p.matches(),"highlighted":p.highlighted()})),
                "value": widget.borrow::<ValueInput>().map(|number| number.value()),
                "text_ink": widget.borrow::<Label>().map(|l| bounds(l.draw_text.area().rect_union(cx))),
                "enabled": widget.borrow::<Button>().map(|b| b.enabled()),
                "visible_rect": [clipped.pos.x, clipped.pos.y, clipped.size.x, clipped.size.y],
                "label_rect": widget.borrow::<Button>().and_then(|b| {
                    if b.text().is_empty() { return None; }
                    let r = b.draw_text.area().rect_union(cx);
                    Some([r.pos.x, r.pos.y, r.size.x, r.size.y])
                }),
                "rect": [rect.pos.x, rect.pos.y, rect.size.x, rect.size.y]
            }),
        );
    }
    let mut report = serde_json::json!({"state": state, "controls": controls});
    if std::env::var_os("DOROBOT_UX_BUTTON_LAYOUT").is_some() {
        let mut buttons = Map::new();
        let mut visited = HashSet::new();
        if let Some(page) = report["state"]["page"].as_str() {
            rendered_buttons(cx, &ui.widget(cx, &[LiveId::from_str(page)]), page, &mut visited, &mut buttons);
        }
        if ui.widget(cx, ids!(header)).visible() {
            rendered_buttons(cx, &ui.widget(cx, ids!(tabs)), "tabs", &mut visited, &mut buttons);
        }
        report["buttons"] = Value::Object(buttons);
    }
    if let Ok(bytes) = serde_json::to_vec_pretty(&report) {
        if std::fs::read(&path).is_ok_and(|old| old == bytes) {
            return;
        }
        let temporary = path.with_extension(format!("{}.tmp", std::process::id()));
        if std::fs::write(&temporary, bytes).is_ok() {
            let _ = std::fs::rename(temporary, path);
        }
    }
}
