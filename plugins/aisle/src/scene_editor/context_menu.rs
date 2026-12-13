//! Viewport context commands use the same editor operations as the main menus.
use super::*;

#[derive(Clone, Copy)]
enum Target {
    Object,
    Background,
    Mesh,
}

#[derive(Clone, Copy)]
enum Command {
    Editor(LiveId),
    Tool(usize),
    Cube,
}

impl Target {
    fn items(self) -> &'static [(&'static str, Command)] {
        use Command::{Cube, Editor, Tool};
        match self {
            Self::Object => &[
                ("Edit mesh", Editor(live_id!(mesh_edit))),
                ("Frame selected", Editor(live_id!(tool_frame))),
                ("Duplicate", Editor(live_id!(duplicate))),
                ("Move to collection…", Editor(live_id!(move_collection))),
                ("Hide selected", Editor(live_id!(hide_object))),
                ("Delete", Editor(live_id!(remove))),
            ],
            Self::Background => &[
                ("Add cube", Cube),
                ("Import 3D model…", Editor(live_id!(mesh_import))),
                ("Room from photo…", Editor(live_id!(photo_import))),
                ("Frame all", Editor(live_id!(fit_view))),
            ],
            Self::Mesh => &[
                ("Extrude region", Tool(3)),
                ("Inset faces", Tool(4)),
                ("Bevel vertices", Tool(15)),
                ("Subdivide", Tool(5)),
                ("Select linked", Editor(live_id!(mesh_linked))),
                ("Frame selected", Editor(live_id!(tool_frame))),
            ],
        }
    }
}

#[derive(Clone, Copy)]
pub(super) struct ViewportMenu {
    target: Target,
    index: usize,
}

const ROWS: [LiveId; 6] = [
    live_id!(context_a),
    live_id!(context_b),
    live_id!(context_c),
    live_id!(context_d),
    live_id!(context_e),
    live_id!(context_f),
];

impl SceneEditorPane {
    pub(super) fn open_viewport_menu(&mut self, cx: &mut Cx, position: Vec2d) {
        let Some([x, y]) = self.pixel(cx, position) else {
            return;
        };
        let (target, title) = if self.model.is_some() {
            (Target::Mesh, i18n::tr("Mesh tools"))
        } else if let Some(index) = self.object_at(x, y) {
            let object = &self.editor.scene.instances[index];
            let name = object.name.clone();
            self.selected = Some(object.id.clone());
            self.sync(cx);
            (Target::Object, name)
        } else {
            (Target::Background, i18n::tr("Scene"))
        };
        let canvas = self.view.widget(cx, ids!(canvas)).area();
        let rect = canvas.rect(cx);
        let items = target.items();
        let width = 196.0_f64.min(rect.size.x);
        // Six pixels of panel padding and a 23-pixel title with three pixels of inset.
        let height = 32.0 + 28.0 * items.len() as f64;
        let left = (position.x - rect.pos.x).clamp(0., (rect.size.x - width).max(0.));
        let top = (position.y - rect.pos.y).clamp(0., (rect.size.y - height).max(0.));
        let mut popup = self.view.widget(cx, ids!(context_popup));
        script_apply_eval!(cx,popup,{width:#(width) margin:mod.turtle.Inset{left:#(left) top:#(top)}});
        self.view
            .label(cx, ids!(context_title))
            .set_text(cx, &title);
        for (i, id) in ROWS.iter().enumerate() {
            let row = self.view.button(cx, &[*id]);
            row.set_visible(cx, i < items.len());
            if let Some((label, _)) = items.get(i) {
                row.set_text(cx, label);
                self.highlight(cx, &[*id], false);
            }
        }
        self.context_menu = Some(ViewportMenu { target, index: 0 });
        self.highlight(cx, &[ROWS[0]], true);
        popup.set_visible(cx, true);
        cx.set_key_focus(canvas);
        self.drag = None;
        self.view.redraw(cx);
    }

    fn close_viewport_menu(&mut self, cx: &mut Cx) {
        self.context_menu = None;
        self.view
            .widget(cx, ids!(context_popup))
            .set_visible(cx, false);
        cx.set_key_focus(self.view.widget(cx, ids!(canvas)).area());
        self.view.redraw(cx);
    }

    pub(super) fn handle_viewport_menu(&mut self, cx: &mut Cx, event: &Event, scope: &mut Scope) {
        let Some(menu) = self.context_menu else {
            return;
        };
        let items = menu.target.items();
        let popup = self.view.widget(cx, ids!(context_popup));
        if let Event::MouseMove(e) = event {
            if let Some(index) = ROWS[..items.len()]
                .iter()
                .position(|id| self.view.widget(cx, &[*id]).area().rect(cx).contains(e.abs))
            {
                if index != menu.index {
                    self.highlight(cx, &[ROWS[menu.index]], false);
                    self.highlight(cx, &[ROWS[index]], true);
                    self.context_menu = Some(ViewportMenu { index, ..menu });
                }
            }
        }
        let chosen = match event {
            Event::KeyDown(k) => match k.key_code {
                KeyCode::Escape | KeyCode::Tab => {
                    self.close_viewport_menu(cx);
                    return;
                }
                KeyCode::ArrowDown | KeyCode::ArrowUp | KeyCode::Home | KeyCode::End => {
                    let index = match k.key_code {
                        KeyCode::Home => 0,
                        KeyCode::End => items.len() - 1,
                        KeyCode::ArrowDown => (menu.index + 1) % items.len(),
                        _ => (menu.index + items.len() - 1) % items.len(),
                    };
                    self.highlight(cx, &[ROWS[menu.index]], false);
                    self.highlight(cx, &[ROWS[index]], true);
                    self.context_menu = Some(ViewportMenu { index, ..menu });
                    return;
                }
                KeyCode::ReturnKey | KeyCode::NumpadEnter => Some(menu.index),
                _ => None,
            },
            Event::MouseDown(e) if !popup.area().rect(cx).contains(e.abs) => {
                self.close_viewport_menu(cx);
                return;
            }
            Event::WindowGeomChange(_) | Event::WindowLostFocus(_) => {
                self.close_viewport_menu(cx);
                return;
            }
            _ => {
                let actions = cx.capture_actions(|cx| popup.handle_event(cx, event, scope));
                ROWS[..items.len()]
                    .iter()
                    .position(|id| self.view.button(cx, &[*id]).clicked(&actions))
            }
        };
        let Some(index) = chosen else { return };
        self.close_viewport_menu(cx);
        let command = match items[index].1 {
            Command::Editor(id) => id,
            Command::Tool(index) => {
                self.select_mesh_tool(cx, index);
                return;
            }
            Command::Cube => {
                self.view
                    .drop_down(cx, ids!(primitive))
                    .set_selected_item(cx, 0);
                live_id!(mesh_create)
            }
        };
        if let Err(error) = self.dispatch_command(cx, &[], Some(command)) {
            self.reject(cx, &error);
        }
    }
}
