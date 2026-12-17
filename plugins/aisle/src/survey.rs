mod editor;
use dorobot_studio_core::{
    i18n::tr,
    runtime,
    survey::{Photo, PhotoPixels, Survey},
    widgets::video_player::VideoPlayerWidgetRefExt,
};
use dorobot_studio_plugin::makepad_platform::file_dialogs::{FileDialog, FileDialogAction};
use dorobot_studio_plugin::*;
use editor::AssetEditor;
use std::{
    path::PathBuf,
    sync::mpsc::{self, Receiver, Sender},
};

script_mod! {
    use mod.prelude.widgets.*
    use mod.widgets.*
    mod.widgets.SurveyPaneBase = #(SurveyPane::register_widget(vm))
    let Field = TextInput{width:Fill height:32}
    let Tool = mod.widgets.ux.ToolButton{}
    let Line = View{width:Fill height:Fit flow:Right spacing:5 align:Align{y:0.5}}
    let Caption = Label{width:Fill max_lines:4}
    let PhotoTile = View{width: 160 height: 90 flow: Down spacing: 3
        thumb := VideoPlayer{width: Fill height: Fill}
        select := mod.widgets.ux.ToolButton{width:Fill height:25 text:""}
    }
    mod.widgets.SurveyPane = set_type_default() do mod.widgets.SurveyPaneBase{
        width: Fill height: Fill flow: Down spacing: 10
        View{width: Fill height: Fit flow: Right spacing: 10 align: Align{y:0.5}
            pick := mod.widgets.ux.PrimaryButton{text:"Import photos"}
            previous_photo := mod.widgets.ux.ToolButton{text:"Previous"}
            build_photo_scene := Tool{text:"Manual modeling…"}
            edit_assets := Tool{text:"Edit assets"}
            next_photo := mod.widgets.ux.ToolButton{text:"Next"}
            file_label := Label{width:Fill text:"Drop room or object photos here"}
            delete_photo := Tool{text:"Delete photo"}
        }
        delete_prompt := Line{visible:false
            delete_message := Caption{}
            cancel_delete := Tool{text:"Cancel"}
            confirm_delete := mod.widgets.ux.StopButton{text:"Confirm deletion"}
        }
        thumb_bar := View{width:Fill height:Fit flow:Right spacing:8
            thumb0 := PhotoTile{} thumb1 := PhotoTile{} thumb2 := PhotoTile{}
            Filler{}
            room_link := View{width:240 height:Fit flow:Down spacing:4
                Label{text:"Room for selected photo"}
                Line{room_name := Field{empty_text:"Room name (optional)"} assign_room := Tool{text:"Apply"}}
            }
        }
        workspace := View{width:Fill height:Fill flow:Right spacing:10
            preview_area := View{width:Fill height:Fill flow:Overlay
                empty_photos := mod.widgets.ux.Card{visible:true width:Fill height:Fill padding:24 spacing:8 flow:Down align:Align{x:0.5 y:0.5} draw_bg +:{light:mod.widgets.ux.LIGHT border_radius:6.0}
                    Label{width:Fit text:"No photos imported yet" draw_text +:{text_style:mod.widgets.ux.FONT_BOLD{font_size:15}}}
                    Label{width:Fit max_lines:3 text:"Drop room or object photos here, or click Import photos above to begin measuring assets."}
                }
                photo_canvas := VideoPlayer{visible:false width:Fill height:Fill}
                geometry_panel := View{visible:false width:Fill height:Fill flow:Down spacing:4
                    geometry_heading := Caption{text:"Collision geometry"}
                    geometry_view := VideoPlayer{width:Fill height:Fill}
                    geometry_info := Caption{}
                }
            }
            asset_inspector := mod.widgets.ux.Card{visible:false width:330 height:Fill spacing:6 padding:12 flow:Down draw_bg +:{light:mod.widgets.ux.LIGHT border_radius:6.0}
                asset_version := Label{width:Fill max_lines:1 text:"New asset" draw_text +:{text_style:mod.widgets.ux.TEXT_TITLE{}}}
                form_scroll := ScrollYView{width:Fill height:Fill spacing:7 flow:Down
                Line{older_asset := Tool{text:"Previous asset"} next_asset := Tool{text:"Next"} new_asset := Tool{text:"New"}}
                asset_name := Field{empty_text:"Asset name"} category := Field{empty_text:"Category"}
                Line{spacing:4 edit_marks := Tool{padding:Inset{left:8 right:8} text:"Photo marks"} edit_physics := Tool{padding:Inset{left:8 right:8} text:"Physics"} edit_suggestions := Tool{padding:Inset{left:8 right:8} text:"Suggestions"}}
                suggest_panel := View{visible:false width:Fill height:Fit flow:Down spacing:5
                    suggest_instruction := Field{empty_text:"Describe the target in the selected photo"}
                    suggest_scale := Field{empty_text:"Coplanar ruler length (m), optional"}
                    suggest_axis := Caption{}
                    Line{suggest_codex := Tool{width:Fill text:"Ask Studio Agent"}}
                    suggest_groups := AisleChoice{width:Fill}
                    suggest_source := Caption{}
                    Line{suggest_photo := Tool{text:"Show source photo"} suggest_outline := Tool{text:"Edit outline"}}
                    suggest_fields := AisleChoice{width:Fill}
                    suggest_value := Field{empty_text:"Review or correct this value"}
                    Line{suggest_apply := Tool{text:"Use value"} suggest_reject := Tool{text:"Discard value"}}
                    suggest_status := Caption{}
                }
                marks_panel := View{width:Fill height:Fit flow:Down spacing:5
                    Line{outline := Tool{text:"Outline"} floor_ref := Tool{text:"Floor points"} dimension := Tool{text:"Ruler"}}
                    mark_hint := Caption{}
                    Line{previous_axis := Tool{text:"‹"} axis_label := Label{text:"Width"} next_axis := Tool{text:"›"}}
                    Line{length_value := Field{empty_text:"Known length"} length_unit := Tool{text:"cm"} apply_length := Tool{text:"Apply"}}
                    measured_values := Caption{}
                    clear_marks := Tool{text:"Clear selected marks"}
                }
                physics_panel := View{visible:false width:Fill height:Fit flow:Down spacing:4
                    Line{asset_shape := Tool{text:"Shape · box"} movable := Tool{text:"Fixed"}}
                    graspable := Tool{text:"Enable grasping"}
                    appearance := Tool{text:"Appearance · neutral"}
                    Line{Label{text:"Material"} material := Field{empty_text:"Material"}}
                    Line{Label{text:"Friction"} friction := Field{} Label{text:"Bounce"} restitution := Field{}}
                    mass_row := Line{Label{text:"Mass (kg)"} mass := Field{empty_text:"kg"}}
                    table_details := View{width:Fill height:Fit flow:Down spacing:3
                        Line{Label{text:"Surface"} surface_name := Field{empty_text:"Placement surface name"}}
                        Line{Label{text:"Top (m)"} top_thickness := Field{} Label{text:"Leg (m)"} leg_width := Field{}}
                    }
                    Line{preview_physics := Tool{text:"Preview changes"} rotate_geometry := Tool{text:"Rotate"}}
                }
                }
                Line{save_asset := mod.widgets.ux.PrimaryButton{text:"Save"} save_asset_as := Tool{text:"Save As"} discard_edits := Tool{text:"Discard edits"}}
                asset_feedback := Caption{}
            }
        }
        import_result := Label{width:Fill max_lines:3 text:"JPEG and PNG · Drop files in the photo area"}
        photo_map_status := Label{visible:false width:Fill max_lines:3}
        photo_map_progress := Line{visible:false spacing:12
            photo_map_stage := Label{width:Fit}
            photo_map_meter := ProgressBar{width:Fill height:8 ease_secs:0.0}
            photo_map_elapsed := Label{width:Fit}
        }
        photo_map_options := Line{visible:false
            Label{text:"Mapping notes (optional)"}
            photo_map_notes := Field{empty_text:"Room dimensions, doorway or objects to omit"}
            ai_photo_scene := mod.widgets.ux.PrimaryButton{visible:false text:"Build and save with AI"}
        }
    }
}

#[derive(Script, ScriptHook, Widget)]
pub struct SurveyPane {
    #[deref]
    view: View,
    #[rust]
    loaded: bool,
    #[rust]
    editor: AssetEditor,
    #[rust]
    preview_cache: Option<(String, PhotoPixels)>,
    #[rust]
    photos: Vec<Photo>,
    #[rust]
    index: usize,
    #[rust]
    pending_delete: Option<String>,
    #[rust]
    imports: Option<Receiver<Import>>,
    #[rust]
    queue: Option<Sender<Import>>,
    #[rust]
    applied_lang_rev: u64,
    /// The pane was hidden since its photo list was read.
    #[rust]
    stale: bool,
}

#[derive(Clone, Debug)]
pub(crate) struct ModelSelectedPhoto {
    pub path: PathBuf,
    pub ai_scene_name: Option<String>,
    pub notes: String,
}

enum Import {
    Finished(Vec<Photo>, Vec<String>),
}

fn project() -> Survey {
    Survey::new(runtime::user_data().join("aisle").join("survey"))
}

impl SurveyPane {
    fn cancel_photo_delete(&mut self, cx: &mut Cx) {
        if self.pending_delete.take().is_some() {
            self.view.widget(cx, ids!(delete_prompt)).set_visible(cx, false);
            self.view.redraw(cx);
        }
    }

    fn request_photo_delete(&mut self, cx: &mut Cx) {
        let Some(photo) = self.photos.get(self.index) else { return };
        self.pending_delete = Some(photo.id.clone());
        self.view.label(cx, ids!(delete_message)).set_text(
            cx,
            &tr(&format!(
                "Delete “{}” from this project? The original file and existing assets will be kept.",
                photo.filename
            )),
        );
        self.view.widget(cx, ids!(delete_prompt)).set_visible(cx, true);
        self.view.redraw(cx);
    }

    fn confirm_photo_delete(&mut self, cx: &mut Cx) {
        let Some(id) = self.pending_delete.clone() else { return };
        self.cancel_photo_delete(cx);
        let Some(photo) = self.photos.get(self.index).filter(|p| p.id == id) else {
            return;
        };
        let result = self.view.label(cx, ids!(import_result));
        if self.editor.suggestion_pending() {
            result.set_text(cx, &tr("Wait for photo analysis to finish before deleting."));
            return;
        }
        if let Err(err) = project().delete_photo(photo) {
            result.set_text(cx, &tr(&format!("Could not delete photo. {err}")));
            return;
        }
        self.photos.remove(self.index);
        self.index = self.index.min(self.photos.len().saturating_sub(1));
        result.set_text(cx, &tr("Photo deleted from the project."));
        self.show(cx);
    }

    fn show(&mut self, cx: &mut Cx) {
        self.cancel_photo_delete(cx);
        self.update_scale_context(cx);
        self.view
            .widget(cx, ids!(thumb_bar))
            .set_visible(cx, !self.photos.is_empty());
        for (offset, id) in [ids!(thumb0) as &[LiveId], ids!(thumb1), ids!(thumb2)]
            .iter()
            .enumerate()
        {
            let tile = self.view.widget(cx, id);
            let photo = self.photos.get(self.index / 3 * 3 + offset);
            tile.set_visible(cx, photo.is_some());
            let thumb = VideoPlayerWidgetRefExt::as_video_player(&tile.widget(cx, ids!(thumb)));
            if let Some(photo) = photo {
                tile.button(cx, ids!(select)).set_text(cx, &photo.filename);
                if let Ok(rgb) = project().preview(photo, true) {
                    thumb.set_frame(cx, rgb.width() as usize, rgb.height() as usize, rgb.as_raw());
                    continue;
                }
            }
            thumb.clear(cx);
        }
        self.view
            .button(cx, ids!(previous_photo))
            .set_enabled(cx, self.index > 0);
        self.view
            .button(cx, ids!(next_photo))
            .set_enabled(cx, self.index + 1 < self.photos.len());
        self.show_photo(cx);
    }

    fn show_photo(&mut self, cx: &mut Cx) {
        let player =
            VideoPlayerWidgetRefExt::as_video_player(&self.view.widget(cx, ids!(photo_canvas)));
        let has_photo = self.photos.get(self.index).is_some();
        self.view.button(cx, ids!(delete_photo)).set_enabled(cx, has_photo);
        self.view.button(cx, ids!(build_photo_scene)).set_enabled(cx, has_photo);
        self.view.widget(cx, ids!(ai_photo_scene)).set_visible(cx, has_photo);
        self.view.widget(cx, ids!(photo_map_options)).set_visible(cx, has_photo);
        let showing_geom = self.view.widget(cx, ids!(geometry_panel)).visible();
        self.view
            .widget(cx, ids!(empty_photos))
            .set_visible(cx, !has_photo && !showing_geom);
        self.view
            .widget(cx, ids!(photo_canvas))
            .set_visible(cx, has_photo && !showing_geom);
        if let Some(p) = self.photos.get(self.index) {
            self.view.label(cx, ids!(file_label)).set_text(
                cx,
                &format!(
                    "{} / {}   ·   {}   ·   {} × {} px",
                    self.index + 1,
                    self.photos.len(),
                    p.filename,
                    p.width,
                    p.height
                ),
            );
            if !self
                .preview_cache
                .as_ref()
                .is_some_and(|(id, _)| id == &p.id)
            {
                let notes = project().mapping_notes(p).unwrap_or_default();
                self.view.text_input(cx, ids!(photo_map_notes)).set_text(cx, &notes);
                match project().room(p) {
                    Ok(room) => self
                        .view
                        .text_input(cx, ids!(room_name))
                        .set_text(cx, &room),
                    Err(e) => self
                        .view
                        .label(cx, ids!(import_result))
                        .set_text(cx, &e.to_string()),
                }
                match project().preview(p, false) {
                    Ok(rgb) => self.preview_cache = Some((p.id.clone(), rgb)),
                    Err(e) => {
                        self.preview_cache = None;
                        player.clear(cx);
                        self.view
                            .label(cx, ids!(import_result))
                            .set_text(cx, &e.to_string());
                        return;
                    }
                }
            }
            if let Some((_, original)) = &self.preview_cache {
                let mut rgb = original.clone();
                if self.editor.open {
                    if let Some(mark) = self.editor.asset.photos.get(&p.id) {
                        mark.paint(&mut rgb, p, self.editor.axis);
                    }
                    if let Some(outline) = self.editor.proposed_outline(&p.id) {
                        let overlay = dorobot_studio_core::survey::asset::Markup {
                            outline: outline.to_vec(),
                            ..Default::default()
                        };
                        overlay.paint_with_outline(&mut rgb, p, self.editor.axis, [237, 178, 21]);
                    }
                }
                player.set_frame(
                    cx,
                    rgb.width() as usize,
                    rgb.height() as usize,
                    rgb.as_raw(),
                );
            }
        } else {
            self.preview_cache = None;
            self.view.text_input(cx, ids!(room_name)).set_text(cx, "");
            self.view.label(cx, ids!(file_label)).set_text(
                cx,
                &dorobot_studio_core::i18n::tr("Drop room or object photos here"),
            );
            player.clear(cx);
        }
    }

    fn import(&mut self, cx: &mut Cx, paths: Vec<PathBuf>) {
        self.cancel_photo_delete(cx);
        let sender = self
            .queue
            .get_or_insert_with(|| {
                let (tx, rx) = mpsc::channel();
                self.imports = Some(rx);
                tx
            })
            .clone();
        std::thread::spawn(move || {
            let store = project();
            let mut ok = Vec::new();
            let mut errors = Vec::new();
            for path in paths {
                match store.import(&path) {
                    Ok(photo) => ok.push(photo),
                    Err(e) => errors.push(format!(
                        "{} · {e}",
                        path.file_name().unwrap_or_default().to_string_lossy()
                    )),
                }
            }
            let _ = sender.send(Import::Finished(ok, errors));
            SignalToUI::set_ui_signal();
        });
    }
}

impl Widget for SurveyPane {
    fn handle_event(&mut self, cx: &mut Cx, event: &Event, scope: &mut Scope) {
        const PICK_PHOTOS: LiveId = live_id!(aisle_survey_import_photos);
        if let Event::Actions(actions) = event {
            for action in actions {
                if let Some(FileDialogAction::FileSelected { id, paths }) = action.downcast_ref() {
                    if *id == PICK_PHOTOS {
                        self.import(cx, paths.clone());
                    }
                }
            }
        }
        if !self.view.visible {
            self.cancel_photo_delete(cx);
            // Room from photo in the Layout view adds photographs too: list them again when shown.
            self.stale = true;
            return;
        }
        let actions = cx.capture_actions(|cx| self.view.handle_event(cx, event, scope));
        if self.view.button(cx, ids!(cancel_delete)).clicked(&actions) {
            self.cancel_photo_delete(cx);
        } else if self.view.button(cx, ids!(confirm_delete)).clicked(&actions) {
            self.confirm_photo_delete(cx);
        } else if self.view.button(cx, ids!(delete_photo)).clicked(&actions) {
            self.request_photo_delete(cx);
        }
        for (offset, id) in [ids!(thumb0) as &[LiveId], ids!(thumb1), ids!(thumb2)]
            .iter()
            .enumerate()
        {
            let index = self.index / 3 * 3 + offset;
            if index >= self.photos.len() {
                break;
            }
            let tile = self.view.widget(cx, id);
            if tile.button(cx, ids!(select)).clicked(&actions)
                || matches!(
                    event.hits(cx, tile.widget(cx, ids!(thumb)).area()),
                    Hit::FingerUp(_)
                )
            {
                self.index = index;
                self.show(cx);
                break;
            }
        }
        if self.view.button(cx, ids!(assign_room)).clicked(&actions) {
            if let Some(photo) = self.photos.get(self.index) {
                let name = self.view.text_input(cx, ids!(room_name)).text();
                let result = project().assign_room(photo, &name);
                let message = match result {
                    Ok(()) if name.trim().is_empty() => "Room association cleared".into(),
                    Ok(()) => format!("{} belongs to {}", photo.filename, name.trim()),
                    Err(e) => e.to_string(),
                };
                self.view
                    .label(cx, ids!(import_result))
                    .set_text(cx, &message);
            }
        }
        let use_ai = self.view.button(cx, ids!(ai_photo_scene)).clicked(&actions);
        if use_ai || self.view.button(cx, ids!(build_photo_scene)).clicked(&actions) {
            if let Some(photo) = self.photos.get(self.index) {
                let ai_scene_name = use_ai.then(|| {
                    let room = self.view.text_input(cx, ids!(room_name)).text();
                    let title = if room.trim().is_empty() {
                        std::path::Path::new(&photo.filename)
                            .file_stem().and_then(|s| s.to_str()).unwrap_or("Photo").trim()
                    } else {
                        room.trim()
                    };
                    title.chars().take(64).collect::<String>()
                });
                let notes = self.view.text_input(cx, ids!(photo_map_notes)).text();
                if use_ai {
                    if let Err(error) = project().save_mapping_notes(photo, notes.trim()) {
                        self.view.label(cx, ids!(import_result)).set_text(cx, &error.to_string());
                        return;
                    }
                }
                cx.action(ModelSelectedPhoto {
                    path: project().original_path(photo),
                    ai_scene_name,
                    notes: notes.trim().to_owned(),
                });
            }
        }
        self.handle_editor(cx, event, &actions);
        let area = self.view.widget(cx, ids!(preview_area)).area();
        match event.drag_hits(cx, area) {
            DragHit::Drag(e)
                if e.items
                    .iter()
                    .any(|item| matches!(item, DragItem::FilePath { .. })) =>
            {
                *e.response.lock().unwrap() = DragResponse::Copy;
            }
            DragHit::Drop(e) => {
                let paths: Vec<_> = e
                    .items
                    .iter()
                    .filter_map(|item| {
                        if let DragItem::FilePath { path, .. } = item {
                            Some(PathBuf::from(path))
                        } else {
                            None
                        }
                    })
                    .collect();
                if !paths.is_empty() {
                    self.import(cx, paths);
                }
            }
            _ => {}
        }
        if self.view.button(cx, ids!(pick)).clicked(&actions) {
            self.cancel_photo_delete(cx);
            cx.open_select_file_dialog(
                FileDialog::new()
                    .set_id(PICK_PHOTOS)
                    .set_multiple(true)
                    .set_title("Import photos".into())
                    .add_filter(
                        "Room and object photos".into(),
                        vec!["jpg".into(), "jpeg".into(), "png".into()],
                    ),
            );
        }
        if self.view.button(cx, ids!(previous_photo)).clicked(&actions) && self.index > 0 {
            self.index -= 1;
            self.show(cx);
        }
        if self.view.button(cx, ids!(next_photo)).clicked(&actions)
            && self.index + 1 < self.photos.len()
        {
            self.index += 1;
            self.show(cx);
        }
        while let Some(Import::Finished(photos, errors)) =
            self.imports.as_ref().and_then(|rx| rx.try_recv().ok())
        {
            let selected = photos.last().map(|p| p.id.clone());
            match project().list() {
                Ok(photos) => self.photos = photos,
                Err(err) => {
                    self.view
                        .label(cx, ids!(import_result))
                        .set_text(cx, &err.to_string());
                    continue;
                }
            }
            if let Some(id) = selected {
                self.index = self.photos.iter().position(|p| p.id == id).unwrap_or(0);
            }
            let mut report = photos
                .iter()
                .map(|p| format!("Imported {}", p.filename))
                .collect::<Vec<_>>();
            report.extend(errors);
            self.view
                .label(cx, ids!(import_result))
                .set_text(cx, &report.join("\n"));
            self.show(cx);
        }
    }
    fn draw_walk(&mut self, cx: &mut Cx2d, scope: &mut Scope, walk: Walk) -> DrawStep {
        let lang_rev = dorobot_studio_core::i18n::language_revision();
        if !self.loaded {
            self.loaded = true;
            self.applied_lang_rev = lang_rev;
            match project().list() {
                Ok(photos) => self.photos = photos,
                Err(e) => self
                    .view
                    .label(cx, ids!(import_result))
                    .set_text(cx, &e.to_string()),
            }
            self.show(cx);
        } else if self.applied_lang_rev != lang_rev {
            self.applied_lang_rev = lang_rev;
            self.cancel_photo_delete(cx);
            self.show_photo(cx);
        }
        if self.stale && self.view.visible {
            self.stale = false;
            let selected = self.photos.get(self.index).map(|p| p.id.clone());
            match project().list() {
                Ok(photos) if photos != self.photos => {
                    self.photos = photos;
                    self.index = self
                        .photos
                        .iter()
                        .position(|p| Some(&p.id) == selected.as_ref())
                        .unwrap_or(0);
                    self.show(cx);
                }
                Ok(_) => {}
                Err(e) => self
                    .view
                    .label(cx, ids!(import_result))
                    .set_text(cx, &e.to_string()),
            }
        }
        self.view.draw_walk(cx, scope, walk)
    }
}
