use super::*;
use dorobot_studio_core::{
    survey::{Photo, PhotoPixels, asset::Markup, photo_room::WallProjection},
    widgets::video_player::VideoPlayerWidgetRefExt,
};
use std::path::Path;

pub(super) struct PhotoDraft {
    source: Photo,
    image: PhotoPixels,
    corners: Vec<[f64; 2]>,
}

impl PhotoDraft {
    fn marks(&self) -> Markup {
        Markup {
            outline: self
                .corners
                .iter()
                .map(|[u, v]| {
                    [
                        u * f64::from(self.source.width - 1),
                        v * f64::from(self.source.height - 1),
                    ]
                })
                .collect(),
            ..Default::default()
        }
    }

    fn projection(&self) -> Result<WallProjection, String> {
        let corners = self
            .corners
            .as_slice()
            .try_into()
            .map_err(|_| "Mark all four rear-wall corners")?;
        WallProjection::new(corners).map_err(|e| e.to_string())
    }
}

impl SceneEditorPane {
    pub(super) fn open_room_photo(&mut self, cx: &mut Cx, path: &Path) -> Result<(), String> {
        let store = project();
        let source = store.import(path).map_err(|e| e.to_string())?;
        let image = store.preview(&source, false).map_err(|e| e.to_string())?;
        self.view
            .label(cx, ids!(photo_filename))
            .set_text(cx, &source.filename);
        self.room_photo = Some(PhotoDraft {
            source,
            image,
            corners: Vec::new(),
        });
        self.view
            .text_input(cx, ids!(photo_width))
            .set_text(cx, &self.editor.scene.room_m[0].to_string());
        self.view
            .text_input(cx, ids!(photo_depth))
            .set_text(cx, &self.editor.scene.room_m[1].to_string());
        self.view
            .text_input(cx, ids!(photo_height))
            .set_text(cx, "2.6");
        for id in [
            ids!(modeling_body) as &[LiveId],
            ids!(modeling_header),
            ids!(library_bar),
        ] {
            self.view.widget(cx, id).set_visible(cx, false);
        }
        self.view
            .widget(cx, ids!(room_photo_panel))
            .set_visible(cx, true);
        self.view.label(cx, ids!(photo_error)).set_text(cx, "");
        self.photo_preview(cx);
        self.note(cx, "Mark the rear wall to build an editable room");
        self.view.redraw(cx);
        Ok(())
    }

    fn photo_preview(&self, cx: &mut Cx) {
        let Some(draft) = &self.room_photo else {
            return;
        };
        let mut image = draft.image.clone();
        draft
            .marks()
            .paint_with_outline(&mut image, &draft.source, 0, [255, 156, 36]);
        let present = |cx: &mut Cx, id: &[LiveId], image: &PhotoPixels| {
            self.view.widget(cx, id).as_video_player().set_frame(
                cx,
                image.width() as usize,
                image.height() as usize,
                image.as_raw(),
            );
        };
        present(cx, ids!(photo_source), &image);
        let names = ["upper-left", "upper-right", "lower-right", "lower-left"];
        let projection = draft.projection();
        let instruction = if let Some(name) = names.get(draft.corners.len()) {
            format!("Click the {name} corner of the rear wall.")
        } else if let Err(error) = &projection {
            format!("{error}. Undo the last corner to correct it.")
        } else {
            "Rectified wall preview".to_owned()
        };
        self.view
            .label(cx, ids!(photo_instruction))
            .set_text(cx, &instruction);
        self.view
            .button(cx, ids!(photo_back))
            .set_enabled(cx, !draft.corners.is_empty());
        self.view
            .button(cx, ids!(photo_place))
            .set_enabled(cx, projection.is_ok());
        self.view
            .widget(cx, ids!(photo_rectified))
            .set_visible(cx, projection.is_ok());
        if let Ok(projection) = projection {
            let [width, _, height] = self.photo_dimensions(cx).unwrap_or([3., 1., 1.]);
            present(
                cx,
                ids!(photo_rectified),
                &projection.preview(&draft.image, width / height),
            );
        }
    }

    fn photo_dimensions(&self, cx: &mut Cx) -> Result<[f64; 3], String> {
        let numbers = [
            self.number(cx, ids!(photo_width), "room width")?,
            self.number(cx, ids!(photo_depth), "room depth")?,
            self.number(cx, ids!(photo_height), "room height")?,
        ];
        if !numbers.iter().all(|n| n.is_finite() && *n > 0.) {
            return Err("Enter a positive width, depth and height in metres".into());
        }
        Ok(numbers)
    }

    fn add_photo_shell(&mut self, cx: &mut Cx) -> Result<(), String> {
        let size = self.photo_dimensions(cx)?;
        let draft = self.room_photo.as_ref().ok_or("Load a photograph")?;
        let meshes = draft
            .projection()?
            .shell(&draft.image, size)
            .map_err(|e| e.to_string())?;
        let mut parts = Vec::with_capacity(meshes.len());
        for (name, mesh) in meshes {
            let mut asset = Asset {
                name,
                ..Default::default()
            };
            if asset.name == "Rear wall" {
                asset.photos.insert(draft.source.id.clone(), draft.marks());
            }
            let origin = modeling::prepare_asset(&mut asset, mesh);
            parts.push((asset, origin));
        }
        self.place_mesh_parts(cx, parts, Some([size[0], size[1]]))?;
        self.scene_camera = Some(Camera::architectural(self.editor.scene.room_m, size[2]));
        self.close_photo(cx);
        self.note(
            cx,
            "Placed the floor and three walls. Save scene to keep this room.",
        );
        Ok(())
    }

    fn close_photo(&mut self, cx: &mut Cx) {
        self.room_photo = None;
        self.view
            .widget(cx, ids!(room_photo_panel))
            .set_visible(cx, false);
        self.view
            .widget(cx, ids!(modeling_body))
            .set_visible(cx, true);
        self.view
            .widget(cx, ids!(modeling_header))
            .set_visible(cx, true);
        self.sync(cx);
        self.view.redraw(cx);
    }

    pub(super) fn photo_event(&mut self, cx: &mut Cx, event: &Event, scope: &mut Scope) {
        let panel = self.view.widget(cx, ids!(room_photo_panel));
        let actions = cx.capture_actions(|cx| panel.handle_event(cx, event, scope));
        if self.view.button(cx, ids!(photo_cancel)).clicked(&actions)
            || matches!(event, Event::KeyDown(k) if k.key_code == KeyCode::Escape)
        {
            self.close_photo(cx);
            self.show_shortcuts(cx);
            return;
        }
        if self.view.button(cx, ids!(photo_place)).clicked(&actions) {
            if let Err(error) = self.add_photo_shell(cx) {
                self.view.label(cx, ids!(photo_error)).set_text(cx, &error);
            }
            return;
        }
        if self.view.button(cx, ids!(photo_back)).clicked(&actions) {
            self.room_photo.as_mut().unwrap().corners.pop();
            self.photo_preview(cx);
            return;
        }
        let fields = [
            ids!(photo_width) as &[LiveId],
            ids!(photo_depth),
            ids!(photo_height),
        ];
        if fields
            .iter()
            .any(|id| self.view.text_input(cx, id).changed(&actions).is_some())
        {
            self.view.label(cx, ids!(photo_error)).set_text(cx, "");
        }
        if fields
            .iter()
            .any(|id| self.view.text_input(cx, id).returned(&actions).is_some())
        {
            self.photo_preview(cx);
        }
        let area = self
            .view
            .widget(cx, ids!(photo_source.video_area.frame_image))
            .area();
        if let Hit::FingerDown(e) = event.hits(cx, area) {
            let rect = area.rect(cx);
            let draft = self.room_photo.as_mut().unwrap();
            if e.is_primary_hit() && draft.corners.len() < 4 && rect.size.x > 0. && rect.size.y > 0.
            {
                draft.corners.push([
                    ((e.abs.x - rect.pos.x) / rect.size.x).clamp(0., 1.),
                    ((e.abs.y - rect.pos.y) / rect.size.y).clamp(0., 1.),
                ]);
                self.photo_preview(cx);
            }
        }
    }
}
