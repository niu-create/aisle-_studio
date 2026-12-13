use super::{gpu::ModelViewportWidgetExt, i18n, project, Asset, Revision, SceneEditorPane};
use dorobot_studio_core::survey::{
    templates::{AssetTemplate, RoomTemplate},
    Survey,
};
use dorobot_studio_plugin::*;

pub(super) const LABELS: [&str; 4] = ["Four-legged table", "Box", "Bottle cap", "Open-front room"];
const WALL_COLLECTION: &str = "Template room walls";

enum Model {
    Asset(Asset),
    Room(RoomTemplate),
}

impl SceneEditorPane {
    pub(super) fn localize_template_form(&self, cx: &mut Cx) {
        let list = self.view.drop_down(cx, ids!(template_kind));
        let selected = list.selected_item().min(LABELS.len() - 1);
        list.set_labels(cx, i18n::tr_list(&LABELS));
        list.set_selected_item(cx, selected);
        self.template_labels(cx, selected);
    }

    fn template_labels(&self, cx: &mut Cx, index: usize) {
        let length = match index {
            2 => "Diameter (mm)",
            3 => "Inside length (mm)",
            _ => "Length (mm)",
        };
        let width = if index == 3 {
            "Inside width (mm)"
        } else {
            "Width (mm)"
        };
        let height = match index {
            0 => "Table height (mm)",
            3 => "Wall height (mm)",
            _ => "Height (mm)",
        };
        for (id, label) in [
            (ids!(template_label_x) as &[LiveId], length),
            (ids!(template_label_y), width),
            (ids!(template_label_z), height),
            (
                ids!(template_label_mass),
                if index == 1 {
                    "Mass (g, optional)"
                } else {
                    "Mass (g)"
                },
            ),
        ] {
            self.view.label(cx, id).set_text(cx, &i18n::tr(label));
        }
        self.view
            .widget(cx, ids!(template_y_row))
            .set_visible(cx, index != 2);
        self.view
            .widget(cx, ids!(template_table_rows))
            .set_visible(cx, index == 0);
        self.view
            .widget(cx, ids!(template_mass_row))
            .set_visible(cx, index == 1 || index == 2);
        self.view.button(cx, ids!(template_place)).set_text(
            cx,
            &i18n::tr(if index == 3 {
                "Apply room"
            } else {
                "Place in scene"
            }),
        );
    }

    pub(super) fn set_template_defaults(&mut self, cx: &mut Cx, index: usize) {
        self.template_labels(cx, index);
        let defaults = match index {
            1 => ["50", "40", "30", "20"],
            2 => ["28", "", "12", "2"],
            3 => ["6000", "4000", "2600", ""],
            _ => ["1200", "600", "750", ""],
        };
        for (id, value) in [
            ids!(template_x) as &[LiveId],
            ids!(template_y),
            ids!(template_z),
            ids!(template_mass),
        ]
        .into_iter()
        .zip(defaults)
        {
            self.view.text_input(cx, id).set_text(cx, value);
        }
        self.view
            .text_input(cx, ids!(template_slab))
            .set_text(cx, "");
        self.view
            .text_input(cx, ids!(template_leg))
            .set_text(cx, "");
        self.reset_template_preview(cx);
    }

    fn reset_template_preview(&mut self, cx: &mut Cx) {
        self.view
            .widget(cx, ids!(template_tile))
            .set_visible(cx, false);
        self.view
            .button(cx, ids!(template_place))
            .set_enabled(cx, false);
        self.view.label(cx, ids!(template_status)).set_text(cx, "");
        self.view.redraw(cx);
    }

    fn read_template(&self, cx: &Cx, index: usize) -> Result<Model, String> {
        let x = self.number(
            cx,
            ids!(template_x),
            if index == 2 { "diameter" } else { "length" },
        )?;
        let z = self.number(cx, ids!(template_z), "height")?;
        let optional = |id, label| {
            if self.text(cx, id).is_empty() {
                Ok(None)
            } else {
                self.number(cx, id, label).map(Some)
            }
        };
        let form = if index == 2 {
            AssetTemplate::Cap {
                diameter_mm: x,
                height_mm: z,
                mass_g: self.number(cx, ids!(template_mass), "mass")?,
            }
        } else {
            let size_mm = [x, self.number(cx, ids!(template_y), "width")?, z];
            match index {
                0 => AssetTemplate::Table {
                    size_mm,
                    thickness_mm: optional(ids!(template_slab), "tabletop thickness")?,
                    leg_mm: optional(ids!(template_leg), "leg width")?,
                },
                1 => AssetTemplate::Box {
                    size_mm,
                    mass_g: optional(ids!(template_mass), "mass")?,
                },
                3 => {
                    return RoomTemplate::build(size_mm)
                        .map(Model::Room)
                        .map_err(|e| e.to_string())
                }
                _ => return Err("Choose a model template".into()),
            }
        };
        form.build(&i18n::tr(LABELS[index]))
            .map(Model::Asset)
            .map_err(|e| e.to_string())
    }

    fn save_template_asset(store: &Survey, mut asset: Asset) -> Result<Asset, String> {
        asset.name = store.unique_asset_name(&asset.name);
        store.save_asset(&asset).map_err(|e| e.to_string())
    }

    fn apply_template_room(&mut self, cx: &mut Cx, room: RoomTemplate) -> Result<(), String> {
        let mut scene = self.editor.scene.clone();
        scene
            .registration
            .check(room.inner_m)
            .map_err(|e| e.to_string())?;
        let store = project();
        let library = store.assets().map_err(|error| error.to_string())?;
        for wall in room.walls {
            let previous = scene.instances.iter_mut().find(|instance| {
                instance.collection.as_deref() == Some(WALL_COLLECTION)
                    && self
                        .pinned
                        .get(&instance.asset)
                        .is_some_and(|asset| asset.category == wall.asset.category)
            });
            let previous_asset = previous
                .as_ref()
                .and_then(|instance| self.pinned.get(&instance.asset));
            let mut draft = wall.asset;
            draft.name = i18n::tr(&draft.name);
            let existing = previous_asset.into_iter().chain(&library).find(|asset| {
                asset.category == draft.category
                    && asset.dimensions == draft.dimensions
                    && asset.physics == draft.physics
                    && asset.geometry == draft.geometry
            });
            let asset = if let Some(existing) = existing {
                existing.clone()
            } else {
                Self::save_template_asset(&store, draft)?
            };
            if let Some(previous) = previous {
                previous.asset = Revision {
                    id: asset.id.clone(),
                    revision: asset.revision,
                };
                previous.position_m = wall.position_m;
                previous.yaw_deg = 0.;
            } else {
                let id = scene
                    .place(&asset, wall.position_m)
                    .map_err(|e| e.to_string())?;
                scene
                    .move_to_collection(&id, Some(WALL_COLLECTION))
                    .map_err(|e| e.to_string())?;
            }
        }
        self.refresh(cx)?;
        scene.room_m = room.floor_m;
        self.asset_placement = None;
        self.scene_camera = None;
        self.commit(cx, scene);
        let status = i18n::tr("Room applied. Save the scene to keep it.");
        self.view
            .label(cx, ids!(template_status))
            .set_text(cx, &status);
        self.note(cx, &status);
        Ok(())
    }

    pub(super) fn template_actions(&mut self, cx: &mut Cx, actions: &Actions) -> bool {
        let list = self.view.drop_down(cx, ids!(template_kind));
        if let Some(index) = list.selected(actions) {
            self.set_template_defaults(cx, index);
            return true;
        }
        if self.view.button(cx, ids!(template_reset)).clicked(actions) {
            self.set_template_defaults(cx, list.selected_item());
            return true;
        }
        if [
            ids!(template_x) as &[LiveId],
            ids!(template_y),
            ids!(template_z),
            ids!(template_mass),
            ids!(template_slab),
            ids!(template_leg),
        ]
        .into_iter()
        .any(|id| self.view.text_input(cx, id).changed(actions).is_some())
        {
            self.reset_template_preview(cx);
        }
        let preview = self
            .view
            .button(cx, ids!(template_preview))
            .clicked(actions);
        let place = self.view.button(cx, ids!(template_place)).clicked(actions);
        if !preview && !place {
            return false;
        }
        let index = list.selected_item();
        let result = self.read_template(cx, index).and_then(|model| {
            if preview {
                let asset = match model {
                    Model::Asset(asset) => asset,
                    Model::Room(room) => room.preview(),
                };
                self.view
                    .widget(cx, ids!(template_tile))
                    .set_visible(cx, true);
                let viewport = self.view.model_viewport(cx, ids!(template_view));
                if let Some(mut viewport) = viewport.borrow_mut() {
                    viewport.show_asset(cx, &asset);
                }
                self.view
                    .button(cx, ids!(template_place))
                    .set_enabled(cx, true);
                let hint = match index {
                    0 => "The tabletop can support other objects.",
                    1 if asset.physics.movable.value => "This box is movable.",
                    1 => "This box stays fixed. Enter a mass to make it movable.",
                    2 => "Round cap with the entered mass.",
                    _ => "Three walls and an open front. Dimensions are measured inside.",
                };
                self.view
                    .label(cx, ids!(template_status))
                    .set_text(cx, &i18n::tr(hint));
                self.view.redraw(cx);
            } else {
                match model {
                    Model::Room(room) => self.apply_template_room(cx, room)?,
                    Model::Asset(asset) => {
                        let saved = Self::save_template_asset(&project(), asset)?;
                        self.refresh(cx)?;
                        let index = self
                            .catalog
                            .iter()
                            .position(|a| a.id == saved.id)
                            .ok_or("The new model is missing from the asset library")?;
                        self.arm_asset_placement(cx, index);
                        self.view
                            .label(cx, ids!(template_status))
                            .set_text(cx, &i18n::tr("Model added to the asset library."));
                    }
                }
            }
            Ok(())
        });
        if let Err(error) = result {
            if preview {
                self.reset_template_preview(cx);
            }
            self.view
                .label(cx, ids!(template_status))
                .set_text(cx, &i18n::tr(&error));
            self.view.redraw(cx);
        }
        true
    }
}
