use dorobot_studio_core::{
    api::aisle::Robot,
    runtime,
    survey::{
        asset::Asset,
        scene::{
            validation::Support,
            viewport::{Camera, Viewport, HEIGHT, WIDTH},
            Revision, Scene,
        },
        task::{task_name_from_path, BoundTask, SavedTask, SceneGoal},
        Survey,
    },
    widgets::video_player::VideoPlayerWidgetRefExt,
};
use dorobot_studio_plugin::{
    makepad_platform::file_dialogs::{FileDialog, FileDialogAction},
    *,
};
use std::{collections::HashMap, path::PathBuf};

const TASK_SAVE_AS: LiveId = live_id!(aisle_task_save_as);
const TASK_OPEN_FILE: LiveId = live_id!(aisle_task_open_file);

script_mod! {
    use mod.prelude.widgets.*
    use mod.widgets.*
    mod.widgets.TaskBindingBase = #(TaskBinding::register_widget(vm))
    let Row = View{width:Fill height:Fit flow:Right spacing:8 align:Align{y:0.5}}
    let LabelLine = Label{width:Fill max_lines:4}
    let Tool = mod.widgets.ux.ToolButton{}
    mod.widgets.TaskBinding = set_type_default() do mod.widgets.TaskBindingBase{
        width:Fill height:Fill flow:Down spacing:9
        // First-class Task Library bar (Open / New / Save / Save As / Delete parity with Scene Library)
        Row{
            task_library := AisleChoice{width:Fill draw_text +:{max_lines:1 text_overflow:Ellipsis}}
            open_task_file := Tool{text:"Open…"}
            new_task := Tool{text:"New"}
            save_task := Tool{text:"Save"}
            save_task_as := Tool{text:"Save As…"}
            delete_task := Tool{text:"Delete"}
        }
        // Scene Library selector bar (disambiguated names, version navigation)
        Row{
            library := AisleChoice{width:Fill draw_text +:{max_lines:1 text_overflow:Ellipsis}}
            reload_library := Tool{text:"Reload scenes"}
            earlier_scene := Tool{text:"Earlier revision"}
            later_scene := Tool{text:"Later revision"}
        }
        scene_label := LabelLine{}
        View{width:Fill height:Fill flow:Right spacing:12
            View{width:Fill height:Fill flow:Overlay
                empty_scene := mod.widgets.ux.Card{visible:false width:Fill height:Fill padding:24 spacing:10 flow:Down align:Align{x:0.5 y:0.5} draw_bg +:{light:mod.widgets.ux.LIGHT border_radius:6.0}
                    Label{width:Fit text:"No saved room yet" draw_text +:{text_style:mod.widgets.ux.FONT_BOLD{font_size:15}}}
                    Label{width:Fit max_lines:3 text:"Create or open a scene in Scene editor and save a revision to bind a task."}
                    open_scene_btn := mod.widgets.ux.PrimaryButton{height:40 text:"Open Scene"}
                }
                viewport := VideoPlayer{width:Fill height:Fill}
            }
            binding_inspector := ScrollYView{width:340 height:Fill flow:Down spacing:5 padding:Inset{right:8 bottom:8}
                scroll_bars +:{scroll_bar_y +:{bar_size:8.0 bar_side_margin:2.0}}
                LabelLine{text:"Task name"}
                task_name := TextInput{width:Fill height:32 padding:Inset{left:8 right:8 top:4 bottom:4}}
                instruction_label := LabelLine{text:"Task instruction"}
                bound_instruction := TextInput{width:Fill height:64 is_multiline:true padding:Inset{left:8 right:8 top:5 bottom:5}}
                LabelLine{text:"Success criteria (optional, one per line)"}
                bound_criteria := TextInput{width:Fill height:66 is_multiline:true padding:Inset{left:8 right:8 top:5 bottom:5}}
                target_fields := View{width:Fill height:Fit flow:Down spacing:4
                    LabelLine{text:"Target object (optional)"}
                    pickup := AisleChoice{width:Fill draw_text +:{max_lines:1 text_overflow:Ellipsis}}
                    LabelLine{text:"Target surface (optional)"}
                    placement := AisleChoice{width:Fill draw_text +:{max_lines:1 text_overflow:Ellipsis}}
                }
                drop_point := View{width:Fill height:Fit flow:Down spacing:4
                    offset_label := LabelLine{text:"Drop point from surface center · X Y (cm)"}
                    drop_offset := TextInput{width:Fill height:32 text:"0 0"}
                    point_info := LabelLine{}
                }
                LabelLine{text:"Evidence video trace"}
                Row{
                    task_record_video := Tool{width:Fill text:"Video trace · On"}
                    task_video_fps := Tool{width:Fit text:"20 fps"}
                }
                selection := LabelLine{}
            }
        }
        result := LabelLine{}
        Row{
            activate := mod.widgets.ux.PrimaryButton{text:"Use this task"}
            continue_controller := mod.widgets.ux.PrimaryButton{visible:false text:"Continue to Controller"}
        }
    }
}

#[derive(Script, ScriptHook, Widget)]
pub struct TaskBinding {
    #[deref]
    view: View,
    #[rust]
    saved_tasks: Vec<SavedTask>,
    #[rust]
    current_task: SavedTask,
    #[rust]
    saved: Vec<Scene>,
    #[rust]
    scene: Option<Scene>,
    #[rust]
    assets: HashMap<Revision, Asset>,
    #[rust]
    pickup: Option<String>,
    #[rust]
    placement: Option<Support>,
    #[rust]
    pickup_choices: Vec<(String, String)>,
    #[rust]
    supports: Vec<(String, Support)>,
    #[rust]
    loaded: bool,
    #[rust]
    robot: Option<Robot>,
    #[rust]
    applied_lang_rev: u64,
    #[rust]
    task_file_path: Option<PathBuf>,
    #[rust]
    pending_video_sync: Option<(bool, u32)>,
    /// The workbench's video-trace setting as this form last saw it, and the robot it was for,
    /// to tell a switch flipped on the Run inspector or the Controller tab from a value that
    /// was simply already there.
    #[rust]
    seen_workbench_video: Option<(Robot, bool, u32)>,
}

fn project() -> Survey {
    Survey::new(runtime::user_data().join("aisle/survey"))
}

// A dropdown edits the first entry of an ordered task. Merely displaying the
// form must not discard other entries or hints the dropdown cannot represent.
fn choose_primary<T: Clone>(
    targets: &mut Vec<String>,
    choices: &[(String, T)],
    index: usize,
) -> Option<T> {
    let Some((name, value)) = index.checked_sub(1).and_then(|i| choices.get(i)) else {
        targets.clear();
        return None;
    };
    if let Some(i) = targets.iter().position(|n| n.eq_ignore_ascii_case(name)) {
        targets.swap(0, i);
    } else if let Some(first) = targets.first_mut() {
        first.clone_from(name);
    } else {
        targets.push(name.clone());
    }
    Some(value.clone())
}

// SavedTask only contains the editable fields. Carry forward extra recipe
// settings from the same active binding, never from a different task.
fn bound_parameters(p: &Survey, draft: &SavedTask) -> Option<serde_json::Value> {
    let source = p.active_task_source_for(&draft.robot).ok()?;
    if source.as_deref().is_some_and(|id| id != draft.id.as_str()) {
        return None;
    }
    let (_, path) = p.active_task_for(&draft.robot).ok()??;
    let active: BoundTask = serde_json::from_slice(&std::fs::read(path).ok()?).ok()?;
    let SceneGoal::General { target_objects, target_surfaces, mut parameters } = active.goal else {
        return None;
    };
    let same_scene = active.scene.reference() == draft.scene;
    if (source.is_none() && !same_scene) || active.instruction != draft.instruction
        || target_objects != draft.target_objects || target_surfaces != draft.target_surfaces
    {
        return None;
    }
    let fields = parameters.as_object_mut()?;
    if !same_scene {
        fields.remove("pickup_instance");
        fields.remove("placement_instance");
    }
    Some(parameters)
}

/// Whether the workbench's video-trace setting, seen as `now`, was switched by the operator
/// since it was last seen as `before`. A first look is not a switch, and neither is another
/// robot: selecting a robot brings in that robot's own saved setup, which nobody chose for the
/// task shown in the form.
fn video_trace_switched(before: Option<(Robot, bool, u32)>, now: (Robot, bool, u32)) -> bool {
    before.is_some_and(|seen| seen.0 == now.0 && seen != now)
}

/// Disambiguate colliding scene names (e.g. legacy duplicates on disk) so dropdown items
/// are always distinguishable by revision and short ID.
pub fn disambiguated_scene_labels(scenes: &[Scene]) -> Vec<String> {
    let mut counts: HashMap<String, usize> = HashMap::new();
    for s in scenes {
        *counts.entry(s.name.trim().to_lowercase()).or_insert(0) += 1;
    }
    scenes
        .iter()
        .map(|s| {
            let dup = counts
                .get(&s.name.trim().to_lowercase())
                .copied()
                .unwrap_or(0)
                > 1;
            if dup {
                let short_id = s
                    .id
                    .strip_prefix("scene-")
                    .unwrap_or(&s.id)
                    .chars()
                    .take(6)
                    .collect::<String>();
                format!(
                    "{} · v{} · {} obj ({})",
                    s.name,
                    s.revision,
                    s.instances.len(),
                    short_id
                )
            } else {
                format!("{} · v{}", s.name, s.revision)
            }
        })
        .collect()
}

fn disambiguated_task_labels(tasks: &[SavedTask]) -> Vec<String> {
    let mut counts: HashMap<String, usize> = HashMap::new();
    for t in tasks {
        *counts.entry(t.name.trim().to_lowercase()).or_insert(0) += 1;
    }
    tasks
        .iter()
        .map(|t| {
            let dup = counts
                .get(&t.name.trim().to_lowercase())
                .copied()
                .unwrap_or(0)
                > 1;
            if dup {
                let short_id = t
                    .id
                    .strip_prefix("task-")
                    .unwrap_or(&t.id)
                    .chars()
                    .take(6)
                    .collect::<String>();
                format!("{} · v{} ({})", t.name, t.revision, short_id)
            } else {
                format!("{} · v{}", t.name, t.revision)
            }
        })
        .collect()
}

impl TaskBinding {
    fn note(&self, cx: &mut Cx, m: &str) {
        self.view.label(cx, ids!(result)).set_text(cx, m);
    }

    fn sanitize_filename(raw: &str, fallback: &str) -> String {
        let cleaned: String = raw
            .trim()
            .chars()
            .map(|c| match c {
                '/' | '\\' | ':' | '*' | '?' | '"' | '<' | '>' | '|' => '-',
                c if c.is_control() => ' ',
                c => c,
            })
            .collect();
        let trimmed = cleaned.trim().trim_matches('.');
        if trimmed.is_empty() {
            fallback.to_owned()
        } else {
            trimmed.to_owned()
        }
    }

    fn open_save_task_dialog(&self, cx: &mut Cx) {
        let typed = self.view.text_input(cx, ids!(task_name)).text();
        let base = if typed.trim().is_empty() {
            self.current_task.name.as_str()
        } else {
            typed.trim()
        };
        let stem = Self::sanitize_filename(base, "Untitled task");
        let filename = if stem.ends_with(".task.json") || stem.ends_with(".json") {
            stem
        } else {
            format!("{stem}.task.json")
        };
        cx.open_save_file_dialog(
            FileDialog::new()
                .set_id(TASK_SAVE_AS)
                .set_title("Save task as".into())
                .set_filename(filename)
                .add_filter("AISLE Task".into(), vec!["json".into()]),
        );
    }

    fn open_task_file_dialog(&self, cx: &mut Cx) {
        cx.open_select_file_dialog(
            FileDialog::new()
                .set_id(TASK_OPEN_FILE)
                .set_title("Open task file".into())
                .add_filter("AISLE Task".into(), vec!["json".into()]),
        );
    }

    fn sync_video_controls(&self, cx: &mut Cx) {
        let zh = dorobot_studio_core::i18n::language() == dorobot_studio_core::i18n::Language::Chinese;
        let on = self.current_task.record_video;
        let fps = self.current_task.video_fps.clamp(1, 60);
        let toggle_label = match (zh, on) {
            (true, true) => "视频轨迹 · 开启",
            (true, false) => "视频轨迹 · 关闭",
            (false, true) => "Video trace · On",
            (false, false) => "Video trace · Off",
        };
        self.view
            .button(cx, ids!(task_record_video))
            .set_text(cx, toggle_label);
        dorobot_studio_core::ui::frame::sync_nav_button(
            cx,
            &self.view.widget(cx, ids!(task_record_video)),
            on,
            dorobot_studio_core::ui::frame::light_mode(),
        );
        self.view
            .button(cx, ids!(task_video_fps))
            .set_text(cx, &format!("{fps} fps"));
        dorobot_studio_core::ui::frame::set_button_enabled(
            cx,
            &self.view.widget(cx, ids!(task_video_fps)),
            on,
        );
    }

    fn load_task_into_form(&mut self, cx: &mut Cx, task: SavedTask) {
        self.view
            .text_input(cx, ids!(task_name))
            .set_text(cx, &task.name);
        self.view
            .text_input(cx, ids!(bound_instruction))
            .set_text(cx, &task.instruction);
        self.view
            .text_input(cx, ids!(bound_criteria))
            .set_text(cx, &task.success_criteria.join("\n"));
        let [x,y] = task.placement_offset_m.unwrap_or_default();
        self.view.text_input(cx, ids!(drop_offset)).set_text(cx, &format!("{} {}", x*100., y*100.));
        self.current_task = task;
        self.sync_video_controls(cx);
    }

    /// Save, or Save As, the task in the form. The Save buttons and Cmd/Ctrl+S share this path.
    fn save_task_or_dialog(&mut self, cx: &mut Cx, save_as: bool) -> Result<(), String> {
        let interactive = std::env::var_os("DOROBOT_UX_REPORT").is_none();
        let mut draft = self.collect_draft_from_form(cx)?;
        let is_untitled_new = draft.revision == 0
            && self.task_file_path.is_none()
            && (draft.name.is_empty()
                || draft.name.starts_with("Untitled task")
                || draft.name.starts_with("New task"));
        if interactive && (save_as || is_untitled_new) {
            self.open_save_task_dialog(cx);
            return Ok(());
        }
        let p = project();
        let mut auto_numbered = false;
        if save_as {
            let desired = draft.name.trim().to_owned();
            let unique = p.unique_task_name(&desired);
            if unique != desired {
                auto_numbered = true;
            }
            draft.name = unique;
        }
        let saved = p.save_task_doc(&draft, save_as).map_err(|e| {
            let raw = e.to_string();
            if raw.contains("already exists")
                && dorobot_studio_core::i18n::language()
                    == dorobot_studio_core::i18n::Language::Chinese
            {
                format!(
                    "已存在同名任务「{}」，禁止重名。请修改名称后再保存，或点「另存为」自动编号。",
                    draft.name.trim()
                )
            } else {
                raw
            }
        })?;
        if save_as {
            self.task_file_path = None;
        } else if let Some(path) = self.task_file_path.clone() {
            let _ = p.export_task_file(&saved, &path);
        }
        self.saved_tasks = p.saved_tasks().map_err(|e| e.to_string())?;
        self.pending_video_sync = Some((saved.record_video, saved.video_fps));
        let msg = if dorobot_studio_core::i18n::language()
            == dorobot_studio_core::i18n::Language::Chinese
        {
            if auto_numbered {
                format!(
                    "已另存为任务「{}」（原名已存在，已自动编号）· v{}",
                    saved.name, saved.revision
                )
            } else if let Some(path) = &self.task_file_path {
                format!("已保存任务「{}」· v{} ({})", saved.name, saved.revision, path.display())
            } else {
                format!("已保存任务「{}」· v{}", saved.name, saved.revision)
            }
        } else if auto_numbered {
            format!(
                "Saved task copy '{}' (auto-numbered) · v{}",
                saved.name, saved.revision
            )
        } else if let Some(path) = &self.task_file_path {
            format!("Saved task '{}' · v{} ({})", saved.name, saved.revision, path.display())
        } else {
            format!("Saved task '{}' · v{}", saved.name, saved.revision)
        };
        self.load_task_into_form(cx, saved);
        self.sync_task_library_dropdown(cx);
        self.note(cx, &msg);
        Ok(())
    }

    fn save_task_to_file(&mut self, cx: &mut Cx, path: &std::path::Path) -> Result<(), String> {
        let p = project();
        let mut draft = self.collect_draft_from_form(cx)?;
        let derived = task_name_from_path(path);
        draft.name = derived;
        if draft.instruction.is_empty() {
            return Err("Enter a task instruction before saving".into());
        }
        let same_doc = !draft.id.is_empty()
            && self
                .saved_tasks
                .iter()
                .any(|t| t.id == draft.id && t.name.eq_ignore_ascii_case(&draft.name));
        let save_as = !same_doc && draft.revision > 0;
        let existing_id = if save_as { "" } else { draft.id.as_str() };
        let existing = p.saved_tasks().unwrap_or_default();
        if existing
            .iter()
            .any(|t| t.id != existing_id && t.name.eq_ignore_ascii_case(&draft.name))
        {
            draft.name = p.unique_task_name(&draft.name);
        }
        let saved = p
            .save_task_doc(&draft, save_as)
            .map_err(|e| e.to_string())?;
        p.export_task_file(&saved, path)
            .map_err(|e| e.to_string())?;
        self.task_file_path = Some(path.to_path_buf());
        self.saved_tasks = p.saved_tasks().map_err(|e| e.to_string())?;
        self.pending_video_sync = Some((saved.record_video, saved.video_fps));
        let msg = if dorobot_studio_core::i18n::language()
            == dorobot_studio_core::i18n::Language::Chinese
        {
            format!("已保存任务「{}」至 {}", saved.name, path.display())
        } else {
            format!("Saved task '{}' to {}", saved.name, path.display())
        };
        self.load_task_into_form(cx, saved);
        self.sync_task_library_dropdown(cx);
        self.note(cx, &msg);
        Ok(())
    }

    fn open_task_from_file(&mut self, cx: &mut Cx, path: &std::path::Path) -> Result<(), String> {
        let p = project();
        let imported = p.import_task_file(path).map_err(|e| e.to_string())?;
        self.saved_tasks = p.saved_tasks().map_err(|e| e.to_string())?;
        self.task_file_path = Some(path.to_path_buf());
        self.pending_video_sync = Some((imported.record_video, imported.video_fps));
        let scene_pin = imported.scene.clone();
        self.pickup = None;
        self.placement = None;
        let msg = if dorobot_studio_core::i18n::language()
            == dorobot_studio_core::i18n::Language::Chinese
        {
            format!("已打开任务「{}」（{}）", imported.name, path.display())
        } else {
            format!("Opened task '{}' from {}", imported.name, path.display())
        };
        self.load_task_into_form(cx, imported);
        self.sync_task_library_dropdown(cx);
        if let Some(pin) = scene_pin {
            let _ = self.open(cx, &pin);
        } else {
            self.sync(cx);
        }
        self.note(cx, &msg);
        Ok(())
    }

    fn sync_task_library_dropdown(&self, cx: &mut Cx) {
        let dd = self.view.drop_down(cx, ids!(task_library));
        if self.saved_tasks.is_empty() {
            dd.set_labels(
                cx,
                vec![dorobot_studio_core::i18n::tr("No saved tasks")],
            );
            dd.set_selected_item(cx, 0);
            dd.set_disabled(cx, true);
        } else {
            dd.set_labels(cx, disambiguated_task_labels(&self.saved_tasks));
            let idx = self
                .saved_tasks
                .iter()
                .position(|t| t.id == self.current_task.id)
                .unwrap_or(0);
            dd.set_selected_item(cx, idx);
            dd.set_disabled(cx, false);
        }
        dorobot_studio_core::ui::frame::set_button_enabled(
            cx,
            &self.view.widget(cx, ids!(delete_task)),
            !self.current_task.id.is_empty() && self.current_task.revision > 0,
        );
    }

    fn refresh(&mut self, cx: &mut Cx, preferred: Option<Revision>) -> Result<(), String> {
        let p = project();
        let _ = p.ensure_default_scenes();
        let _ = p.ensure_default_tasks();
        self.saved = p.scenes().map_err(|e| e.to_string())?;
        self.saved_tasks = p.saved_tasks().map_err(|e| e.to_string())?;

        let library = self.view.drop_down(cx, ids!(library));
        if self.saved.is_empty() {
            library.set_labels(cx, vec![dorobot_studio_core::i18n::tr("No saved scenes")]);
            library.set_selected_item(cx, 0);
            library.set_disabled(cx, true);
        } else {
            library.set_labels(cx, disambiguated_scene_labels(&self.saved));
            library.set_disabled(cx, false);
        }

        let active = p
            .active_task_for(self.robot.unwrap_or(Robot::Nano).name())
            .map_err(|e| e.to_string())?
            .map(|(_, f)| {
                std::fs::read(f).map_err(|e| e.to_string()).and_then(|b| {
                    serde_json::from_slice::<BoundTask>(&b).map_err(|e| e.to_string())
                })
            })
            .transpose()?;

        if !self.loaded {
            let source = p.active_task_source_for(self.robot.unwrap_or(Robot::Nano).name()).map_err(|e| e.to_string())?;
            let selected = if let Some(bound) = &active {
                source.as_ref().and_then(|id| self.saved_tasks.iter().find(|task| &task.id == id))
                    .or_else(|| self.saved_tasks.iter().find(|task| task.scene == bound.scene.reference() && task.instruction == bound.instruction && task.placement_offset_m == bound.placement_offset_m))
            } else { self.saved_tasks.first() };
            if let Some(first_task) = selected.cloned() {
                self.load_task_into_form(cx, first_task);
            } else {
                let mut draft = SavedTask::default();
                draft.robot = self.robot.unwrap_or(Robot::Nano).name().to_owned();
                if let Some(a) = &active {
                    draft.instruction = a.instruction.clone();
                    draft.success_criteria = a.success_criteria.clone();
                    draft.scene = a.scene.reference();
                    draft.placement_offset_m = a.placement_offset_m;
                    draft.record_video = a.record_video;
                    draft.video_fps = a.video_fps;
                    if let SceneGoal::General {target_objects,target_surfaces,..} = &a.goal {
                        draft.target_objects.clone_from(target_objects);
                        draft.target_surfaces.clone_from(target_surfaces);
                    }
                }
                self.load_task_into_form(cx, draft);
            }
        }
        self.sync_task_library_dropdown(cx);

        let preferred = preferred
            .or_else(|| {
                self.scene.as_ref().and_then(|s| {
                    self.saved
                        .iter()
                        .find(|latest| s.id == latest.id)
                        .and_then(Scene::reference)
                })
            })
            .or_else(|| active.as_ref().and_then(|a| a.scene.reference()))
            .or_else(|| self.current_task.scene.clone())
            .or_else(|| self.saved.first().and_then(Scene::reference));

        if let Some(t) = active
            .as_ref()
            .filter(|t| Some(&t.scene.id) == preferred.as_ref().map(|p| &p.id))
        {
            if let SceneGoal::Pickup { pickup, placement } = &t.goal {
                if !self.loaded
                    || self.pickup.is_none()
                    || self.scene.as_ref().map(|s| &s.id) != Some(&t.scene.id)
                {
                    self.pickup = Some(pickup.clone());
                    self.placement = Some(placement.clone());
                }
            }
        }

        self.loaded = true;
        self.view
            .widget(cx, ids!(continue_controller))
            .set_visible(cx, false);
        if let Some(pin) = preferred {
            self.view.widget(cx, ids!(empty_scene)).set_visible(cx, false);
            self.view.widget(cx, ids!(viewport)).set_visible(cx, true);
            self.open(cx, &pin)?;
        } else {
            self.scene = None;
            self.view.widget(cx, ids!(empty_scene)).set_visible(cx, true);
            self.view.widget(cx, ids!(viewport)).set_visible(cx, false);
            self.view.label(cx, ids!(scene_label)).set_text(
                cx,
                &dorobot_studio_core::i18n::tr("No saved scenes in this project"),
            );
            self.view.label(cx, ids!(selection)).set_text(cx, "");
            for id in [
                ids!(earlier_scene) as &[LiveId],
                ids!(later_scene),
                ids!(activate),
            ] {
                dorobot_studio_core::ui::frame::set_button_enabled(
                    cx,
                    &self.view.widget(cx, id),
                    false,
                );
            }
            for (id, placeholder) in [
                (ids!(pickup) as &[LiveId], "No saved scene"),
                (ids!(placement), "No saved scene"),
            ] {
                let dd = self.view.drop_down(cx, id);
                dd.set_labels(cx, vec![dorobot_studio_core::i18n::tr(placeholder)]);
                dd.set_selected_item(cx, 0);
                dd.set_disabled(cx, true);
            }
            self.note(
                cx,
                &dorobot_studio_core::i18n::tr("Save a room in Scene editor first"),
            );
        }
        Ok(())
    }

    fn open(&mut self, cx: &mut Cx, pin: &Revision) -> Result<(), String> {
        let p = project();
        let s = p.scene_revision(pin).map_err(|e| e.to_string())?;
        let same = self.scene.as_ref().is_some_and(|old| old.id == s.id);
        if self.scene.is_some() && !same {
            self.pickup = None;
            self.placement = None;
        }
        self.assets = p.pinned_assets(&s).map_err(|e| e.to_string())?;
        self.pickup_choices.clear();
        self.supports.clear();
        for i in &s.instances {
            let Some(asset) = self.assets.get(&i.asset) else {
                continue;
            };
            // Offer ALL scene objects as optional targets (not restricted to a single demo!)
            self.pickup_choices.push((i.name.clone(), i.id.clone()));
            for surface in &asset.geometry.surfaces {
                self.supports.push((
                    format!("{} / {}", i.name, surface.name),
                    Support {
                        instance: i.id.clone(),
                        surface: surface.name.clone(),
                    },
                ));
            }
        }
        // Auto-match saved task target hints if present
        if self.pickup.is_none() {
            if let Some(first_target) = self.current_task.target_objects.first() {
                if let Some((_, id)) = self
                    .pickup_choices
                    .iter()
                    .find(|(n, _)| n.eq_ignore_ascii_case(first_target))
                {
                    self.pickup = Some(id.clone());
                }
            }
        }
        if self.placement.is_none() {
            if let Some(first_surf) = self.current_task.target_surfaces.first() {
                if let Some((_, sup)) = self
                    .supports
                    .iter()
                    .find(|(l, _)| l.eq_ignore_ascii_case(first_surf))
                {
                    self.placement = Some(sup.clone());
                }
            }
        }

        let library_index = self.saved.iter().position(|v| v.id == s.id).unwrap_or(0);
        self.view
            .drop_down(cx, ids!(library))
            .set_selected_item(cx, library_index);
        dorobot_studio_core::ui::frame::set_button_enabled(
            cx,
            &self.view.widget(cx, ids!(earlier_scene)),
            s.revision > 1,
        );
        dorobot_studio_core::ui::frame::set_button_enabled(
            cx,
            &self.view.widget(cx, ids!(later_scene)),
            self.saved
                .get(library_index)
                .is_some_and(|t| t.revision > s.revision),
        );
        self.scene = Some(s);
        self.sync_scene_label(cx);
        self.sync(cx);
        Ok(())
    }

    fn sync_scene_label(&self, cx: &mut Cx) {
        let Some(s) = &self.scene else { return };
        let text = if dorobot_studio_core::i18n::language()
            == dorobot_studio_core::i18n::Language::Chinese
        {
            format!("{} · 版本 {} · {} 个实例", s.name, s.revision, s.instances.len())
        } else {
            format!("{} · revision {} · {} instances", s.name, s.revision, s.instances.len())
        };
        self.view.label(cx, ids!(scene_label)).set_text(cx, &text);
    }

    fn sync(&self, cx: &mut Cx) {
        let Some(s) = &self.scene else { return };
        let pick = self
            .pickup_choices
            .iter()
            .position(|(_, id)| Some(id) == self.pickup.as_ref());
        let place = self
            .supports
            .iter()
            .position(|(_, link)| Some(link) == self.placement.as_ref());
        let none_lbl = dorobot_studio_core::i18n::tr("None (optional)");
        for (id, names, selection) in [
            (
                ids!(pickup) as &[LiveId],
                self.pickup_choices
                    .iter()
                    .map(|x| x.0.clone())
                    .collect::<Vec<_>>(),
                pick,
            ),
            (
                ids!(placement),
                self.supports.iter().map(|x| x.0.clone()).collect(),
                place,
            ),
        ] {
            let chooser = self.view.drop_down(cx, id);
            chooser.set_disabled(cx, names.is_empty());
            chooser.set_labels(cx, std::iter::once(none_lbl.clone()).chain(names).collect());
            chooser.set_selected_item(cx, selection.map_or(0, |n| n + 1));
        }

        let (objects, surfaces) = self.target_lists();
        let display = |names: &[String]| {
            if names.is_empty() { none_lbl.clone() } else { names.join(" → ") }
        };
        let picked = display(&objects);
        let support = display(&surfaces);
        let lang = dorobot_studio_core::i18n::language();
        let sel_text = if lang == dorobot_studio_core::i18n::Language::Chinese {
            format!("目标物体 · {picked}\n目标表面 · {support}")
        } else {
            format!("Target object · {picked}\nTarget surface · {support}")
        };
        self.view.label(cx, ids!(selection)).set_text(cx, &sel_text);

        self.sync_activate(cx);

        let cam = if self.pickup.is_some() || self.placement.is_some() {
            Camera::task_view(
                s,
                &self.assets,
                self.pickup.as_deref(),
                self.placement.as_ref().map(|p| p.instance.as_str()),
            )
        } else {
            Camera::new(s.room_m, false)
        };
        let mut frame = Viewport::render_bindings(
            s,
            &self.assets,
            cam,
            self.pickup.as_deref(),
            self.placement.as_ref(),
        );
        let nano = self.robot == Some(Robot::Nano);
        self.view.widget(cx, ids!(drop_point)).set_visible(cx, nano);
        if nano {
            let chinese = lang == dorobot_studio_core::i18n::Language::Chinese;
            self.view.label(cx, ids!(offset_label)).set_text(cx, if chinese { "放置点 · 距桌面中心 X Y（厘米，沿桌面轴）" } else { "Drop point from surface center · X Y (cm)" });
            let pin = |id: &str| {
                let inst = s.instances.iter().find(|i| i.id == id)?;
                Some((inst,self.assets.get(&inst.asset)?))
            };
            let world = |inst: &dorobot_studio_core::survey::scene::Instance, [x,y,z]: [f64;3]| {
                let (sn,cs) = inst.yaw_deg.to_radians().sin_cos();
                [inst.position_m[0]+cs*x-sn*y,inst.position_m[1]+sn*x+cs*y,inst.position_m[2]+z]
            };
            let base = |p: [f64;3]| {
                let [x,y,yaw] = s.registration.robot_xy_yaw;
                let (sn,cs) = yaw.to_radians().sin_cos();
                format!("({:.1}, {:.1}, {:.1})",100.*(cs*(p[0]-x)+sn*(p[1]-y)),100.*(-sn*(p[0]-x)+cs*(p[1]-y)),100.*(p[2]-0.0343))
            };
            let coords = (|| {
                let (inst, a) = pin(self.pickup.as_deref()?)?;
                let cube = a.geometry.colliders.first()?;
                let start = world(inst,cube.center_m);
                let link = self.placement.as_ref()?;
                let (inst,a) = pin(&link.instance)?;
                let surf = a.geometry.surfaces.iter().find(|sf| sf.name == link.surface)?;
                let [dx,dy] = self.placement_offset(cx).ok()?;
                let [x,y,z] = surf.center_m;
                let point = world(inst,[x+dx,y+dy,z]);
                let [px,py,_] = cam.project(point);
                for step in -7i32..=7 {
                    for (i,j) in [(px as i32+step,py as i32),(px as i32,py as i32+step)] {
                        if (0..WIDTH as i32).contains(&i) && (0..HEIGHT as i32).contains(&j) {
                            frame.image.get_pixel_mut(i as u32,j as u32).0 = [255,64,180];
                        }
                    }
                }
                Some(if chinese {format!("底座坐标（厘米）\n方块中心 {}\n桌面落点 ✚ {}",base(start),base(point))} else {format!("Base frame (cm)\nCube {}\nDrop surface ✚ {}",base(start),base(point))})
            })();
            self.view.label(cx, ids!(point_info)).set_text(cx, coords.as_deref().unwrap_or(if chinese {"请选择方块和桌面，填写 X Y"} else {"Select cube and surface, then enter X Y"}));
        }
        VideoPlayerWidgetRefExt::as_video_player(&self.view.widget(cx, ids!(viewport))).set_frame(
            cx,
            WIDTH as usize,
            HEIGHT as usize,
            frame.image.as_raw(),
        );
    }

    fn has_instruction(&self, cx: &mut Cx) -> bool {
        !self
            .view
            .text_input(cx, ids!(bound_instruction))
            .text()
            .trim()
            .is_empty()
    }

    /// "Use this task" needs an instruction, and the hint line names the next step. Runs with
    /// every `sync` and when typing fills or empties the instruction box.
    fn sync_activate(&self, cx: &mut Cx) {
        // Any saved scene can bind ANY natural-language task — never blocked on missing graspable cubes!
        let has_instruction = self.has_instruction(cx);
        dorobot_studio_core::ui::frame::set_button_enabled(
            cx,
            &self.view.widget(cx, ids!(activate)),
            has_instruction,
        );
        let targeted = self
            .pickup_choices
            .iter()
            .any(|(_, id)| Some(id) == self.pickup.as_ref())
            || self
                .supports
                .iter()
                .any(|(_, link)| Some(link) == self.placement.as_ref());
        let hint = if !has_instruction {
            dorobot_studio_core::i18n::tr("Enter a task instruction to bind this scene.")
        } else if self.robot == Some(Robot::Nano) && self.pickup.is_some() && self.placement.is_none() {
            if dorobot_studio_core::i18n::language() == dorobot_studio_core::i18n::Language::Chinese {
                "点击「使用此任务」并准备控制器，再到「运行 → 仿真」开始。"
            } else {
                "Bind this task and prepare a controller, then start it in Run → Simulation."
            }.into()
        } else if targeted {
            dorobot_studio_core::i18n::tr(
                "Target highlights shown in 3D. Click Use this task to bind and prepare a controller.",
            )
        } else {
            dorobot_studio_core::i18n::tr(
                "Scene ready. Describe any robot task and click Use this task.",
            )
        };
        self.note(cx, &hint);
    }

    fn placement_offset(&self, cx: &mut Cx) -> Result<[f64; 2], String> {
        let text = self.view.text_input(cx, ids!(drop_offset)).text();
        if text.trim().is_empty() { return Ok([0.; 2]); }
        let values: Vec<_> = text.split(|c: char| c.is_whitespace() || c == ',' || c == '，')
            .filter(|s| !s.is_empty()).map(str::parse::<f64>).collect();
        if let [Ok(x), Ok(y)] = values.as_slice() {
            if x.is_finite() && y.is_finite() { return Ok([x/100., y/100.]); }
        }
        Err("请输入两个有限数值，分别为沿桌面 X、Y 的偏移（厘米） / Enter X Y in cm".into())
    }

    fn target_lists(&self) -> (Vec<String>, Vec<String>) {
        let mut objects = self.current_task.target_objects.clone();
        let mut surfaces = self.current_task.target_surfaces.clone();
        // Preserve single-selection behavior for renamed instances and legacy
        // Pickup goals, which can have selected instance IDs but no name hints.
        if objects.len() <= 1 {
            if let Some((name, _)) = self.pickup_choices.iter().find(|(_, id)| Some(id) == self.pickup.as_ref()) {
                objects = vec![name.clone()];
            }
        }
        if surfaces.len() <= 1 {
            if let Some((name, _)) = self.supports.iter().find(|(_, link)| Some(link) == self.placement.as_ref()) {
                surfaces = vec![name.clone()];
            }
        }
        (objects, surfaces)
    }

    fn collect_draft_from_form(&self, cx: &mut Cx) -> Result<SavedTask, String> {
        let name = self.view.text_input(cx, ids!(task_name)).text();
        let instruction = self.view.text_input(cx, ids!(bound_instruction)).text();
        let criteria: Vec<String> = self
            .view
            .text_input(cx, ids!(bound_criteria))
            .text()
            .lines()
            .map(str::trim)
            .filter(|l| !l.is_empty())
            .map(str::to_owned)
            .collect();
        let (target_objects, target_surfaces) = self.target_lists();
        Ok(SavedTask {
            placement_offset_m: if self.robot == Some(Robot::Nano) {
                Some(self.placement_offset(cx)?).filter(|xy| *xy != [0.; 2])
            } else { None },
            nano_floor_transfer: self.current_task.nano_floor_transfer && self.placement.is_some(),
            id: self.current_task.id.clone(),
            revision: self.current_task.revision,
            parent: self.current_task.parent.clone(),
            name: name.trim().to_owned(),
            robot: self.robot.unwrap_or(Robot::Nano).name().to_owned(),
            scene: self.scene.as_ref().and_then(Scene::reference),
            instruction: instruction.trim().to_owned(),
            target_objects,
            target_surfaces,
            success_criteria: criteria,
            record_video: self.current_task.record_video,
            video_fps: self.current_task.video_fps.clamp(1, 60),
        })
    }
}

impl TaskBindingRef {
    pub fn browse(&self, cx: &mut Cx, pin: Option<Revision>, robot: Robot) {
        if let Some(mut w) = self.borrow_mut() {
            if w.robot != Some(robot) {
                w.robot = Some(robot);
                w.loaded = false;
                w.pickup = None;
                w.placement = None;
            }
            if let Err(e) = w.refresh(cx, pin) {
                w.note(cx, &e);
            }
        }
    }

    pub fn set_instruction(&self, cx: &mut Cx, text: &str) {
        if let Some(w) = self.borrow_mut() {
            let had = w.has_instruction(cx);
            w.view
                .text_input(cx, ids!(bound_instruction))
                .set_text(cx, text);
            if w.scene.is_some() && had != w.has_instruction(cx) {
                w.sync_activate(cx);
            }
        }
    }

    pub fn take_video_sync(&self) -> Option<(bool, u32)> {
        self.borrow_mut().and_then(|mut w| w.pending_video_sync.take())
    }

    /// The workbench holds the video-trace setting the next run will use, and the Run inspector
    /// and the Controller tab switch it there directly. When it is switched from outside this
    /// form, adopt it, so the task shows (and saves) the value the run will use. A change made
    /// in this form goes out through `take_video_sync` first and is never overwritten from
    /// here, and a value that was merely there is left alone: the task the form opens on is not
    /// necessarily the one the operator last ran, and selecting another robot brings in that
    /// robot's own saved setup, which nobody chose for the task shown here.
    pub fn reflect_video_trace(&self, cx: &mut Cx, robot: Robot, on: bool, fps: u32) {
        let Some(mut w) = self.borrow_mut() else { return };
        if !w.loaded || w.pending_video_sync.is_some() {
            return;
        }
        let before = w.seen_workbench_video.replace((robot, on, fps));
        let changed_outside = video_trace_switched(before, (robot, on, fps));
        if changed_outside && (w.current_task.record_video, w.current_task.video_fps) != (on, fps) {
            w.current_task.record_video = on;
            w.current_task.video_fps = fps;
            w.sync_video_controls(cx);
        }
    }

    /// Note a workbench video-trace change that belongs to another task (a task file opened from
    /// the Controller tab, which does not become the task in this form), so that
    /// `reflect_video_trace` does not hand that task's setting to the one shown here.
    pub fn acknowledge_video_trace(&self, on: bool, fps: u32) {
        if let Some(mut w) = self.borrow_mut() {
            if let Some((robot, ..)) = w.seen_workbench_video {
                w.seen_workbench_video = Some((robot, on, fps));
            }
        }
    }
}

impl Widget for TaskBinding {
    fn handle_event(&mut self, cx: &mut Cx, event: &Event, scope: &mut Scope) {
        if !self.view.visible {
            return;
        }
        if let Event::Actions(ev_actions) = event {
            for a in ev_actions {
                match a.downcast_ref::<FileDialogAction>() {
                    Some(FileDialogAction::SaveFileSelected { id, path })
                        if *id == TASK_SAVE_AS =>
                    {
                        if let Err(e) = self.save_task_to_file(cx, path) {
                            self.note(cx, &e);
                        }
                    }
                    Some(FileDialogAction::FileSelected { id, paths })
                        if *id == TASK_OPEN_FILE =>
                    {
                        if let Some(path) = paths.first() {
                            if let Err(e) = self.open_task_from_file(cx, path) {
                                self.note(cx, &e);
                            }
                        }
                    }
                    _ => {}
                }
            }
        }
        if let Event::KeyDown(k) = event {
            if k.key_code == KeyCode::KeyS && (k.modifiers.logo || k.modifiers.control) {
                let focus = cx.key_focus().rect(cx);
                if focus.size.x > 0. && self.view.area().clipped_rect(cx).contains(focus.center()) {
                    // Plain Cmd/Ctrl+S stores a task that already has a revision too; Shift is
                    // Save As. A held key must not write a revision per repeat.
                    if !k.is_repeat {
                        if let Err(e) = self.save_task_or_dialog(cx, k.modifiers.shift) {
                            self.note(cx, &e);
                        }
                    }
                    return;
                }
            }
        }
        let had_instruction = self.has_instruction(cx);
        let actions = cx.capture_actions(|cx| self.view.handle_event(cx, event, scope));
        // Typing the first character, or deleting the last one, decides whether the task can be
        // used. The hint is left alone otherwise, so a "Saved task…" note survives further typing.
        if self.scene.is_some()
            && self
                .view
                .text_input(cx, ids!(bound_instruction))
                .changed(&actions)
                .is_some()
            && had_instruction != self.has_instruction(cx)
        {
            self.sync_activate(cx);
        }
        if self.view.text_input(cx, ids!(drop_offset)).changed(&actions).is_some() { self.sync(cx); }
        let result = (|| -> Result<(), String> {
            let click = |id: &[LiveId]| self.view.button(cx, id).clicked(&actions);
            if click(ids!(reload_library)) {
                return self.refresh(cx, None);
            }
            if click(ids!(open_task_file)) {
                self.open_task_file_dialog(cx);
                return Ok(());
            }
            if click(ids!(task_record_video)) {
                self.current_task.record_video = !self.current_task.record_video;
                self.sync_video_controls(cx);
                self.pending_video_sync =
                    Some((self.current_task.record_video, self.current_task.video_fps));
                return Ok(());
            }
            if click(ids!(task_video_fps)) {
                self.current_task.video_fps = match self.current_task.video_fps {
                    5 => 10,
                    10 => 20,
                    20 => 30,
                    _ => 5,
                };
                self.sync_video_controls(cx);
                self.pending_video_sync =
                    Some((self.current_task.record_video, self.current_task.video_fps));
                return Ok(());
            }
            if click(ids!(new_task)) {
                let p = project();
                let mut draft = SavedTask::default();
                draft.name = p.unique_task_name("New task");
                draft.robot = self.robot.unwrap_or(Robot::Nano).name().to_owned();
                draft.scene = self.scene.as_ref().and_then(Scene::reference);
                self.task_file_path = None;
                self.pickup = None;
                self.placement = None;
                self.pending_video_sync = Some((draft.record_video, draft.video_fps));
                self.load_task_into_form(cx, draft);
                self.sync_task_library_dropdown(cx);
                self.sync(cx);
                self.note(
                    cx,
                    &dorobot_studio_core::i18n::tr("New task draft ready — edit and click Save task."),
                );
                return Ok(());
            }
            if click(ids!(save_task)) || click(ids!(save_task_as)) {
                let save_as = click(ids!(save_task_as));
                return self.save_task_or_dialog(cx, save_as);
            }
            if click(ids!(delete_task)) {
                if !self.current_task.id.is_empty() {
                    let p = project();
                    let removed_name = self.current_task.name.clone();
                    let removed_id = self.current_task.id.clone();
                    p.delete_task_doc(&removed_id).map_err(|e| e.to_string())?;
                    // The binding goes only when it was made from this very task. A copy with
                    // the same instruction is another task and leaves the binding alone.
                    let robot_name = self.robot.unwrap_or(Robot::Nano).name();
                    if p.active_task_source_for(robot_name).ok().flatten().as_deref()
                        == Some(removed_id.as_str())
                    {
                        let _ = p.clear_active_task_for(robot_name);
                    }
                    self.saved_tasks = p.saved_tasks().map_err(|e| e.to_string())?;
                    self.pickup = None;
                    self.placement = None;
                    if let Some(next) = self.saved_tasks.first().cloned() {
                        let scene_pin = next.scene.clone();
                        self.load_task_into_form(cx, next);
                        if let Some(pin) = scene_pin {
                            let _ = self.open(cx, &pin);
                        }
                    } else {
                        let mut draft = SavedTask::default();
                        draft.name = p.unique_task_name("New task");
                        self.load_task_into_form(cx, draft);
                    }
                    self.pending_video_sync =
                        Some((self.current_task.record_video, self.current_task.video_fps));
                    self.sync_task_library_dropdown(cx);
                    let msg = if dorobot_studio_core::i18n::language()
                        == dorobot_studio_core::i18n::Language::Chinese
                    {
                        format!("已删除任务「{removed_name}」")
                    } else {
                        format!("Deleted task '{removed_name}'")
                    };
                    self.note(cx, &msg);
                }
                return Ok(());
            }
            if let Some(i) = self.view.drop_down(cx, ids!(task_library)).selected(&actions) {
                if let Some(chosen) = self.saved_tasks.get(i).cloned() {
                    let scene_pin = chosen.scene.clone();
                    self.task_file_path = None;
                    self.pickup = None;
                    self.placement = None;
                    self.pending_video_sync = Some((chosen.record_video, chosen.video_fps));
                    self.load_task_into_form(cx, chosen);
                    self.sync_task_library_dropdown(cx);
                    if let Some(pin) = scene_pin {
                        let _ = self.open(cx, &pin);
                    } else {
                        self.sync(cx);
                    }
                }
                return Ok(());
            }
            if let Some(i) = self.view.drop_down(cx, ids!(library)).selected(&actions) {
                if let Some(pin) = self.saved.get(i).and_then(Scene::reference) {
                    self.open(cx, &pin)?;
                }
            } else if click(ids!(earlier_scene)) || click(ids!(later_scene)) {
                if let Some(mut r) = self.scene.as_ref().and_then(Scene::reference) {
                    if click(ids!(earlier_scene)) {
                        r.revision = r.revision.saturating_sub(1)
                    } else {
                        r.revision += 1
                    };
                    self.open(cx, &r)?;
                }
            } else if let Some(i) = self.view.drop_down(cx, ids!(pickup)).selected(&actions) {
                self.pickup = choose_primary(&mut self.current_task.target_objects, &self.pickup_choices, i);
                self.sync(cx);
            } else if let Some(i) = self.view.drop_down(cx, ids!(placement)).selected(&actions) {
                self.placement = choose_primary(&mut self.current_task.target_surfaces, &self.supports, i);
                self.sync(cx);
            } else if click(ids!(activate)) {
                let p = project();
                let pin = self
                    .scene
                    .as_ref()
                    .and_then(Scene::reference)
                    .ok_or("Choose a saved scene")?;
                let mut draft = self.collect_draft_from_form(cx)?;
                if draft.name.is_empty() {
                    draft.name = p.unique_task_name("Saved task");
                }
                if draft.instruction.is_empty() {
                    return Err("Enter a task instruction".into());
                }
                // Persist task revision in Task Library alongside binding it (never silently ignore uniqueness/validation errors!).
                let previous_parameters = bound_parameters(&p, &draft);
                let saved_doc = p.save_task_doc(&draft, false).map_err(|e| {
                    let raw = e.to_string();
                    if raw.contains("already exists")
                        && dorobot_studio_core::i18n::language()
                            == dorobot_studio_core::i18n::Language::Chinese
                    {
                        format!(
                            "已存在同名任务「{}」，禁止重名。请修改名称后再保存或使用。",
                            draft.name.trim()
                        )
                    } else {
                        raw
                    }
                })?;
                self.saved_tasks = p.saved_tasks().unwrap_or_default();
                let record_video = saved_doc.record_video;
                let video_fps = saved_doc.video_fps;
                let task_id = saved_doc.id.clone();
                self.pending_video_sync = Some((record_video, video_fps));
                self.load_task_into_form(cx, saved_doc);
                self.sync_task_library_dropdown(cx);
                let robot_name = self.robot.unwrap_or(Robot::Nano).name();
                let mut bound = p
                    .bind_saved_task(&pin, robot_name, &draft)
                    .map_err(|e| e.to_string())?;
                if let SceneGoal::General { parameters, .. } = &mut bound.goal {
                    if let Some(previous) = previous_parameters {
                        *parameters = previous;
                    }
                    if let (Some(id), Some(link)) = (&self.pickup,&self.placement) {
                        parameters["pickup_instance"] = id.clone().into();
                        parameters["placement_instance"] = link.instance.clone().into();
                    }
                }
                let sha = p
                    .activate_task_from(&bound, &task_id)
                    .map_err(|e| e.to_string())?;
                self.view
                    .widget(cx, ids!(continue_controller))
                    .set_visible(cx, true);
                let msg = if dorobot_studio_core::i18n::language()
                    == dorobot_studio_core::i18n::Language::Chinese
                {
                    format!("任务 {} 已保存并绑定 · 点击「继续前往控制器」生成控制器", &sha[..10])
                } else {
                    format!(
                        "Task {} saved & bound · continue to Controller to prepare it",
                        &sha[..10]
                    )
                };
                self.note(cx, &msg);
            }
            Ok(())
        })();
        if let Err(e) = result {
            self.note(cx, &e);
        }
        cx.extend_actions(actions);
    }

    fn draw_walk(&mut self, cx: &mut Cx2d, scope: &mut Scope, walk: Walk) -> DrawStep {
        let lang_rev = dorobot_studio_core::i18n::language_revision();
        if self.applied_lang_rev != lang_rev {
            self.applied_lang_rev = lang_rev;
            if self.loaded {
                self.sync_task_library_dropdown(cx);
                self.sync_video_controls(cx);
                self.sync_scene_label(cx);
                self.sync(cx);
            }
        }
        self.view.draw_walk(cx, scope, walk)
    }
}

#[cfg(test)]
mod tests {
    use super::{choose_primary, video_trace_switched, Robot};

    #[test]
    fn primary_selection_preserves_ordered_targets_until_cleared() {
        let choices = vec![("白色方块".to_owned(), 1), ("黑块".to_owned(), 2)];
        let mut targets = vec![choices[0].0.clone(), choices[1].0.clone()];
        assert_eq!(choose_primary(&mut targets, &choices, 1), Some(1));
        assert_eq!(targets, ["白色方块", "黑块"]);
        assert_eq!(choose_primary(&mut targets, &choices, 2), Some(2));
        assert_eq!(targets, ["黑块", "白色方块"]);
        assert_eq!(choose_primary(&mut targets, &choices, 0), None);
        assert!(targets.is_empty());
    }

    #[test]
    fn only_a_switch_flipped_for_the_same_robot_reaches_the_task_form() {
        let nano_off = (Robot::Nano, false, 10);
        // The Run inspector or the Controller tab flipped the switch, or changed the rate.
        assert!(video_trace_switched(Some(nano_off), (Robot::Nano, true, 10)));
        assert!(video_trace_switched(Some(nano_off), (Robot::Nano, false, 20)));
        // Nothing changed, or the form is looking for the first time.
        assert!(!video_trace_switched(Some(nano_off), nano_off));
        assert!(!video_trace_switched(None, nano_off));
        // Another robot's saved setup is not a choice made for the task in the form, in
        // either direction.
        assert!(!video_trace_switched(Some(nano_off), (Robot::G1, true, 20)));
        assert!(!video_trace_switched(Some((Robot::G1, true, 20)), nano_off));
    }
}
