use super::*;
use dorobot_studio_core::survey::templates::PhotoFit;
use std::sync::mpsc;

#[derive(Clone, Copy, PartialEq)]
pub(super) enum Mode {
    Review,
    Update,
}

#[derive(serde::Deserialize)]
#[serde(untagged)]
enum Output {
    Review(Vec<workcell::Entry>),
    Photo {
        items: Vec<workcell::Entry>,
        room_size_mm: Option<[f64; 3]>,
    },
}

struct Mapped {
    saved: Scene,
    height_m: Option<f64>,
}

pub(super) struct Job {
    snapshot: Scene,
    workcell: Option<workcell::Workcell>,
    result: mpsc::Receiver<Result<Output, String>>,
}

// Manual review can wait indefinitely for a separate window. AI always writes
// its own document and must never queue behind that window.
pub(super) struct MapJob {
    snapshot: Scene,
    pub(super) started: std::time::Instant,
    pub(super) stage: PhotoMapStage,
    events: mpsc::Receiver<MapEvent>,
}

enum MapEvent {
    Stage(PhotoMapStage),
    Finished(Result<Mapped, String>),
}

#[derive(Clone, Debug)]
struct PhotoMapReady;

fn command(script: &str) -> Result<std::process::Command, String> {
    let root = runtime::root();
    let mut cmd =
        dorobot_studio_core::api::aisle::python_command(&root).map_err(|e| e.to_string())?;
    cmd.env("PYTHONIOENCODING", "utf-8");
    cmd.env_remove("AISLE_WORKCELL_CONTEXT");
    cmd.arg(root.join("tools/aisle_workbench").join(script));
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        cmd.creation_flags(0x08000000);
    }

    Ok(cmd)
}

fn read_output(mut cmd: std::process::Command) -> Result<Output, String> {
    let out = cmd.output().map_err(|e| e.to_string())?;
    if !out.status.success() {
        return Err(String::from_utf8_lossy(&out.stderr)
            .lines()
            .rev()
            .find(|line| !line.trim().is_empty())
            .unwrap_or("照片建模进程失败")
            .to_owned());
    }
    serde_json::from_slice(&out.stdout).map_err(|e| e.to_string())
}

fn place_entries(
    store: &Survey,
    scene: &mut Scene,
    items: &[workcell::Entry],
    room: Option<[f64; 3]>,
    on_placed: impl Fn(usize),
) -> Result<(), String> {
    let drafts = items
        .iter()
        .map(|entry| entry.fit.asset())
        .collect::<Result<Vec<_>, _>>()
        .map_err(|e| e.to_string())?;
    let [rx, ry, yaw] = if let Some([depth, width, height]) = room {
        if ![depth, width, height]
            .iter()
            .all(|v| v.is_finite() && *v > 0.)
        {
            return Err("照片返回了无效的房间范围。".into());
        }
        let size = [depth / 1000., width / 1000.];
        scene.room_m = if scene.instances.is_empty() {
            size
        } else {
            std::array::from_fn(|axis| scene.room_m[axis].max(size[axis]))
        };
        scene
            .registration
            .check(scene.room_m)
            .map_err(|e| e.to_string())?;
        [0.; 3] // Room photographs use a room-centered frame shared by the shell and furniture.
    } else {
        scene.registration.robot_xy_yaw
    };
    let (sin, cos) = yaw.to_radians().sin_cos();
    let mut prepared = items.iter().zip(drafts).collect::<Vec<_>>();
    prepared.sort_by_key(|(entry, _)| entry.fit.kind != "table");
    let mut tables: Vec<(&PhotoFit, String)> = Vec::new();
    let mut shell_id = None;
    for (index, (entry, mut draft)) in prepared.into_iter().enumerate() {
        let item = &entry.fit;
        let [_, _, _, x, y, z, angle] = item.values;
        let pos = [
            rx + (cos * x - sin * y) / 1000.,
            ry + (sin * x + cos * y) / 1000.,
            z / 1000.,
        ];
        draft.name =
            store.unique_asset_name(entry.name.as_deref().unwrap_or(if item.kind == "table" {
                "照片工作台"
            } else {
                "照片方块"
            }));
        let saved = store.save_asset(&draft).map_err(|e| e.to_string())?;
        let support = tables
            .iter()
            .find(|(table, _)| item.rests_on(table))
            .map(|(_, id)| Support {
                instance: id.clone(),
                surface: "tabletop".into(),
            });
        let id = scene
            .place_on(&saved, pos, support)
            .map_err(|e| e.to_string())?;
        let instance = scene.instances.last_mut().unwrap();
        instance.yaw_deg = yaw + angle;
        if matches!(item.kind.as_str(), "wall" | "floor") {
            instance.assembly = Some(shell_id.get_or_insert_with(|| id.clone()).clone());
            instance.collection = Some("照片房间结构".into());
        }
        if matches!(item.kind.as_str(), "inferred_wall" | "inferred_door") {
            instance.collection = Some("AI 推测墙和门".into());
        }
        if item.kind == "table" {
            tables.push((item, id));
        }
        on_placed(index + 1);
    }
    Ok(())
}

// Publish a new scene independently of the active document. This also runs if
// the operator switches tabs while the provider is working.
fn save_map(
    store: &Survey,
    name: &str,
    output: Output,
    report: impl Fn(PhotoMapStage),
) -> Result<Mapped, String> {
    let Output::Photo {
        items,
        room_size_mm,
    } = output
    else {
        return Err("未收到照片建图结果。".into());
    };
    if items.is_empty() {
        return Err("未识别到可建模的物体，请换一张照片或补充建图要求。".into());
    }
    let total = items.len();
    let building = |done| report(PhotoMapStage::Building { done, total });
    building(0);
    let mut scene = Scene {
        name: store.unique_scene_name(name),
        ..Scene::default()
    };
    place_entries(store, &mut scene, &items, room_size_mm, building)?;
    report(PhotoMapStage::Saving { total });
    let saved = store.save_scene(&scene, false).map_err(|e| e.to_string())?;
    Ok(Mapped {
        saved,
        height_m: room_size_mm.map(|s| s[2] / 1000.),
    })
}

impl SceneEditorPane {
    pub(super) fn photo_map_notice(&mut self, cx: &mut Cx, text: &str, pending: bool) {
        self.view
            .label(cx, ids!(photo_map_message))
            .set_text(cx, text);
        self.view
            .widget(cx, ids!(photo_map_dismiss))
            .set_visible(cx, !pending);
        self.view
            .widget(cx, ids!(photo_map_bar))
            .set_visible(cx, true);
        self.note(cx, text);
        self.view.redraw(cx);
    }

    pub(super) fn start_photo_map(
        &mut self,
        cx: &mut Cx,
        path: &std::path::Path,
        name: &str,
        notes: &str,
    ) -> Result<(), String> {
        if self.photo_map_job.is_some() {
            return Ok(());
        }
        let mut cmd = command("ai_photo_scene.py")?;
        cmd.env("AISLE_PHOTO_INSTRUCTIONS", notes);
        cmd.arg(runtime::user_data().join("agent_profile.json"))
            .arg(path);
        let store = project();
        let (tx, events) = mpsc::channel();
        let started = std::time::Instant::now();
        let title = name.to_owned();
        std::thread::Builder::new()
            .name("photo-map".into())
            .spawn(move || {
                let mapped = read_output(cmd).and_then(|out| {
                    save_map(&store, &title, out, |stage| {
                        let _ = tx.send(MapEvent::Stage(stage));
                    })
                });
                let _ = tx.send(MapEvent::Finished(mapped));
                Cx::post_action(PhotoMapReady);
            })
            .map_err(|e| e.to_string())?;
        self.photo_map_job = Some(MapJob {
            snapshot: self.editor.scene.clone(),
            started,
            stage: PhotoMapStage::Recognizing,
            events,
        });
        self.photo_map_notice(
            cx,
            &format!("正在根据照片创建「{name}」… 完成后将自动保存到场景库。"),
            true,
        );
        Ok(())
    }

    pub(super) fn finish_photo_map(&mut self, cx: &mut Cx) -> Option<(String, bool)> {
        let job = self.photo_map_job.as_mut()?;
        // Consume all work reported since the previous frame. A fast save
        // shouldn't be held up by animating every object individually.
        let result = loop {
            match job.events.try_recv() {
                Ok(MapEvent::Stage(stage)) => job.stage = stage,
                Ok(MapEvent::Finished(output)) => break output,
                Err(mpsc::TryRecvError::Empty) => return None,
                Err(_) => break Err("照片建模进程已断开".into()),
            }
        };
        let seconds = job.started.elapsed().as_secs_f64();
        let changed = job.snapshot != self.editor.scene
            || self.editor.scene != self.baseline
            || self.review_active()
            || self.model.is_some()
            || self.drag.is_some()
            || self.numeric_transform.is_some()
            || self.room_photo.is_some();
        self.photo_map_job = None;
        let (message, opened) = match result {
            Err(error) => (format!("建图未完成 · {error}"), false),
            Ok(Mapped { saved, height_m }) => {
                let name = saved.name.clone();
                let count = saved.instances.len();
                if let Err(error) = self.refresh(cx) {
                    (
                        format!("「{name}」已保存，但刷新场景库失败：{error}"),
                        false,
                    )
                } else if changed {
                    (
                        format!("已保存「{name}」。已保留当前编辑，可稍后从场景库打开新场景。"),
                        false,
                    )
                } else {
                    self.starter_dismissed = true;
                    self.library_open = true;
                    self.open(cx, saved);
                    if let Some(height) = height_m {
                        self.scene_camera =
                            Some(Camera::architectural(self.editor.scene.room_m, height));
                        self.cutaway_from_view();
                    }
                    (format!("已保存到场景库「{name}」 · {count} 个物体 · 用时 {seconds:.1} 秒。单张照片的尺寸和位置为估计值，可继续编辑。"),true)
                }
            }
        };
        self.photo_map_notice(cx, &message, false);
        Some((message, opened))
    }

    pub(super) fn start_tabletop(
        &mut self,
        cx: &mut Cx,
        photo: Option<&std::path::Path>,
        mode: Mode,
    ) -> Result<(), String> {
        if self.tabletop_job.is_some() {
            return Err("请先完成已打开的桌面建模窗口。".into());
        }
        if self.model.is_some() || self.review_active() {
            return Err("请先完成当前场景编辑。".into());
        }

        let mut cmd = command("tabletop_review.py")?;
        let workcell = if mode == Mode::Update {
            let model = workcell::Workcell::read(&self.editor.scene, &self.pinned)?;
            cmd.env(
                "AISLE_WORKCELL_CONTEXT",
                serde_json::to_string(&model).map_err(|e| e.to_string())?,
            );
            Some(model)
        } else {
            cmd.env_remove("AISLE_WORKCELL_CONTEXT");
            None
        };
        if let Some(path) = photo {
            cmd.arg(path);
        }

        self.note(cx, "请在桌面建模窗口核对照片和尺寸。");
        let (tx, result) = mpsc::channel();
        std::thread::spawn(move || {
            let _ = tx.send(read_output(cmd));
            SignalToUI::set_ui_signal();
        });
        self.tabletop_job = Some(Job {
            snapshot: self.editor.scene.clone(),
            workcell,
            result,
        });
        Ok(())
    }

    pub(super) fn poll_tabletop(&mut self, cx: &mut Cx) {
        let Some(job) = self.tabletop_job.as_ref() else {
            return;
        };
        let result = match job.result.try_recv() {
            Ok(output) => output,
            Err(mpsc::TryRecvError::Empty) => return,
            Err(_) => Err("照片建模进程已断开".into()),
        };
        let changed =
            job.snapshot != self.editor.scene || self.review_active() || self.model.is_some();
        let workcell = self.tabletop_job.take().and_then(|job| job.workcell);
        let result = result.and_then(|output| {
            let (items, room) = match output {
                Output::Review(items) => (items, None),
                Output::Photo {
                    items,
                    room_size_mm,
                } => (items, room_size_mm),
            };
            if items.is_empty() {
                return Ok(());
            }
            if changed {
                return Err("当前场景已更改，请在目标场景重新导入。".into());
            }
            let store = project();
            if let Some(model) = workcell {
                let [entry]: [workcell::Entry; 1] =
                    items.try_into().map_err(|_| "请每次更新一个方块。")?;
                let scene = model.update(entry, &self.editor.scene, &self.pinned, &store)?;
                self.refresh(cx)?;
                self.commit(cx, scene);
                self.note(cx, "桌面物品已更新，可撤销。请保存场景。");
                return Ok(());
            }
            let mut scene = self.editor.scene.clone();
            place_entries(&store, &mut scene, &items, room, |_| {})?;
            self.refresh(cx)?;
            self.starter_dismissed = true;
            self.commit(cx, scene);
            self.note(cx, "照片模型已加入场景，可撤销。保存场景后即可用于仿真。");
            Ok(())
        });

        if let Err(error) = result {
            self.reject(cx, &error);
        }
    }
}
