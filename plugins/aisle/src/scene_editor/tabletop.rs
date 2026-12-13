use super::*;
use dorobot_studio_core::survey::templates::PhotoFit;
use std::sync::mpsc;

#[derive(Clone, Copy, PartialEq)]
pub(super) enum Mode { Review, Update, Ai }

#[derive(serde::Deserialize)]
#[serde(untagged)]
enum Output {
    Review(Vec<workcell::Entry>),
    Photo { items: Vec<workcell::Entry>, room_size_mm: Option<[f64; 3]> },
}

pub(super) struct Job {
    snapshot: Scene,
    workcell: Option<workcell::Workcell>,
    result: mpsc::Receiver<Result<Output, String>>,
}

impl SceneEditorPane {
    pub(super) fn start_tabletop(&mut self, cx: &mut Cx, photo: Option<&std::path::Path>, mode: Mode) -> Result<(), String> {
        if self.tabletop_job.is_some() {
            return Err("请先完成已打开的桌面建模窗口。".into());
        }
        if self.model.is_some() || self.review_active() {
            return Err("请先完成当前场景编辑。".into());
        }
        let root = runtime::root();
        let mut cmd = dorobot_studio_core::api::aisle::python_command(&root).map_err(|e| e.to_string())?;
        cmd.env("PYTHONIOENCODING", "utf-8");
        if mode == Mode::Ai {
            cmd.arg(root.join("tools/aisle_workbench/ai_photo_scene.py"))
                .arg(runtime::user_data().join("agent_profile.json"));
        } else {
            cmd.arg(root.join("tools/aisle_workbench/tabletop_review.py"));
        }
        let workcell = if mode == Mode::Update {
            let model = workcell::Workcell::read(&self.editor.scene, &self.pinned)?;
            cmd.env("AISLE_WORKCELL_CONTEXT",serde_json::to_string(&model).map_err(|e|e.to_string())?);
            Some(model)
        } else {
            cmd.env_remove("AISLE_WORKCELL_CONTEXT");
            None
        };
        if let Some(path) = photo { cmd.arg(path); }
        #[cfg(windows)]
        {
            use std::os::windows::process::CommandExt;
            cmd.creation_flags(0x08000000);
        }
        let (tx, rx) = mpsc::channel();
        std::thread::spawn(move || {
            let result = cmd.output().map_err(|e| e.to_string()).and_then(|out| {
                if out.status.success() {
                    serde_json::from_slice(&out.stdout).map_err(|e| e.to_string())
                } else {
                    Err(String::from_utf8_lossy(&out.stderr).lines().last().unwrap_or("照片建模窗口启动失败").to_owned())
                }
            });
            let _ = tx.send(result);
            SignalToUI::set_ui_signal();
        });
        self.tabletop_job = Some(Job { snapshot: self.editor.scene.clone(), workcell, result: rx });
        self.note(cx, if mode == Mode::Ai { "内置 AI 正在识别照片并生成三维场景…" } else { "请在桌面建模窗口核对照片和尺寸。" });
        Ok(())
    }

    pub(super) fn poll_tabletop(&mut self, cx: &mut Cx) {
        let Some(job) = self.tabletop_job.as_ref() else { return };
        let result = match job.result.try_recv() {
            Ok(items) => items,
            Err(mpsc::TryRecvError::Empty) => return,
            Err(_) => Err("照片建模窗口已断开".into()),
        };
        let changed = job.snapshot != self.editor.scene || self.review_active() || self.model.is_some();
        let workcell = self.tabletop_job.take().and_then(|job|job.workcell);
        let result = result.and_then(|output| {
            let (items, room) = match output {
                Output::Review(items) => (items, None),
                Output::Photo { items, room_size_mm } => (items, room_size_mm),
            };
            if items.is_empty() { return Ok(()) }
            if changed { return Err("当前场景已更改，请在目标场景重新导入。".into()) }
            let store = project();
            if let Some(model) = workcell {
                let [entry]: [workcell::Entry;1] = items.try_into().map_err(|_| "请每次更新一个方块。")?;
                let scene = model.update(entry, &self.editor.scene, &self.pinned, &store)?;
                self.refresh(cx)?;
                self.commit(cx, scene);
                self.note(cx, "桌面物品已更新，可撤销。请保存场景。");
                return Ok(());
            }
            let ai_scene = items.iter().any(|entry| entry.fit.ai_origin.is_some());
            let drafts = items.iter().map(|entry| entry.fit.asset()).collect::<Result<Vec<_>,_>>().map_err(|e| e.to_string())?;
            let mut scene = self.editor.scene.clone();
            let [rx, ry, yaw] = if let Some([depth, width, height]) = room {
                if ![depth,width,height].iter().all(|v| v.is_finite() && *v > 0.) {
                    return Err("照片返回了无效的房间范围。".into());
                }
                let size = [depth/1000., width/1000.];
                scene.room_m = if scene.instances.is_empty() { size } else {
                    std::array::from_fn(|axis| scene.room_m[axis].max(size[axis]))
                };
                scene.registration.check(scene.room_m).map_err(|e| e.to_string())?;
                [0.; 3] // Room photographs use a room-centered frame shared by the shell and furniture.
            } else { scene.registration.robot_xy_yaw };
            let (sin, cos) = yaw.to_radians().sin_cos();
            let mut prepared = items.iter().zip(drafts).collect::<Vec<_>>();
            prepared.sort_by_key(|(entry,_)| entry.fit.kind != "table");
            let mut tables: Vec<(&PhotoFit, String)> = Vec::new();
            let mut shell_id = None;
            for (entry, mut draft) in prepared {
                let item = &entry.fit;
                let [_, _, _, x, y, z, angle] = item.values;
                let pos = [rx + (cos*x-sin*y)/1000., ry + (sin*x+cos*y)/1000., z/1000.];
                draft.name = store.unique_asset_name(entry.name.as_deref().unwrap_or(if item.kind == "table" { "照片工作台" } else { "照片方块" }));
                let saved = store.save_asset(&draft).map_err(|e| e.to_string())?;
                let support = tables.iter().find(|(table,_)| item.rests_on(table))
                    .map(|(_,id)| Support { instance: id.clone(), surface: "tabletop".into() });
                let id = scene.place_on(&saved, pos, support).map_err(|e| e.to_string())?;
                let instance = scene.instances.last_mut().unwrap();
                instance.yaw_deg = yaw + angle;
                if matches!(item.kind.as_str(), "wall" | "floor") {
                    instance.assembly = Some(shell_id.get_or_insert_with(|| id.clone()).clone());
                    instance.collection = Some("照片房间结构".into());
                }
                if matches!(item.kind.as_str(), "inferred_wall" | "inferred_door") {
                    instance.collection = Some("AI 推测墙和门".into());
                }
                if item.kind == "table" { tables.push((item,id)); }
            }
            self.refresh(cx)?;
            self.starter_dismissed = true;
            self.commit(cx, scene);
            if let Some([_, _, height]) = room {
                self.scene_camera = Some(Camera::architectural(self.editor.scene.room_m, height/1000.));
                let walls = items.iter().filter(|e| e.fit.kind == "wall").count();
                let inferred = items.iter().filter(|e| matches!(e.fit.kind.as_str(), "inferred_wall" | "inferred_door")).count();
                self.note(cx, &format!("AI 已生成 {walls} 段可见墙体；另有 {inferred} 个推测构件。展开「AI 推测墙和门」可单独选中并删除。尺寸和位置为估计值。"));
                return Ok(());
            }
            self.note(cx, &if ai_scene { format!("AI 已生成 {} 个物体。单张照片的尺寸和位置为估计值，可调整、撤销或保存。", items.len()) } else { "照片模型已加入场景，可撤销。保存场景后即可用于仿真。".into() });
            Ok(())
        });
        if let Err(error) = result { self.reject(cx, &error); }
    }
}
