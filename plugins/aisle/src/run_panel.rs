//! Run tab (local simulation, remote worker fleet, and Experiments mode) synchronization.
use super::*;

impl Panel {
    pub(crate) fn fleet(&mut self, cx: &mut Cx, w: &Workbench) {
        let caps = &w.fleet["capabilities"];
        let jobs = w.fleet["jobs"]
            .as_array()
            .map(Vec::as_slice)
            .unwrap_or_default();
        let selected = &w.fleet["selected"];
        let observed = &w.worker_observation["job"];
        let job = if observed["id"].is_string() && observed["id"] == selected["id"] {
            observed
        } else {
            selected
        };
        let state = job["state"].as_str().unwrap_or("");
        let active = ["reserved", "running", "stopping"].contains(&state);
        let stream = selected["mode"] == "stream";
        let cap = if let Some(host) = caps["host"].as_str() {
            format!(
                "{} · {} · {}\n{} of {} slots occupied at refresh",
                w.fleet["node"].as_str().unwrap_or("local"),
                host,
                caps["backend"].as_str().unwrap_or("Nexus"),
                caps["active"].as_array().map_or(0, Vec::len),
                caps["slots"]
            )
        } else {
            "Connect to see available simulation slots.".into()
        };
        self.label(cx, ids!(capacity), &cap);
        let pos = jobs.iter().position(|j| j == &selected["id"]);
        let info = if let Some(i) = pos {
            let outcome = match job["result"]["task_success"].as_bool() {
                Some(true) => " · passed",
                Some(false) => " · failed",
                None => "",
            };
            let ticks = job["result"]["physics_ticks"]
                .as_u64()
                .or_else(|| job["result"]["steps"].as_u64())
                .or_else(|| job["progress"]["step"].as_u64())
                .unwrap_or(0);
            let mode = if stream {
                "foreground".to_owned()
            } else {
                let period = selected["observation_period_s"].as_f64().unwrap_or(1.0);
                let clock = if selected["observation_clock"] == "wall" {
                    "wall"
                } else {
                    "sim"
                };
                format!("background\nRGB every {period} s ({clock} time)")
            };
            format!(
                "{} of {} · {} · {}\n{} · {} physics steps{}",
                i + 1,
                jobs.len(),
                selected["robot"].as_str().unwrap_or("Robot"),
                mode,
                state,
                ticks,
                outcome
            )
        } else {
            "No jobs submitted to this worker.".into()
        };
        self.label(cx, ids!(job_detail), &info);
        self.root.button(cx, ids!(clock)).set_text(
            cx,
            if w.observation_clock.name() == "wall" {
                "Wall time"
            } else {
                "Sim time"
            },
        );
        self.root
            .button(cx, ids!(period))
            .set_text(cx, &format!("RGB / {} s", w.background_period_s));
        let frame = if stream {
            &w.worker_observation["frame"]
        } else {
            &w.fleet["sample"]
        };
        let directory = if stream {
            &w.worker_preview
        } else {
            &w.worker_sample
        };
        self.show_camera(cx, directory.as_ref(), true);
        self.camera_title(
            cx,
            if stream {
                "Foreground worker camera"
            } else if frame.is_object() {
                "Background RGB snapshot"
            } else {
                "Connect to a worker to stream live video or run a background job"
            },
            stream && active,
        );
        self.root
            .widget(cx, ids!(sample_job))
            .set_visible(cx, selected["mode"] == "observations");
        let compatible = w.prepared.is_some()
            && caps["robots"][w.robot.name()].is_string()
            && caps["robots"][w.robot.name()] == w.plan["model_hash"];
        for (button, enabled) in [
            (ids!(connect) as &[LiveId], true),
            (ids!(refresh), caps.is_object()),
            (ids!(clock), true),
            (ids!(period), true),
            (
                ids!(sample_job),
                selected["mode"] == "observations" && !state.is_empty(),
            ),
            (ids!(queue_stream), compatible),
            (ids!(queue_background), compatible),
            (ids!(older_job), pos.is_some_and(|i| i > 0)),
            (ids!(newer_job), pos.is_some_and(|i| i + 1 < jobs.len())),
            (ids!(cancel_job), active),
            (
                ids!(fetch_job),
                matches!(state, "completed" | "failed" | "cancelled"),
            ),
        ] {
            frame::set_button_enabled(cx, &self.root.widget(cx, button), enabled && !w.busy());
        }
    }

    pub(crate) fn run(&mut self, cx: &mut Cx, w: &Workbench) {
        self.root.widget(cx, ids!(normal_run)).set_visible(cx, !self.experiment_open);
        self.root.widget(cx, ids!(experiment_pane)).set_visible(cx, self.experiment_open);
        for (id, selected) in [
            (ids!(local_run) as &[LiveId], !self.experiment_open),
            (ids!(experiment_mode), self.experiment_open),
        ] {
            frame::sync_nav_button(cx, &self.root.widget(cx, id), selected, frame::light_mode());
        }
        self.root.widget(cx, ids!(workers)).set_visible(cx, !self.experiment_open);
        self.root.button(cx, ids!(workers)).set_text(
            cx,
            if w.workers_open { "Local simulation" } else { "Remote worker" },
        );
        self.root.button(cx, ids!(workers)).set_enabled(cx, !w.busy());
        self.root.button(cx, ids!(local_run)).set_enabled(cx, !w.busy());
        self.label(
            cx,
            ids!(run_heading),
            if self.experiment_open {
                "Repeat experiment"
            } else if w.workers_open {
                "Remote worker"
            } else {
                "Live simulation"
            },
        );
        let is_nano = w.robot == dorobot_studio_core::api::aisle::Robot::Nano;
        self.root.widget(cx, ids!(fixed_right_grasp)).set_visible(cx, is_nano && !self.experiment_open && !w.workers_open);
        self.root.widget(cx, ids!(scene_left_grasp)).set_visible(cx,is_nano && !self.experiment_open && !w.workers_open);
        self.sync_grasp_mode(cx, w, !self.experiment_open && !w.workers_open);
        let demo = self.root.button(cx, ids!(entrance_demo));
        self.root.widget(cx, ids!(entrance_demo)).set_visible(cx, is_nano && !self.experiment_open && !w.workers_open);
        demo.set_enabled(cx, !w.busy());
        demo.set_text(cx, if dorobot_studio_core::i18n::language() == dorobot_studio_core::i18n::Language::Chinese {
            "门口抓取 Demo"
        } else { "Entry pick demo" });
        let left = self.root.button(cx, ids!(scene_left_grasp));
        left.set_enabled(cx,is_nano && !w.busy());
        left.set_text(cx, if dorobot_studio_core::i18n::language() == dorobot_studio_core::i18n::Language::Chinese {"左臂试抓"} else {"Left pick"});
        let scene_btn = self.root.button(cx, ids!(scene_right_grasp));
        self.root.widget(cx, ids!(scene_right_grasp)).set_visible(cx,is_nano && !self.experiment_open && !w.workers_open);
        scene_btn.set_enabled(cx,is_nano && !w.busy());
        scene_btn.set_text(cx, if dorobot_studio_core::i18n::language() == dorobot_studio_core::i18n::Language::Chinese {if w.mobile_grasp == Some(true) {"运行 · 导航并抓取"} else {"运行 · 原地夹取"}} else if w.mobile_grasp == Some(true) {"Navigate and pick"} else {"Run stationary pick"});
        let btn = self.root.button(cx, ids!(fixed_right_grasp));
        btn.set_enabled(cx, is_nano && !w.busy());
        btn.set_text(cx, if dorobot_studio_core::i18n::language() == dorobot_studio_core::i18n::Language::Chinese { "固定工位试抓" } else { "Fixed pick" });
        if self.experiment_open {
            self.label(cx, ids!(context_label), "AISLE · Nexus   /   Experiments");
            self.root.experiment_pane(cx, ids!(experiment_pane)).update(cx, w);
            return;
        }
        if w.workers_open && !self.workers_loaded {
            self.workers_loaded = true;
            self.worker_aliases = registered_worker_aliases().unwrap_or_else(|_| vec!["local".into()]);
            let drop = self.root.drop_down(cx, ids!(worker_choice));
            let active_node = w.fleet["node"].as_str().unwrap_or("local");
            let selected = self
                .worker_aliases
                .iter()
                .position(|a| a == active_node)
                .unwrap_or(0);
            drop.set_labels(cx, self.worker_aliases.clone());
            drop.set_selected_item(cx, selected);
            drop.set_disabled(cx, self.worker_aliases.len() <= 1);
        }

        self.root
            .widget(cx, ids!(fleet_controls))
            .set_visible(cx, w.workers_open);
        self.root
            .widget(cx, ids!(inspector))
            .set_visible(cx, !w.workers_open);
        for id in [
            ids!(live_mode_choice) as &[LiveId],
            ids!(live_window_choice),
        ] {
            self.root.widget(cx, id).set_visible(cx, !w.workers_open);
        }
        if w.workers_open {
            self.root.widget(cx, ids!(sneak_btn)).set_visible(cx, false);
            self.root.widget(cx, ids!(live_off_hint)).set_visible(cx, false);
            self.root.widget(cx, ids!(camera)).set_visible(cx, true);
        }
        let dual_task = is_nano && !w.busy() && w.dual_task_bound();
        let scene_mode = dual_task || (is_nano && w.mobile_grasp.is_some());
        let needs_controller = !scene_mode && !w.workers_open && w.prepared.is_none() && !w.busy() && w.progress.is_null();
        self.root.widget(cx, ids!(row)).set_visible(cx, !needs_controller);
        self.root.widget(cx, ids!(empty_run)).set_visible(cx, needs_controller);
        self.root
            .widget(cx, ids!(readiness))
            .set_visible(cx, !needs_controller && !w.workers_open && !w.running_local_trial());
        if w.workers_open {
            self.fleet(cx, w);
            return;
        }
        let standing = w.progress["kind"] == "standing-inspection";
        let transfer = w.progress["kind"] == "table-transfer";
        let mobile = transfer || w.progress["kind"] == "visual-approach";

        let lang = dorobot_studio_core::i18n::language();
        let zh = lang == dorobot_studio_core::i18n::Language::Chinese;
        let lang_rev = dorobot_studio_core::i18n::language_revision();
        if self.live_labels_lang_rev != lang_rev {
            self.live_labels_lang_rev = lang_rev;
            let mode_labels = if zh {
                vec!["实时视图".into(), "抽帧偷看".into(), "无头 (关闭)".into()]
            } else {
                vec![
                    "Live view".into(),
                    "Sneak view".into(),
                    "Headless (Off)".into(),
                ]
            };
            let win_labels = if zh {
                vec![
                    "操作员 3/4".into(),
                    "俯视图".into(),
                    "侧视图".into(),
                    "头部相机".into(),
                ]
            } else {
                vec![
                    "Operator 3/4".into(),
                    "Top-down".into(),
                    "Side profile".into(),
                    "Robot head".into(),
                ]
            };
            self.root
                .drop_down(cx, ids!(live_mode_choice))
                .set_labels(cx, mode_labels);
            self.root
                .drop_down(cx, ids!(live_window_choice))
                .set_labels(cx, win_labels);
        }

        let lv = &w.live_view;
        let mode = lv.mode();
        let win = lv.window();
        let basis = lv.cadence_basis();
        let mode_idx = match mode {
            LiveViewMode::Live => 0,
            LiveViewMode::Sneak => 1,
            LiveViewMode::Off => 2,
        };
        let win_idx = win as usize;
        let mode_dd = self.root.drop_down(cx, ids!(live_mode_choice));
        if mode_dd.selected_item() != mode_idx {
            mode_dd.set_selected_item(cx, mode_idx);
        }
        let win_dd = self.root.drop_down(cx, ids!(live_window_choice));
        if win_dd.selected_item() != win_idx {
            win_dd.set_selected_item(cx, win_idx);
        }
        win_dd.set_disabled(cx, mode == LiveViewMode::Off);
        self.root
            .widget(cx, ids!(sneak_btn))
            .set_visible(cx, mode == LiveViewMode::Sneak);
        self.root
            .button(cx, ids!(sneak_btn))
            .set_text(cx, if zh { "偷看一帧" } else { "Sneak peek" });
        self.root
            .button(cx, ids!(sneak_btn))
            .set_enabled(cx, mode == LiveViewMode::Sneak);

        // Cadence controls: choose between wall-clock FPS vs simulation physics-step stride.
        let basis_btn = self.root.button(cx, ids!(live_cadence_basis));
        basis_btn.set_text(
            cx,
            match (zh, basis) {
                (true, LiveCadenceBasis::Fps) => "按帧率 (FPS)",
                (true, LiveCadenceBasis::SimSteps) => "按仿真步长",
                (false, LiveCadenceBasis::Fps) => "By FPS",
                (false, LiveCadenceBasis::SimSteps) => "By sim steps",
            },
        );
        frame::set_button_enabled(
            cx,
            &self.root.widget(cx, ids!(live_cadence_basis)),
            mode == LiveViewMode::Live,
        );
        let rate_text = match basis {
            LiveCadenceBasis::Fps => format!("{} fps", lv.target_fps()),
            LiveCadenceBasis::SimSteps => {
                let s = lv.sim_step_stride();
                if zh {
                    format!("每 {s} 步")
                } else if s == 1 {
                    "Every step".into()
                } else {
                    format!("Every {s} steps")
                }
            }
        };
        self.root
            .button(cx, ids!(live_cadence_rate))
            .set_text(cx, &rate_text);
        frame::set_button_enabled(
            cx,
            &self.root.widget(cx, ids!(live_cadence_rate)),
            mode == LiveViewMode::Live,
        );

        self.root.widget(cx, ids!(grasp_bar)).set_visible(cx, is_nano);
        let policy = self.root.button(cx, ids!(grasp_video));
        policy.set_enabled(cx, !w.busy());
        policy.set_text(cx, match (zh, w.grasp_video) {
            (true,"next") => "抓取 3D · 仅下次", (true,"off") => "抓取 · 仅轨迹",
            (true,_) => "抓取 3D · 每次", (false,"next") => "Grasp 3D · Next only",
            (false,"off") => "Grasp · Data only", _ => "Grasp 3D · All",
        });
        let dual = self.root.button(cx, ids!(dual_demo));
        dual.set_enabled(cx, is_nano && !w.busy());
        dual.set_text(cx, if zh { "双臂搬运 + Skill" } else { "Dual arms + Skill" });
        let pair = self.root.button(cx, ids!(pair_demo));
        pair.set_enabled(cx, is_nano && !w.busy());
        pair.set_text(cx, if zh { "右臂 · 白→黑" } else { "White → black" });

        // Controller traces are separate from grasp recordings.
        self.root.button(cx, ids!(run_record_video)).set_text(
            cx,
            match (zh, w.record_video) {
                (true, true) => "控制器录像 · 开启",
                (true, false) => "控制器录像 · 关闭",
                (false, true) => "Video trace · On",
                (false, false) => "Video trace · Off",
            },
        );
        frame::sync_nav_button(
            cx,
            &self.root.widget(cx, ids!(run_record_video)),
            w.record_video,
            frame::light_mode(),
        );
        frame::set_button_enabled(
            cx,
            &self.root.widget(cx, ids!(run_record_video)),
            !w.busy(),
        );
        self.root
            .button(cx, ids!(run_record_fps))
            .set_text(cx, &format!("{} fps", w.record_video_fps));
        frame::set_button_enabled(
            cx,
            &self.root.widget(cx, ids!(run_record_fps)),
            w.record_video && !w.busy(),
        );

        let camera_title_text = if w.running_room_navigation() {
            if zh { "整机仿真 · 正在生成全程回放".to_owned() }
            else { "Mobile pick · rendering full replay".to_owned() }
        } else if mobile {
            "Onboard head camera · RGB".to_owned()
        } else {
            let win_name = match (zh, win) {
                (true, SimViewWindow::Operator) => "操作员 3/4 视角",
                (true, SimViewWindow::TopDown) => "俯视平面视角",
                (true, SimViewWindow::SideProfile) => "侧面轮廓视角",
                (true, SimViewWindow::RobotHead) => "机器人头部相机",
                (false, _) => win.label(),
            };
            match mode {
                LiveViewMode::Off => {
                    if zh {
                        "无头仿真（实时画面已关闭）".into()
                    } else {
                        "Headless simulation (live view off)".into()
                    }
                }
                LiveViewMode::Sneak => {
                    if zh {
                        format!("抽帧偷看 · {win_name}")
                    } else {
                        format!("Sneak view · {win_name}")
                    }
                }
                LiveViewMode::Live => {
                    if zh {
                        format!("实时窗口 · {win_name} · {rate_text}")
                    } else {
                        format!("Live window · {win_name} · {rate_text}")
                    }
                }
            }
        };

        if mode == LiveViewMode::Off {
            if self.frame.is_some() {
                self.root.video_player(cx, ids!(camera)).clear(cx);
                self.frame = None;
            }
            self.root.widget(cx, ids!(camera)).set_visible(cx, false);
            self.root.widget(cx, ids!(live_off_hint)).set_visible(cx, true);
            self.label(
                cx,
                ids!(live_off_hint),
                if zh {
                    "实时视图已关闭 — 物理引擎以最高速度无头运行。可随时在上方切换到“实时视图”或“抽帧偷看”并选择仿真窗口。"
                } else {
                    "Live view is off — physics runs headless at maximum speed. Switch to Live view or Sneak view above to inspect any simulation window."
                },
            );
            self.camera_title(cx, &camera_title_text, false);
        } else {
            self.show_camera(cx, w.live.as_ref(), false);
            let has_preview = self.frame.is_some();
            self.root.widget(cx, ids!(camera)).set_visible(cx, true);
            let show_sneak_hint = mode == LiveViewMode::Sneak && !has_preview;
            self.root
                .widget(cx, ids!(live_off_hint))
                .set_visible(cx, show_sneak_hint);
            if show_sneak_hint {
                self.label(
                    cx,
                    ids!(live_off_hint),
                    if zh {
                        "抽帧偷看模式 — 仿真全速运行；点击上方“偷看一帧”按需截取当前仿真窗口画面。"
                    } else {
                        "Sneak view — simulation runs unpaced; click Sneak peek anytime to sample a live frame from the chosen window."
                    },
                );
            }
            self.camera_title(
                cx,
                &camera_title_text,
                w.running_local_trial() && mode == LiveViewMode::Live,
            );
        }
        self.label(
            cx,
            ids!(measure_label),
            if w.running_room_navigation() {
                if zh { "整机移动夹取" } else { "Mobile pick" }
            } else if transfer || mobile {
                "Task telemetry"
            } else if standing {
                "Balance & joint telemetry"
            } else {
                "Measured joint response"
            },
        );
        let text = if w.running_room_navigation() && w.progress["arm"] == "dual" {
            if zh { "双臂仿真 · 左臂抓白块并持稳，右臂取黑块。依次放下，验证通过后生成双臂 Skill。".into() }
            else { "Simulating dual-arm transfer. Exporting a Skill after both placements pass.".into() }
        } else if w.running_room_navigation() {
            if zh {
                "正在仿真导航、停靠和右臂抓取。\n完成后自动打开「证据」，从起点回放整机运动和腕部画面。".into()
            } else {
                "Simulating navigation, docking and pickup. Evidence will open with full robot and wrist views.".into()
            }
        } else if !w.busy() && matches!(w.evidence["kind"].as_str(), Some("nano-room-mobile-pick" | "nano-room-stationary-pick" | "nano-right-fixed-transfer" | "nano-right-scene-transfer" | "nano-right-scene-probe" | "nano-left-scene-transfer")) {
            fixed_grasp_summary(&w.evidence, lang)
        } else if dual_task {
            if zh { "双臂搬运 · 左白右黑 · 有放置台时叠放，无放置台时并排。".into() }
            else { "Left white, right black. Stack with a platform, otherwise place side by side.".into() }
        } else if scene_mode && !w.busy() {
            if w.mobile_grasp == Some(true) { "移动夹取 · 从场景起点导航至选定物块，再从上方夹起。".into() } else { "原地夹取 · 在场景起点执行右臂任务。".into() }
        } else if transfer {
            format!(
                "{} · {}\n{:.1} s simulated",
                w.progress["color"].as_str().unwrap_or("Target"),
                w.progress["state"].as_str().unwrap_or("Starting"),
                w.progress["step"].as_u64().unwrap_or(1).saturating_sub(1) as f64 * 0.01
            )
        } else if mobile {
            let distance = w.progress["distance_m"]
                .as_f64()
                .map(|v| format!("{v:.3} m"))
                .unwrap_or_else(|| "Target out of view".into());
            format!(
                "{} · {}\nRGB distance {}\nRequested {:.2} m",
                w.progress["color"].as_str().unwrap_or("Target"),
                w.progress["state"].as_str().unwrap_or(""),
                distance,
                w.progress["standoff_m"].as_f64().unwrap_or_default()
            )
        } else if standing {
            format!(
                "Shoulder {:+.4} rad · pelvis tilt {:.1}°\n{} · {:.1} s simulated",
                w.progress["measured_rad"].as_f64().unwrap_or_default(),
                w.progress["tilt_deg"].as_f64().unwrap_or_default(),
                if w.progress["both_feet"] == true {
                    "Both feet loaded"
                } else {
                    "Checking foot contact"
                },
                w.progress["step"].as_f64().unwrap_or_default() * 0.005
            )
        } else if let Some(angle) = w.progress["measured_rad"].as_f64() {
            let lang = dorobot_studio_core::i18n::language();
            let step = w.progress["step"].as_u64().unwrap_or(0);
            let total_steps = w.evidence["steps"].as_u64().unwrap_or(121);
            let target = w.progress["target_rad"]
                .as_f64()
                .or_else(|| w.evidence["requested_delta"].as_f64())
                .or_else(|| w.plan["delta_rad"].as_f64())
                .unwrap_or(0.1);
            let err = angle - target;
            let joint = w.evidence["joint"]
                .as_str()
                .or_else(|| w.plan["joint"].as_str())
                .unwrap_or("left_j2_pitch");
            let backend = match w.evidence["backend"].as_str() {
                Some("metal") => "Nexus3D · Apple Metal",
                Some("cpu") => "Nexus3D · CPU",
                _ => "Nexus3D Native",
            };
            let status_line = match w.evidence["task_success"].as_bool() {
                Some(true) if !w.busy() => dorobot_studio_core::i18n::text(lang, "✓ Passed · within joint limits"),
                Some(false) if !w.busy() => dorobot_studio_core::i18n::text(lang, "✕ Failed · review in Evidence"),
                _ => dorobot_studio_core::i18n::text(lang, "● Running live dynamics…"),
            };
            let env_n = w.evidence["environment_objects"]
                .as_array()
                .map(|a| a.len() as u64)
                .or_else(|| w.progress["env_objects"].as_u64())
                .unwrap_or(0);
            let gravity_z = w.evidence["gravity_z"].as_f64().unwrap_or(0.0);
            let contacts_n = w.evidence["environment_contacts"]
                .as_object()
                .map(|m| m.len() as u64)
                .or_else(|| w.progress["env_contacts"].as_u64())
                .unwrap_or(0);
            let env_line = if env_n > 0 || gravity_z.abs() > 0.05 {
                if lang == dorobot_studio_core::i18n::Language::Chinese {
                    format!("\n环境：{env_n} 个物体 · g={gravity_z:.2} m/s² · 碰撞 {contacts_n}")
                } else {
                    format!("\nEnv: {env_n} object(s) · g={gravity_z:.2} m/s² · contacts {contacts_n}")
                }
            } else {
                String::new()
            };
            if lang == dorobot_studio_core::i18n::Language::Chinese {
                format!(
                    "{status_line}\n\n引擎：{backend}\n关节：{joint}\n目标角度：{target:+.4} rad\n实测角度：{angle:+.5} rad\n跟踪误差：{err:+.5} rad\n物理步数：{step} / {total_steps}{env_line}"
                )
            } else {
                format!(
                    "{status_line}\n\nEngine: {backend}\nJoint: {joint}\nTarget: {target:+.4} rad\nMeasured: {angle:+.5} rad\nError: {err:+.5} rad\nPhysics steps: {step} / {total_steps}{env_line}"
                )
            }
        } else {
            let lang = dorobot_studio_core::i18n::language();
            let joint = w.plan["joint"].as_str().unwrap_or("left_j2_pitch");
            let target = w.plan["delta_rad"].as_f64().unwrap_or(0.1);
            if lang == dorobot_studio_core::i18n::Language::Chinese {
                format!("就绪 · Nexus3D 原生仿真\n关节：{joint}\n目标角度：{target:+.3} rad\n点击“开始运行”执行闭环物理仿真。")
            } else {
                format!("Ready · Nexus3D Native\nJoint: {joint}\nTarget: {target:+.3} rad\nClick Start run to execute closed-loop physics.")
            }
        };
        self.label(cx, ids!(detail), &text);
        self.root
            .button(cx, ids!(start_run))
            .set_enabled(cx, !w.busy() && (scene_mode || w.prepared.is_some()));
        self.root
            .widget(cx, ids!(stop_run))
            .set_visible(cx, w.busy());
        let has_result = !w.busy() && w.evidence["task_success"].is_boolean();
        let light = frame::light_mode();
        let promote_start: f64 = if has_result { 0.0 } else { 1.0 };
        let mut start_w = self.root.widget(cx, ids!(start_run));
        script_apply_eval!(cx, start_w, {
            draw_bg +: { light: #(light), promote: #(promote_start) }
            draw_text +: { light: #(light), promote: #(promote_start) }
        });
        self.root.button(cx, ids!(start_run)).set_text(
            cx,
            match (is_nano, w.mobile_grasp, zh) {
                (_, _, true) if dual_task => "运行双臂搬运并生成 Skill",
                (_, _, false) if dual_task => "Run dual arms + Skill",
                (true, Some(true), true) => "按当前场景导航抓取",
                (true, Some(true), false) => "Navigate and pick",
                (true, Some(false), true) => "按当前场景原地抓取",
                (true, Some(false), false) => "Stationary pick",
                (true, None, true) if w.plan["joint"].is_string() => "开始关节测试",
                (true, None, false) if w.plan["joint"].is_string() => "Start joint test",
                _ if has_result => "Run again",
                _ => "Start run",
            },
        );
        self.root
            .widget(cx, ids!(open_evidence))
            .set_visible(cx, has_result);
        self.root
            .button(cx, ids!(open_evidence))
            .set_enabled(cx, has_result);
    }
}
