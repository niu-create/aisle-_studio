//! Evidence tab (Run evidence, Batch evaluation, Decision RGB, and ReplayScrubber) synchronization.
use super::*;

fn collect_run_video_frames(run_dir: &std::path::Path, video_disabled: bool) -> Vec<PathBuf> {
    if video_disabled {
        return Vec::new();
    }
    let cam_dir = run_dir.join("camera");
    let mut frames = Vec::new();
    if let Ok(entries) = std::fs::read_dir(&cam_dir) {
        for entry in entries.flatten() {
            let path = entry.path();
            if path
                .extension()
                .and_then(|s| s.to_str())
                .is_some_and(|e| e.eq_ignore_ascii_case("png") || e.eq_ignore_ascii_case("jpg"))
            {
                frames.push(path);
            }
        }
    }
    frames.sort();
    if frames.is_empty() {
        let fallback = run_dir.join("frame.png");
        if fallback.is_file() {
            frames.push(fallback);
        }
    }
    frames
}

fn map_timeline_index(index: usize, timeline_len: usize, target_len: usize) -> usize {
    if target_len <= 1 || timeline_len <= 1 {
        return 0;
    }
    ((index * (target_len - 1) + (timeline_len - 1) / 2) / (timeline_len - 1)).min(target_len - 1)
}

/// Milliseconds per timeline step so that an episode with a video trace replays in simulated
/// real time. The timeline has one entry per curve sample or video frame, whichever is finer,
/// and spans `physics_steps` ticks of 10 ms, so its pace must not depend on the rate the trace
/// was recorded at: a 10 fps trace of 1.2 s of motion still takes 1.2 s. Without a finished
/// run to measure against, fall back to one step per recorded frame.
fn replay_step_ms(timeline_len: usize, physics_steps: Option<f64>, video_fps: u32) -> u64 {
    match physics_steps {
        Some(steps) if steps > 1.0 && timeline_len > 1 => {
            (((steps - 1.0) * 10.0) / (timeline_len - 1) as f64).round().max(1.0) as u64
        }
        _ => (1000 / u64::from(video_fps.max(1))).max(16),
    }
}

impl Panel {
    pub(crate) fn sync_evidence(
        &mut self,
        cx: &mut Cx,
        w: &Workbench,
        _robot_caps: RobotCapabilities,
        light: f64,
        standing: bool,
        transfer: bool,
        mobile: bool,
    ) {
        let decision = w.decision.is_some();
        let can_pin = w.can_pin_room();
        let pinned = w.room_baseline.is_some();
        let show_baseline = !decision && !w.show_evaluation && !w.show_device && (can_pin || pinned);
        self.root.widget(cx, ids!(room_baseline)).set_visible(cx, show_baseline);
        let button = self.root.button(cx, ids!(room_baseline));
        button.set_enabled(cx, !w.busy() && (can_pin || pinned));
        button.set_text(
            cx,
            if pinned {
                "Clear room baseline"
            } else {
                "Use as room baseline"
            },
        );
        let paired_room = w.transfer_comparison.as_ref().and_then(|pair| pair.room.as_ref());
        if paired_room.is_none() || self.detailed_trial.as_ref() != w.selected.as_ref() {
            self.detailed_trial = None;
        }
        self.root
            .widget(cx, ids!(room_details))
            .set_visible(cx, show_baseline && paired_room.is_some());
        self.root.button(cx, ids!(room_details)).set_text(
            cx,
            if self.detailed_trial.is_some() {
                "Room comparison"
            } else {
                "Trial details"
            },
        );
        let has_packets = w
            .transfer_comparison
            .as_ref()
            .is_some_and(|c| c.packets.iter().any(Option::is_some));
        self.root
            .widget(cx, ids!(decision_card))
            .set_visible(cx, decision);
        self.root
            .widget(cx, ids!(decision_rgb))
            .set_visible(cx, has_packets);
        self.root
            .button(cx, ids!(decision_rgb))
            .set_enabled(cx, !w.busy() && has_packets);
        let has_frames = w
            .transfer_comparison
            .as_ref()
            .is_some_and(|c| c.frames.iter().any(Option::is_some));
        self.root.widget(cx, ids!(change_bar)).set_visible(
            cx,
            (has_frames || has_packets) && !decision && !w.show_device && !w.show_evaluation,
        );
        let trial = !decision && !w.show_evaluation && !w.show_device;
        self.root.widget(cx, ids!(summary)).set_visible(cx, trial);
        self.root.widget(cx, ids!(skill_bar)).set_visible(cx, trial && w.can_generate_skill());
        if trial && w.can_generate_skill() {
            use dorobot_studio_core::i18n::{language, Language};
            let zh = language() == Language::Chinese;
            let generate = self.root.button(cx, ids!(generate_skill));
            generate.set_enabled(cx, !w.busy());
            let dual = w.evidence["task_mode"] == "dual_transfer";
            generate.set_text(cx, match (dual, zh) {
                (true, true) => "生成双臂 Skill", (true, false) => "Dual-arm Skill",
                (false, true) => "生成 Skill", _ => "Generate Skill",
            });
            let mode = w.evidence["task_mode"].as_str();
            let pair = matches!(mode, Some("pair_transfer" | "stack_transfer"));
            let choose = self.root.button(cx, ids!(choose_skill_data));
            let can_choose = w.can_choose_skill_data();
            self.root.widget(cx, ids!(choose_skill_data)).set_visible(cx, can_choose);
            choose.set_enabled(cx, !w.busy());
            choose.set_text(cx, match (zh, pair) {
                (true, true) => "生成同批 Skill",
                (true, false) => "选择数据…",
                (false, true) => "Export batch",
                (false, false) => "Choose data…",
            });
            self.root.widget(cx, ids!(open_skill)).set_visible(cx, w.skill_package.is_some());
            self.root.button(cx, ids!(open_skill)).set_text(cx, if zh { "打开 Skill 目录" } else { "Open Skill folder" });
            let note = if w.generating_skill() {
                if zh { "正在选择或校验 Skill 数据…".into() } else { "Selecting or checking examples…".into() }
            } else if let Some(error) = &w.error {
                error.clone()
            } else if let Some((_, count, skipped)) = &w.skill_package {
                if zh { format!("已生成 ZIP · {count} 条示范 · 排除 {skipped} 条") }
                else { format!("ZIP ready · {count} examples · {skipped} excluded") }
            } else if dual {
                w.evidence["skill_error"].as_str().unwrap_or(if zh { "双臂仿真 · 左白右黑" } else { "Dual-arm simulation" }).into()
            } else if mode == Some("stack_transfer") {
                if zh { "本次叠放 · 白块上台，黑块叠在白块上 · 不含视频".into() }
                else { "This run · stack black on white on the platform · no video".into() }
            } else if mode == Some("pair_transfer") && w.evidence["placement"] != "two_fixed_floor_targets" {
                if zh { "本次搬运 · 白块和黑块并排放置 · 不含视频".into() }
                else { "This run · place white and black side by side · no video".into() }
            } else if !can_choose {
                if zh { "使用本次成功记录生成仿真参考 Skill，包含任务结果和已有轨迹，无需视频。".into() }
                else { "Export this run’s result and available trajectory as a simulation reference. No video required.".into() }
            } else if zh {
                "直接生成当前记录，或选择历史记录和导入数据集".into()
            } else {
                "Export this run directly, or select history or an imported dataset".into()
            };
            self.label(cx, ids!(skill_note), &note);
        }
        self.root
            .widget(cx, ids!(prepare_evidence))
            .set_visible(cx, trial && w.selected.is_none());
        self.root.button(cx, ids!(prepare_evidence)).set_text(
            cx,
            if w.prepared.is_some() {
                "Open Run"
            } else {
                "Open Task"
            },
        );
        self.root
            .widget(cx, ids!(context_label))
            .set_visible(cx, false);
        self.root
            .widget(cx, ids!(room_actions))
            .set_visible(cx, show_baseline);
        for id in [ids!(plot), ids!(trial_bar), ids!(history_bar)] {
            self.root
                .widget(cx, id)
                .set_visible(cx, trial && w.selected.is_some());
        }
        self.root
            .widget(cx, ids!(cohort))
            .set_visible(cx, w.show_evaluation);
        self.root
            .widget(cx, ids!(device))
            .set_visible(cx, w.show_device);
        if let Some((dir, receipt)) = &w.decision {
            self.sync_evidence_decision(cx, dir, receipt);
            return;
        }
        if w.show_device {
            self.device_panel(cx, w, false);
            return;
        }
        if w.show_evaluation {
            self.sync_evidence_evaluation(cx, w);
            return;
        }
        let verdict = match w.evidence["task_success"].as_bool() {
            Some(true) => "Passed",
            Some(false) => "Failed",
            None => {
                if w.selected.is_some() {
                    w.evidence["outcome"].as_str().unwrap_or("Unscored")
                } else {
                    "No runs yet"
                }
            }
        };
        let room = paired_room.filter(|_| self.detailed_trial.is_none());
        let title = room.map(|_| format!("Room comparison · layout {}", w.evidence["seed"]));
        self.label(
            cx,
            ids!(summary_title),
            title.as_deref().unwrap_or("Task outcome"),
        );
        self.label(cx, ids!(verdict), room.map_or(verdict, |r| r.outcome.as_str()));
        let text = if matches!(w.evidence["kind"].as_str(), Some("nano-room-mobile-pick" | "nano-room-stationary-pick" | "nano-right-fixed-transfer" | "nano-right-scene-transfer" | "nano-right-scene-probe" | "nano-left-scene-transfer")) {
            fixed_grasp_summary(&w.evidence, dorobot_studio_core::i18n::language())
        } else if transfer {
            let mut lines = vec![];
            if w.evidence["wrist_clearance"] == true {
                lines.push("Wrist clearance".to_string());
            }
            let wrist = &w.evidence["wrist_timing"];
            if let Some(fixture) = wrist["fixture"].as_str() {
                let outcome = if wrist["received"] == 0 {
                    "no pick samples"
                } else if wrist["timed_out"] == true {
                    "stopped on timeout"
                } else if wrist["recoveries"].as_u64().unwrap_or(0) > 0 {
                    "resumed on fresh RGB"
                } else {
                    "fresh"
                };
                lines.push(format!("Left wrist RGB · {fixture} · {outcome}"));
            }
            if let Some(cubes) = w.evidence["moving_grasp"]["cubes"].as_object() {
                for (color, slide) in cubes {
                    let contact = &slide["first_contact"];
                    let verdict = if slide["passed"] == true {
                        "confirmed"
                    } else {
                        "incomplete"
                    };
                    if let Some(speed) = contact["prior_velocity_y_m_s"].as_f64() {
                        lines.push(format!(
                            "{color} moving grasp {verdict} · {:+.1} mm/s before contact · {} two-finger lift steps",
                            1000. * speed,
                            slide["first_attempt_lift_ticks"].as_u64().unwrap_or(0)
                        ));
                    } else {
                        lines.push(format!(
                            "{color} moving grasp {verdict} · no finger contact observed"
                        ));
                    }
                }
            }
            if let Some(checkpoint) = w.evidence["grasp_checkpoint"].as_str() {
                lines.push(format!(
                    "Trained wrist detector {}",
                    checkpoint.get(..8).unwrap_or(checkpoint)
                ));
            }
            for color in w.evidence["requested"]
                .as_array()
                .into_iter()
                .flatten()
                .filter_map(|s| s.as_str())
            {
                let record = &w.evidence["cubes"][color];
                let contacts = record["table_contact_tail_ticks"].as_u64().unwrap_or(0);
                let state = if record["passed"] == true {
                    "settled"
                } else {
                    "incomplete"
                };
                let inset = record["nearest_table_edge_m"]
                    .as_f64()
                    .map_or_else(String::new, |m| {
                        format!(" · {:.0} mm inside rim", m * 1000.0)
                    });
                lines.push(format!(
                    "{color} · {state} · {contacts}/100 table contacts{inset}"
                ));
            }
            lines.push(format!(
                "Layout {} · wheel support {}/{} steps",
                w.evidence["seed"],
                w.evidence["wheel_supported_ticks"],
                w.evidence["physics_ticks"]
            ));
            if let Some(gaps) = w.evidence["unsupported_wheel_ranges"].as_array() {
                for gap in gaps.iter().take(2) {
                    if let (Some(start), Some(end), Some(phase)) = (
                        gap["first_step"].as_u64(),
                        gap["last_step"].as_u64(),
                        gap["phase"].as_str(),
                    ) {
                        let ticks = if start == end {
                            start.to_string()
                        } else {
                            format!("{start}–{end}")
                        };
                        lines.push(format!("Wheel support lost · {phase} · tick {ticks}"));
                    }
                }
                if gaps.len() > 2 {
                    lines.push(format!("{} more intervals in result.json", gaps.len() - 2));
                }
            }
            let audit = &w.evidence["actuator_audit"];
            if audit.is_object() {
                lines.push(format!(
                    "Motor audit {} · {} recorded writes",
                    if audit["passed"] == true {
                        "passed"
                    } else {
                        "failed"
                    },
                    audit["applied_rows"],
                ));
            }
            if let Some(contacts) = w.evidence["robot_furniture_contacts"].as_object() {
                if contacts.is_empty() {
                    lines.push("No furniture contacts".into());
                } else {
                    for (pair, ticks) in contacts {
                        lines.push(format!(
                            "Contact during {} · {ticks} steps",
                            pair.replace('/', " / ")
                        ));
                    }
                }
            }
            if let Some(reason) = w.evidence["error"].as_str() {
                lines.push(reason.to_owned());
            }
            lines.join("\n")
        } else if mobile {
            let mut detail = format!(
                "{} cube · requested {:.3} m · final distance {:.3} m\nWheel support {}/{} physics steps · {} obstacle-contact steps",
                w.evidence["color"].as_str().unwrap_or(""),
                w.evidence["standoff_m"].as_f64().unwrap_or_default(),
                w.evidence["final_distance_m"].as_f64().unwrap_or_default(),
                w.evidence["wheel_supported_ticks"],
                w.evidence["physics_ticks"],
                w.evidence["obstacle_contact_ticks"]
            );
            let motion = &w.evidence["target_motion"];
            if let Some(displacement) = motion["displacement_y_m"].as_f64() {
                detail.push_str(&format!(
                    "\nCube travel {:+.1} cm along Y · localized in {}/{} moving exposures",
                    displacement * 100.,
                    motion["localized_moving_exposures"],
                    motion["moving_exposures"]
                ));
                if let Some(error) = motion["max_moving_error_m"].as_f64() {
                    detail.push_str(&format!(" · worst error {:.1} mm", error * 1000.));
                }
            }
            let timing = &w.evidence["sensor_timing"];
            if let Some(fixture) = timing["fixture"].as_str() {
                let held: u64 = timing["rejected"]
                    .as_object()
                    .into_iter()
                    .flat_map(|m| m.values())
                    .filter_map(|n| n.as_u64())
                    .sum();
                let recovered = timing["recoveries"].as_u64().unwrap_or_default();
                let noun = if recovered == 1 { "recovery" } else { "recoveries" };
                detail.push_str(&format!(
                    "\nCamera timing {fixture} · {held} withheld observations · {recovered} {noun}"
                ));
                if timing["timed_out"] == true {
                    detail.push_str(" · stopped after timeout");
                }
            }
            detail
        } else if standing {
            let mut summary = format!(
                "{} · requested {:+.3} rad · measured {:+.4} rad\nBoth feet loaded {}/{} steps\nPeak tilt {:.1}° · maximum pelvis drift {:.1} cm",
                w.evidence["joint"].as_str().unwrap_or("Shoulder"),
                w.evidence["requested_delta"].as_f64().unwrap_or_default(),
                w.evidence["measured_delta"].as_f64().unwrap_or_default(),
                w.evidence["both_feet_loaded_steps"],
                w.evidence["steps"],
                w.evidence["peak_tilt_deg"].as_f64().unwrap_or_default(),
                w.evidence["max_pelvis_drift_m"].as_f64().unwrap_or_default() * 100.
            );
            if let Some(target) = w.evidence["trunk_yaw_target_rad"]
                .as_f64()
                .filter(|&v| v != 0.0)
            {
                if let Some(actual) = w.evidence["settled_trunk_yaw_rad"].as_f64() {
                    summary.push_str(&format!(
                        "\nWaist turn · {:.1}° requested · {:.1}° measured",
                        target.to_degrees(),
                        actual.to_degrees()
                    ));
                }
            }
            if w.evidence["trunk_pitch_target_rad"]
                .as_f64()
                .is_some_and(|v| v != 0.0)
            {
                if let Some(measured) = w.evidence["settled_trunk_pitch_rad"].as_f64() {
                    summary.push_str(&format!(
                        "\nUpright trunk · measured waist pitch {measured:+.3} rad"
                    ));
                }
            }
            if let Some(joules) = w.evidence["estimated_positive_joint_work_j"].as_f64() {
                summary.push_str(&format!("\nEstimated positive joint work {joules:.2} J"));
            }
            if let Some(error) = w.evidence["wrist_reach"]["max_final_100_error_m"].as_f64() {
                summary.push_str(&format!(
                    "\nWrist error in final 0.50 s · {:.1} mm",
                    error * 1000.
                ));
            }
            if w.evidence["reach_checkpoint"].is_string() {
                summary.push_str("\nController uses the trained shoulder correction");
            }
            let impact = &w.evidence["disturbance"];
            if impact.is_object() {
                if let Some(links) = impact["links"].as_array() {
                    let labels = links
                        .iter()
                        .filter_map(|link| link.as_str())
                        .map(|name| name.trim_end_matches("_link").replace('_', " "))
                        .collect::<Vec<_>>();
                    if labels.is_empty() {
                        summary.push_str("\nNo block contact recorded");
                    } else {
                        summary.push_str(&format!("\nBlock contacted {}", labels.join(", ")));
                    }
                }
                let recovery = impact["recovery_s"]
                    .as_f64()
                    .map(|t| format!("stable after {t:.2} s"))
                    .unwrap_or_else(|| "recovery unconfirmed".into());
                summary.push_str(&format!(
                    "\nImpact {:.3} N·s · {recovery}",
                    impact["normal_impulse_sum_ns"].as_f64().unwrap_or(0.0)
                ));
            }
            summary
        } else if let Some(angle) = w.evidence["measured_delta"].as_f64() {
            let lang = dorobot_studio_core::i18n::language();
            let req = w.evidence["requested_delta"].as_f64().unwrap_or_default();
            let err = angle - req;
            let robot = w.evidence["robot"].as_str().unwrap_or("");
            let joint = w.evidence["joint"].as_str().unwrap_or("");
            let fixture_raw = w.evidence["fixture"].as_str().unwrap_or("standard");
            let frames = w.evidence["frames"].as_u64().unwrap_or(0);
            let steps = w.evidence["steps"].as_u64().unwrap_or(0);
            let ok_lim = w.evidence["within_limits"].as_bool() == Some(true);
            let backend = match w.evidence["backend"].as_str() {
                Some("metal") => "Apple Metal",
                Some("cpu") => "CPU",
                _ => "Nexus3D",
            };
            let env_objs = w.evidence["environment_objects"]
                .as_array()
                .map_or(0, Vec::len);
            let gravity_z = w.evidence["gravity_z"].as_f64().unwrap_or(0.0);
            let contact_line = w.evidence["environment_contacts"]
                .as_object()
                .filter(|m| !m.is_empty())
                .map(|m| {
                    let list = m
                        .iter()
                        .map(|(k, v)| format!("{k} ({} obs)", v.as_u64().unwrap_or(0)))
                        .collect::<Vec<_>>()
                        .join(", ");
                    if lang == dorobot_studio_core::i18n::Language::Chinese {
                        format!("\n⚠ 环境碰撞：{list}")
                    } else {
                        format!("\n⚠ Obstacle contact: {list}")
                    }
                })
                .unwrap_or_default();
            let env_line = if env_objs > 0 || gravity_z.abs() > 0.05 {
                if lang == dorobot_studio_core::i18n::Language::Chinese {
                    format!("\nNexus 环境：{env_objs} 个物体 · 重力 {gravity_z:.2} m/s²")
                } else {
                    format!("\nNexus env: {env_objs} object(s) · gravity {gravity_z:.2} m/s²")
                }
            } else {
                String::new()
            };
            if lang == dorobot_studio_core::i18n::Language::Chinese {
                let fx = if fixture_raw == "compliant" { "柔顺夹具" } else { "标准夹具" };
                let lim = if ok_lim { "符合关节限位" } else { "超出关节限位" };
                format!(
                    "{robot} · {joint} · {fx} · {backend}\n目标 {req:+.3} rad    实测 {angle:+.5} rad    误差 {err:+.5} rad    {frames} 帧观测\n全程 {steps} 个物理步均{lim}。{env_line}{contact_line}"
                )
            } else {
                format!(
                    "{robot} · {joint} · {fixture_raw} fixture · {backend}\nRequested {req:+.3} rad    Measured {angle:+.5} rad    Error {err:+.5} rad    {frames} observations\nLimits {} over {steps} physics steps.{env_line}{contact_line}",
                    if ok_lim { "respected" } else { "exceeded" },
                )
            }
        } else {
            w.evidence["reason"]
                .as_str()
                .map(dorobot_studio_core::i18n::tr)
                .unwrap_or_else(|| {
                    dorobot_studio_core::i18n::tr("Run a prepared controller to record its outcome.")
                })
        };
        let status = if let Some(comparison) = &w.transfer_comparison {
            for (id, side, label) in [
                (
                    ids!(previous_change) as &[LiveId],
                    RevisionSide::Previous,
                    if comparison.room.is_some() {
                        "baseline"
                    } else {
                        "previous"
                    },
                ),
                (ids!(current_change), RevisionSide::Current, "current"),
            ] {
                let frame = w.change_frame(side);
                self.root.widget(cx, id).set_visible(cx, frame.is_some());
                if let Some(frame) = frame {
                    let verb = if w.dataset_for(&frame.trial).is_some() {
                        "Replay"
                    } else {
                        "Export"
                    };
                    self.root.button(cx, id).set_text(
                        cx,
                        &format!("{verb} {label} · tick {}", frame.sample_tick),
                    );
                    self.root.button(cx, id).set_enabled(cx, !w.busy());
                }
            }
            comparison.summary.clone()
        } else if let Some(note) = &w.room_pair_note {
            note.clone()
        } else if let Some(diff) = w.comparison {
            format!(
                "Compared with previous matching trial: {diff:+.6} rad. Open the run folder for controller.json, trajectory.json and frame.png."
            )
        } else if let Some(request) = w.evidence["spec_request_id"].as_str() {
            format!(
                "SPEC request {request} · {} · package {}. Open the run folder for the bridge receipt.",
                w.evidence["spec_skill"]["package"]["source"]
                    .as_str()
                    .unwrap_or(""),
                w.evidence["spec_skill"]["package"]["package_sha256"]
                    .as_str()
                    .unwrap_or("")
            )
        } else if w.evidence["task_success"].is_boolean() {
            "Open the run folder for controller.json, trajectory.json and frame.png.".to_owned()
        } else {
            String::new()
        };
        let msg = if w.busy() {
            &w.status
        } else {
            w.error.as_ref().unwrap_or(&status)
        };
        self.label(cx, ids!(status), msg);
        self.root
            .widget(cx, ids!(export))
            .set_visible(cx, w.dataset.is_none() && w.evidence["recording"] == true);
        self.root
            .button(cx, ids!(export))
            .set_enabled(cx, !w.busy());
        self.root
            .widget(cx, ids!(replay))
            .set_visible(cx, w.dataset.is_some());
        self.root
            .button(cx, ids!(replay))
            .set_enabled(cx, !w.busy());
        self.label(cx, ids!(detail), room.map_or(text.as_str(), |r| r.detail.as_str()));
        let trace: Vec<_> = w.trace.iter().map(|&x| x as f64).collect();
        let video_disabled = w.evidence["video_trace"].as_bool() == Some(false);
        let expected_vframes = w.evidence["video_frames"].as_u64().unwrap_or(0) as usize;
        let now = std::time::Instant::now();
        let need_scan = self.run_video_dir != w.selected
            || (w.busy()
                && self
                    .run_video_scan_at
                    .is_none_or(|t| now.duration_since(t).as_millis() >= 250))
            || (expected_vframes > self.run_video_frames.len() && !video_disabled);
        if need_scan {
            self.run_video_dir = w.selected.clone();
            self.run_video_scan_at = Some(now);
            self.run_video_frames = w
                .selected
                .as_deref()
                .map(|dir| collect_run_video_frames(dir, video_disabled))
                .unwrap_or_default();
            if self.run_video_frames.is_empty() {
                self.root.video_player(cx, ids!(ev_video)).clear(cx);
                self.run_video_shown = None;
            }
        }
        let has_video = !self.run_video_frames.is_empty();
        let has_trace = !trace.is_empty();
        let video_fps = w.evidence["video_fps"]
            .as_u64()
            .map(|v| (v as u32).clamp(1, 60))
            .unwrap_or(20);
        let lang = dorobot_studio_core::i18n::language();
        let room_movie = has_video && !has_trace && matches!(w.evidence["kind"].as_str(),
            Some("nano-room-mobile-pick" | "nano-room-stationary-pick"));
        let effective_mode = if room_movie {
            EvidenceViewMode::Video
        } else if has_video {
            self.ev_view_mode
        } else {
            EvidenceViewMode::Curve
        };
        let show_video = has_video && matches!(effective_mode, EvidenceViewMode::Both | EvidenceViewMode::Video);
        let show_curve = !has_video || matches!(effective_mode, EvidenceViewMode::Both | EvidenceViewMode::Curve);
        self.root.widget(cx, ids!(ev_video_box)).set_visible(cx, show_video);
        self.root.widget(cx, ids!(ev_curve_box)).set_visible(cx, show_curve);
        self.root.widget(cx, ids!(trace)).set_visible(cx, has_trace);
        frame::sync_nav_button(cx, &self.root.widget(cx, ids!(ev_view_both)), effective_mode == EvidenceViewMode::Both, light);
        frame::sync_nav_button(cx, &self.root.widget(cx, ids!(ev_view_video)), effective_mode == EvidenceViewMode::Video, light);
        frame::sync_nav_button(cx, &self.root.widget(cx, ids!(ev_view_curve)), effective_mode == EvidenceViewMode::Curve, light);
        frame::set_button_enabled(cx, &self.root.widget(cx, ids!(ev_view_both)), has_video);
        frame::set_button_enabled(cx, &self.root.widget(cx, ids!(ev_view_video)), has_video);
        frame::set_button_enabled(cx, &self.root.widget(cx, ids!(ev_view_curve)), true);
        self.root.widget(cx, ids!(ev_view_both)).set_visible(cx, !room_movie);
        self.root.widget(cx, ids!(ev_view_curve)).set_visible(cx, !room_movie);
        let video_status = if has_video && w.evidence["engine"].as_str().is_some_and(|s| s.starts_with("Nexus3D")) && w.evidence["kinematics"].is_string() {
            let frames = self.run_video_frames.len();
            if lang == dorobot_studio_core::i18n::Language::Chinese {
                format!("Nexus3D · 整机与夹爪近景 · {frames} 帧 · {video_fps} fps")
            } else { format!("Nexus3D · overview and gripper · {frames} frames · {video_fps} fps") }
        } else if room_movie {
            let frames = self.run_video_frames.len();
            if lang == dorobot_studio_core::i18n::Language::Chinese {
                format!("整机全程回放 · 抓取时同步腕部视角 · {frames} 帧 · {video_fps} fps")
            } else {
                format!("Full run · synchronized wrist view during pickup · {frames} frames · {video_fps} fps")
            }
        } else if has_video {
            if lang == dorobot_studio_core::i18n::Language::Chinese {
                format!("视频轨迹已录制 · {} 帧 · {} fps", self.run_video_frames.len(), video_fps)
            } else {
                format!("Video trace · {} frames · {} fps", self.run_video_frames.len(), video_fps)
            }
        } else if video_disabled {
            if lang == dorobot_studio_core::i18n::Language::Chinese {
                "该任务已关闭视频轨迹录制（仅记录曲线）".into()
            } else {
                "Video trace turned off for this task (curve only)".into()
            }
        } else if lang == dorobot_studio_core::i18n::Language::Chinese {
            "暂无已录制的视频帧".into()
        } else {
            "No video frames recorded".into()
        };
        self.label(cx, ids!(ev_video_status), &video_status);
        self.label(
            cx,
            ids!(trace_label),
            if let Some(joint) = w.evidence["graph_joint"].as_str() {
                joint
            } else if transfer {
                "Target surface contacts"
            } else if mobile {
                "RGB-estimated range · metres"
            } else {
                "Measured joint angle · radians"
            },
        );
        let (scale_left, scale_right) = if transfer && !trace.is_empty() {
            (
                format!("Final table contacts {}", trace[trace.len() - 1]),
                format!("{:.1} s simulated", w.evidence["physics_ticks"].as_f64().unwrap_or_default() * 0.01),
            )
        } else if mobile && !trace.is_empty() {
            (
                format!("First {:.3} m", trace[0]),
                format!("Last {:.3} m", trace[trace.len() - 1]),
            )
        } else if standing && !trace.is_empty() {
            (
                "0.00 s".into(),
                format!("10.00 s · {:+.4} rad", trace[trace.len() - 1]),
            )
        } else if let (Some(start), Some(end)) = (trace.first(), trace.last()) {
            let dt = if w.evidence["graph_joint"].is_string() { 0.002 } else { 0.01 };
            let total_s = w.evidence["steps"].as_f64().unwrap_or(121.0) * dt;
            let goal_hint = w.evidence["requested_delta"]
                .as_f64()
                .map(|g| {
                    if lang == dorobot_studio_core::i18n::Language::Chinese {
                        format!("（目标 {g:+.3} rad）")
                    } else {
                        format!("  (target {g:+.3} rad)")
                    }
                })
                .unwrap_or_default();
            (
                format!("{dt:.3} s · {start:+.5} rad"),
                format!("{total_s:.2} s · {end:+.5} rad{goal_hint}"),
            )
        } else {
            ("Awaiting completed trajectory".into(), String::new())
        };
        self.label(cx, ids!(scale_start), &scale_left);
        self.label(cx, ids!(scale_end), &scale_right);
        let timeline_len = self.run_video_frames.len().max(trace.len());
        let replay_key = (w.selected.clone(), timeline_len);
        if self.run_replay_key.as_ref() != Some(&replay_key) {
            self.run_replay.reset(timeline_len);
            if room_movie {
                self.run_replay.seek_index(0);
                self.run_replay.toggle_play(now);
            } else if timeline_len > 0 {
                self.run_replay.seek_index(timeline_len - 1);
            }
            self.run_replay_key = Some(replay_key);
        } else {
            self.run_replay.set_len(timeline_len);
            let physics_steps = (has_video && !matches!(w.evidence["kind"].as_str(), Some("nano-room-mobile-pick" | "nano-room-stationary-pick"))).then(|| w.evidence["steps"].as_f64()).flatten();
            let step_ms = replay_step_ms(timeline_len, physics_steps, video_fps);
            self.run_replay.advance(now, step_ms);
        }
        let has_timeline = timeline_len > 0;
        self.root
            .widget(cx, ids!(run_scrubber))
            .set_visible(cx, has_timeline);

        let video_idx = if has_video {
            let idx = map_timeline_index(self.run_replay.index, timeline_len, self.run_video_frames.len());
            if show_video {
                let frame_path = &self.run_video_frames[idx];
                if self.run_video_shown.as_ref().map(|(p, i)| (p, *i)) != Some((frame_path, idx)) {
                    if let Ok((fw, fh, rgb)) = dorobot_nexus_native::load_rgb_frame(frame_path) {
                        self.root
                            .video_player(cx, ids!(ev_video))
                            .set_frame(cx, fw, fh, &rgb);
                        self.run_video_shown = Some((frame_path.clone(), idx));
                    }
                }
            }
            Some(idx)
        } else {
            None
        };
        let curve_idx = has_trace
            .then(|| map_timeline_index(self.run_replay.index, timeline_len, trace.len()));
        let clock = if has_timeline {
            let frame_prefix = video_idx
                .map(|vi| {
                    if lang == dorobot_studio_core::i18n::Language::Chinese {
                        format!("视频帧 {} / {}   ·   ", vi + 1, self.run_video_frames.len())
                    } else {
                        format!("frame {} / {}   ·   ", vi + 1, self.run_video_frames.len())
                    }
                })
                .unwrap_or_default();
            if let Some(idx) = curve_idx {
                let val = trace[idx];
                if transfer {
                    let total_s = w.evidence["physics_ticks"].as_f64().unwrap_or_default() * 0.01;
                    let t = if trace.len() > 1 {
                        total_s * idx as f64 / (trace.len() - 1) as f64
                    } else {
                        total_s
                    };
                    format!("{frame_prefix}{t:.2} s   ·   sample {} / {}   ·   {val:.0} on table", idx + 1, trace.len())
                } else if mobile {
                    format!("{frame_prefix}sample {} / {}   ·   range {val:.3} m", idx + 1, trace.len())
                } else if standing {
                    format!("{frame_prefix}sample {} / {}   ·   shoulder {val:+.4} rad", idx + 1, trace.len())
                } else if lang == dorobot_studio_core::i18n::Language::Chinese {
                    format!("{frame_prefix}样本 {} / {}   ·   {val:+.5} rad", idx + 1, trace.len())
                } else {
                    format!("{frame_prefix}sample {} / {}   ·   {val:+.5} rad", idx + 1, trace.len())
                }
            } else {
                frame_prefix.trim_end_matches("   ·   ").to_owned()
            }
        } else {
            String::new()
        };
        self.root
            .replay_scrubber(cx, ids!(run_scrubber))
            .sync(cx, &self.run_replay, &clock);
        let goal = (!transfer && !mobile).then(|| w.evidence["requested_delta"].as_f64()).flatten();
        let spark = self.root.spark(cx, ids!(trace));
        spark.set(cx, &trace, goal, 3, light as f32);
        spark.set_cursor(cx, curve_idx);
        // Only highlight Diagnose & Fix as primary blue when the trial failed;
        // on Passed trials, keep Export episode / Open in Replay as the single primary CTA.
        let promote_diag: f64 = if w.evidence["task_success"] == false { 1.0 } else { 0.0 };
        let mut diag_btn = self.root.widget(cx, ids!(diagnose_ev));
        script_apply_eval!(cx, diag_btn, {
            draw_bg +: { light: #(light), promote: #(promote_diag) }
            draw_text +: { light: #(light), promote: #(promote_diag) }
        });
        let zh = lang == dorobot_studio_core::i18n::Language::Chinese;
        let history = &mut self.run_history;
        if history.sync(&w.history, w.selected.as_ref(), w.busy(), zh) {
            self.root.label(cx, ids!(task_filter_label)).set_text(cx, if zh { "任务" } else { "Task" });
            self.root.label(cx, ids!(range_filter_label)).set_text(cx, if zh { "区间" } else { "Range" });
            for (id, (labels, selected)) in [
                (ids!(task_filter), history.tasks()),
                (ids!(range_filter), history.pages()),
                (ids!(trial_selector), history.runs(zh)),
            ] {
                let drop = self.root.drop_down(cx, id);
                let disabled = w.busy() || labels.is_empty();
                drop.set_labels(cx, labels);
                drop.set_selected_item(cx, selected);
                drop.set_disabled(cx, disabled);
            }
        }
        self.root.button(cx, ids!(previous)).set_enabled(cx, !w.busy() && history.step(-1).is_some());
        self.root.button(cx, ids!(next)).set_enabled(cx, !w.busy() && history.step(1).is_some());
        self.root
            .button(cx, ids!(folder))
            .set_enabled(cx, !w.busy() && w.selected.is_some());
    }

    fn sync_evidence_decision(
        &mut self,
        cx: &mut Cx,
        dir: &PathBuf,
        receipt: &serde_json::Value,
    ) {
        self.root.button(cx, ids!(trial_mode)).set_enabled(cx, true);
        self.label(
            cx,
            ids!(context_label),
            "Onboard policy observations",
        );
        self.label(
            cx,
            ids!(decision_title),
            match receipt["identical_inputs"].as_bool() {
                Some(true) => "Both revisions received identical RGB, encoders and timestamps",
                Some(false) => "The recorded policy inputs differ",
                None => "Recorded policy observation",
            },
        );
        for (side, label, view, name) in [
            (
                "previous",
                ids!(prev_label) as &[LiveId],
                ids!(prev_rgb) as &[LiveId],
                "Previous",
            ),
            ("current", ids!(curr_label), ids!(curr_rgb), "Current"),
        ] {
            let row = &receipt["views"][side];
            self.root.widget(cx, view).set_visible(cx, row.is_object());
            let content = if row.is_object() {
                format!(
                    "{name} revision · physics tick {} · {} s",
                    row["tick"],
                    row["stamp_ns"].as_u64().unwrap_or(0) as f64 / 1e9
                )
            } else {
                format!("{name} revision · no retained exposure")
            };
            self.label(cx, label, &content);
            if row.is_object() && self.decision_preview.as_ref() != Some(dir) {
                let camera = self.root.video_player(cx, view);
                if let Some(mut player) = camera.borrow_mut() {
                    player.clear(cx);
                    if let Ok(rgb) = std::fs::read(dir.join(format!("{side}.rgb"))) {
                        if rgb.len() == 1440 * 360 * 3 {
                            player.set_frame(cx, 1440, 360, &rgb);
                        }
                    }
                };
            }
        }
        self.decision_preview = Some(dir.clone());
        self.label(cx, ids!(status), "");
    }

    fn sync_evidence_evaluation(&mut self, cx: &mut Cx, w: &Workbench) {
        let result = &w.evaluation;
        let comparing = result["comparison"] == true;
        let g1 = result["profile"] == "g1-standing-reach-v1" || result["robot"] == "G1";
        let robot_lbl = result["robot"].as_str().unwrap_or("");
        self.label(
            cx,
            ids!(context_label),
            if !robot_lbl.is_empty() {
                "Nexus simulation   /   Batch evaluation"
            } else {
                "Nexus simulation   /   Batch evaluation"
            },
        );
        let has_archive = !self
            .root
            .text_input(cx, ids!(archive_path))
            .text()
            .trim()
            .is_empty();
        let has_baseline = !self
            .root
            .text_input(cx, ids!(baseline_path))
            .text()
            .trim()
            .is_empty();
        self.root
            .button(cx, ids!(verify_archive))
            .set_enabled(cx, !w.busy() && has_archive);
        self.root
            .button(cx, ids!(compare_archives))
            .set_enabled(cx, !w.busy() && has_archive && has_baseline);
        let failures = result[if comparing { "changes" } else { "failures" }].as_array();
        self.root.button(cx, ids!(earlier_failure)).set_text(
            cx,
            if comparing {
                "Previous case"
            } else {
                "Previous failure"
            },
        );
        self.root.button(cx, ids!(later_failure)).set_text(
            cx,
            if comparing {
                "Next case"
            } else {
                "Next failure"
            },
        );
        let count = failures.map_or(0, Vec::len);
        self.root
            .widget(cx, ids!(failure_bar))
            .set_visible(cx, count > 1);
        self.root
            .button(cx, ids!(earlier_failure))
            .set_enabled(cx, w.failure_index > 0);
        self.root
            .button(cx, ids!(later_failure))
            .set_enabled(cx, w.failure_index + 1 < count);
        if comparing {
            let counts = &result["counts"];
            let archive_id = |side: &str| {
                result[side]["archive_sha256"]
                    .as_str()
                    .and_then(|s| s.get(..8))
                    .unwrap_or("?")
            };
            let mut detail = format!(
                "Baseline {} · {} of {} passed\nCandidate {} · {} of {} passed\nBoth passed {} · gained {} · lost {} · both failed {} · unverified {}",
                archive_id("baseline"),
                result["baseline"]["successes"],
                result["cases"],
                archive_id("candidate"),
                result["candidate"]["successes"],
                result["cases"],
                counts["both_passed"],
                counts["improved"],
                counts["regressed"],
                counts["both_failed"],
                counts["unverified"]
            );
            let receipts = [
                result["baseline"]["archive_integrity"].as_str(),
                result["candidate"]["archive_integrity"].as_str(),
            ];
            if receipts.contains(&Some("Local output receipt")) {
                detail.push_str("\nIncludes a locally supplied camera archive receipt.");
            } else if receipts == [Some("Published Studio output digest"); 2] {
                detail.push_str("\nBoth camera archives match published digests.");
            }
            self.label(cx, ids!(cohort_verdict), "Matched cohort comparison");
            self.label(cx, ids!(cohort_detail), &detail);
            let selected = failures.and_then(|v| v.get(w.failure_index));
            let detail = selected
                .map(|row| {
                    let identity = if g1 {
                        let recipe = &row["recipe"];
                        format!(
                            "impact {} kg at {} m/s · offset {} m",
                            recipe["mass_kg"], recipe["speed_m_s"], recipe["lateral_m"]
                        )
                    } else {
                        format!("seed {}", row["seed"])
                    };
                    let verdict = match row["outcome"].as_str() {
                        Some("improved") => "Candidate gained this case",
                        Some("regressed") => "Candidate lost this case",
                        _ => "Incomplete evidence",
                    };
                    let mut lines = vec![format!(
                        "{verdict} · {} of {count}\nBaseline case {} · candidate case {} · {identity}",
                        w.failure_index + 1,
                        row["baseline_index"],
                        row["candidate_index"]
                    )];
                    for (key, label) in [
                        ("baseline_reasons", "Baseline"),
                        ("candidate_reasons", "Candidate"),
                    ] {
                        if let Some(reasons) = row[key].as_array() {
                            for reason in reasons.iter().filter_map(|v| v.as_str()) {
                                lines.push(format!("{label} · {reason}"));
                            }
                        }
                    }
                    lines.join("\n")
                })
                .unwrap_or_else(|| "All paired cases have matching verified outcomes.".into());
            self.label(cx, ids!(failure_detail), &detail);
            return;
        }
        let (title, mut detail) = if result["cases"].is_number() {
            let title = if result["split"] == "development" {
                "Development results"
            } else if result["split"] == "matched" {
                "Matched evaluation"
            } else if result["qualified"] == true {
                "Qualified"
            } else {
                "Qualification failed"
            };
            (
                title,
                if g1 {
                    format!(
                        "{} of {} passed · {} verified traces\n{} measured guard bypasses{}",
                        result["successes"],
                        result["cases"],
                        result["verified"],
                        result["verified_guard_bypasses"],
                        result["requirement"]
                            .as_u64()
                            .map(|n| format!(" · {n} required"))
                            .unwrap_or_default()
                    )
                } else {
                    format!(
                        "{} of {} passed · 95% Wilson interval {:.1}–{:.1}%\n{} verified trials · {} measured guard bypasses{}",
                        result["successes"],
                        result["cases"],
                        result["interval_95"][0].as_f64().unwrap_or(0.) * 100.,
                        result["interval_95"][1].as_f64().unwrap_or(0.) * 100.,
                        result["verified"],
                        result["verified_guard_bypasses"],
                        result["requirement"]
                            .as_u64()
                            .map(|n| format!(" · {n} required"))
                            .unwrap_or_default()
                    )
                },
            )
        } else {
            ("No evaluation selected", String::new())
        };
        if let (Some(count), Some(receipt)) = (
            result["release_exposures"].as_u64(),
            result["archive_integrity"].as_str(),
        ) {
            detail.push_str(&format!("\n{count} camera packets · {receipt}"));
        }
        self.label(cx, ids!(cohort_verdict), title);
        self.label(cx, ids!(cohort_detail), &detail);
        let failure = failures
            .and_then(|v| v.get(w.failure_index))
            .map(|row| {
                let reasons = row["reasons"]
                    .as_array()
                    .into_iter()
                    .flatten()
                    .filter_map(|v| v.as_str())
                    .collect::<Vec<_>>()
                    .join("\n");
                format!(
                    "Failure {} of {count} · case {}{}\n{reasons}",
                    w.failure_index + 1,
                    row["index"],
                    row["seed"]
                        .as_u64()
                        .map(|s| format!(" · seed {s}"))
                        .unwrap_or_default()
                )
            })
            .unwrap_or_default();
        self.label(cx, ids!(failure_detail), &failure);
    }
}

#[cfg(test)]
mod tests {
    use super::replay_step_ms;

    #[test]
    fn a_video_trace_replays_in_simulated_time_at_any_recorded_rate() {
        // 121 physics steps of 10 ms: 1.2 s from the first sample to the last.
        let total = |timeline_len: usize, fps: u32| {
            replay_step_ms(timeline_len, Some(121.0), fps) * (timeline_len as u64 - 1)
        };
        assert_eq!(total(25, 5), 1200); // 7 frames, timeline follows the 25 curve samples
        assert_eq!(total(25, 10), 1200); // 13 frames
        assert_eq!(total(25, 20), 1200); // 25 frames
        assert_eq!(total(41, 30), 1200); // 41 frames
        assert_eq!(total(121, 60), 1200); // a frame per step: 10 ms, below one display frame
    }

    #[test]
    fn without_a_finished_run_the_pace_follows_the_recorded_rate() {
        assert_eq!(replay_step_ms(14, None, 20), 50);
        assert_eq!(replay_step_ms(14, None, 10), 100);
        assert_eq!(replay_step_ms(14, None, 60), 16);
        assert_eq!(replay_step_ms(1, Some(121.0), 20), 50);
    }
}
