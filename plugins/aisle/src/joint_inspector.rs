use super::*;
use serde_json::Value;

fn joint_bounds(joint: &Value) -> (f32, f32, &'static str) {
    let kind = joint["type"].as_str().unwrap_or_default();
    let limits = &joint["limits"];
    let (default_lo, default_hi, unit) = if kind == "prismatic" {
        (0.0_f32, 0.05_f32, "m")
    } else {
        (-std::f32::consts::PI, std::f32::consts::PI, "rad")
    };
    let lo = limits["lower"].as_f64().map(|v| v as f32).unwrap_or(default_lo);
    let hi = limits["upper"].as_f64().map(|v| v as f32).unwrap_or(default_hi);
    if hi > lo + 1e-6 {
        (lo, hi, unit)
    } else {
        (default_lo, default_hi, unit)
    }
}

fn filtered_joints<'a>(w: &'a Workbench, query: &str) -> Vec<&'a Value> {
    let q = query.to_lowercase();
    w.scene["joints"]
        .as_array()
        .into_iter()
        .flatten()
        .filter(|joint| {
            let name = joint["name"].as_str().unwrap_or_default().to_lowercase();
            q.split_whitespace().all(|word| name.contains(word))
        })
        .collect()
}

fn joint_details(joint: &Value) -> String {
    let kind = joint["type"].as_str().unwrap_or_default();
    let limits = &joint["limits"];
    let (position_unit, speed_unit, effort_unit) = if kind == "prismatic" {
        ("m", "m/s", "N")
    } else {
        ("rad", "rad/s", "N·m")
    };
    let bound = |key: &str, unit: &str| {
        limits[key]
            .as_f64()
            .map(|v| format!("{v} {unit}"))
            .unwrap_or_else(|| "Unspecified".into())
    };
    let position = if kind == "continuous" {
        "Position · continuous rotation".into()
    } else {
        format!(
            "Lower · {}\nUpper · {}",
            bound("lower", position_unit),
            bound("upper", position_unit)
        )
    };
    format!(
        "{kind}\n\n{position}\nSpeed limit · {}\nEffort limit · {}\n\nParent · {}\nChild · {}",
        bound("velocity", speed_unit),
        bound("effort", effort_unit),
        joint["parent"].as_str().unwrap_or_default(),
        joint["child"].as_str().unwrap_or_default()
    )
}

impl Panel {
    pub(super) fn handle_joint_inspector(
        &mut self,
        cx: &mut Cx,
        actions: &Actions,
        b: &mut dyn Backend,
    ) -> bool {
        if self.root.button(cx, ids!(joint_mode)).clicked(actions) {
            let Some(w) = b.aisle() else { return false };
            self.joint_robot = Some(w.robot);
            self.joint_index = 0;
            self.root.text_input(cx, ids!(joint_query)).set_text(cx, "");
            b.dispatch(Intent::Aisle(Action::Inspect));
            return true;
        }
        if self.joint_robot.is_none() {
            return false;
        }
        if self.root.button(cx, ids!(robot_mode)).clicked(actions) {
            self.joint_robot = None;
            return false; // Let the regular mode action select the requested view.
        }
        if self.root.button(cx, ids!(joint_reset)).clicked(actions) {
            if let Some(mut view) = self.root.robot_view(cx, ids!(robot)).borrow_mut() {
                let count = view.joint_angles().len();
                if count > 0 {
                    view.set_joint_angles(cx, &vec![0.0_f32; count]);
                }
            }
            return true;
        }
        if let Some(norm) = self.root.slider(cx, ids!(joint_slider)).slided(actions) {
            if let Some(w) = b.aisle() {
                let query = self.root.text_input(cx, ids!(joint_query)).text();
                let matches = filtered_joints(w, &query);
                let idx = self.joint_index.min(matches.len().saturating_sub(1));
                if let Some(joint) = matches.get(idx) {
                    if let Some(name) = joint["name"].as_str() {
                        let (lo, hi, _) = joint_bounds(joint);
                        let target = lo + (norm as f32).clamp(0.0, 1.0) * (hi - lo);
                        if let Some(mut view) = self.root.robot_view(cx, ids!(robot)).borrow_mut() {
                            let names = view.movable_joint_names();
                            if let Some(pos) = names.iter().position(|n| n == name) {
                                let mut angles = view.joint_angles();
                                if pos < angles.len() {
                                    angles[pos] = target;
                                    view.set_joint_angles(cx, &angles);
                                }
                            }
                        }
                    }
                }
            }
            return true;
        }
        if self
            .root
            .text_input(cx, ids!(joint_query))
            .changed(actions)
            .is_some()
        {
            self.joint_index = 0;
        } else if self.root.button(cx, ids!(joint_previous)).clicked(actions) {
            self.joint_index = self.joint_index.saturating_sub(1);
        } else if self.root.button(cx, ids!(joint_next)).clicked(actions) {
            self.joint_index += 1;
        } else {
            return false;
        }
        true
    }

    pub(super) fn sync_joint_inspector(&mut self, cx: &mut Cx, w: &Workbench, open: bool) {
        let mut selected: Option<&str> = None;
        let mut selected_joint: Option<&Value> = None;
        if open {
            let catalog = w.scene["joints"].as_array();
            let query = self.root.text_input(cx, ids!(joint_query)).text();
            let matches = filtered_joints(w, &query);
            self.joint_index = self.joint_index.min(matches.len().saturating_sub(1));
            self.root
                .button(cx, ids!(joint_previous))
                .set_enabled(cx, self.joint_index > 0);
            self.root
                .button(cx, ids!(joint_next))
                .set_enabled(cx, self.joint_index + 1 < matches.len());
            let total = catalog.map_or(0, Vec::len);
            let count = if let Some(joint) = matches.get(self.joint_index) {
                selected = joint["name"].as_str();
                selected_joint = Some(*joint);
                self.label(cx, ids!(joint_detail), &joint_details(joint));
                if matches.len() == total {
                    format!("Joint {} of {total}", self.joint_index + 1)
                } else {
                    format!(
                        "Match {} of {} · {total} joints",
                        self.joint_index + 1,
                        matches.len()
                    )
                }
            } else {
                self.label(cx, ids!(joint_detail), "");
                if catalog.is_some() {
                    format!("No matching joints · {total} joints")
                } else if w.busy() {
                    "Reading URDF…".into()
                } else {
                    "Joint limits unavailable".into()
                }
            };
            self.label(cx, ids!(joint_count), &count);
            self.label(cx, ids!(joint_name), selected.unwrap_or_default());

            let fk_state = selected_joint.and_then(|joint| {
                let name = joint["name"].as_str()?;
                let view = self.root.robot_view(cx, ids!(robot));
                let inner = view.borrow()?;
                let names = inner.movable_joint_names();
                let pos = names.iter().position(|n| n == name)?;
                let cur = inner.joint_angles().get(pos).copied().unwrap_or(0.0);
                let (lo, hi, unit) = joint_bounds(joint);
                let norm = ((cur - lo) / (hi - lo)).clamp(0.0, 1.0) as f64;
                Some((cur, lo, hi, unit, norm))
            });
            let has_fk = fk_state.is_some();
            self.root.widget(cx, ids!(fk_box)).set_visible(cx, has_fk);
            self.root.widget(cx, ids!(joint_reset)).set_visible(cx, has_fk);
            if let Some((cur, lo, hi, unit, norm)) = fk_state {
                self.root.slider(cx, ids!(joint_slider)).set_value(cx, norm);
                let near_limit = if !(0.06..=0.94).contains(&norm) { 1.0_f64 } else { 0.0_f64 };
                let mut fk_box = self.root.widget(cx, ids!(fk_box));
                script_apply_eval!(cx, fk_box, {draw_bg +: {near_limit: #(near_limit)}});
                let val_str = if unit == "m" {
                    format!("{cur:.3} m")
                } else {
                    format!("{cur:+.2} rad")
                };
                self.label(cx, ids!(joint_pose_val), &val_str);
                self.label(cx, ids!(joint_bounds_lo), &format!("{lo:.2} {unit}"));
                self.label(cx, ids!(joint_bounds_hi), &format!("{hi:.2} {unit}"));
            }
        }
        if let Some(mut view) = self.root.robot_view(cx, ids!(robot)).borrow_mut() {
            let visible = view.control_highlights();
            if visible.first().map(|(name, _)| name.as_str()) != selected {
                let joints: Vec<String> = selected.into_iter().map(str::to_owned).collect();
                view.set_joint_highlights(cx, &joints, &[]);
            }
        }
    }
}
