//! Ordered floor destinations for the Nano two-stop room. These are world
//! coordinates, not a request to find the nearest horizontal surface.
use super::*;
use serde_json::json;

pub(super) const KIND: &str = "floor-pair-transfer";
pub(super) const OBJECTS: [&str; 2] = ["白色方块", "黑块"];
type Goals = [[f64; 2]; 2];

fn parse(text: &str) -> io::Result<Option<Goals>> {
    let text = text
        .split_whitespace()
        .collect::<String>()
        .replace('（', "(")
        .replace('）', ")")
        .replace('，', ",")
        .replace('−', "-");
    // Restrict this adapter to its supported pair. Never turn a single floor
    // pickup, an ordinary tabletop request, or a stacking job into a pair.
    if !text.contains("地面")
        || !text.contains('白')
        || !text.contains('黑')
        || !text.contains('(')
        || !(text.contains("放到") || text.contains("放置") || text.contains("放在"))
    {
        return Ok(None);
    }
    let mut points = Vec::new();
    let mut rest = text.as_str();
    while let Some((prefix, tail)) = rest.split_once('(') {
        let Some((xy, suffix)) = tail.split_once(')') else {
            break;
        };
        rest = suffix;
        let Some((x, y)) = xy.split_once(',') else {
            continue;
        };
        let (Ok(x), Ok(y)) = (x.parse::<f64>(), y.parse::<f64>()) else {
            continue;
        };
        let after = suffix.split(['。', '；', ';', ',']).next().unwrap_or("");
        let before = prefix.rsplit(['。', '；', ';']).next().unwrap_or("");
        let clause = before.rsplit(',').next().unwrap_or("");
        let destination = clause.rsplit_once('放').map_or(clause, |(_, tail)| tail);
        if !after.contains("地面") && !destination.contains("地面") {
            continue;
        }
        let color = before.chars().rev().find(|ch| matches!(ch, '白' | '黑'));
        let scale = if suffix.starts_with("厘米") || suffix.starts_with("cm") {
            0.01
        } else if suffix.starts_with("毫米") || suffix.starts_with("mm") {
            0.001
        } else {
            1.0
        };
        points.push((color, [x * scale, y * scale]));
    }
    if points.is_empty() {
        return Ok(None);
    }
    let [(Some('白'), white), (Some('黑'), black)] = points.as_slice() else {
        return Err(io::Error::other("请分别写明白块和黑块的地面落点，格式为“将白块放到世界坐标 (X, Y) 米处的地面上，再将黑块放到世界坐标 (X, Y) 米处的地面上”。"));
    };
    let goals = [*white, *black];
    if goals.iter().flatten().any(|v| !v.is_finite()) || white == black {
        return Err(io::Error::other("两个地面落点须为不同的有效坐标。"));
    }
    Ok(Some(goals))
}

pub(super) fn resolve(task: &str, path: Option<&Path>) -> io::Result<Option<Goals>> {
    let Some(path) = path else { return Ok(None) };
    let Some(goals) = parse(task)? else {
        return Ok(None);
    };
    let bound: Value = serde_json::from_slice(&fs::read(path)?)?;
    let instances = bound["scene"]["instances"]
        .as_array()
        .ok_or_else(|| io::Error::other("双块地面任务缺少绑定场景。"))?;
    for name in OBJECTS {
        if instances.iter().filter(|i| i["name"] == name).count() != 1 {
            return Err(io::Error::other(format!(
                "双块地面任务需要唯一的「{name}」，请核对绑定场景。"
            )));
        }
    }
    Ok(Some(goals))
}

pub(super) fn prepare(
    dir: &Path,
    urdf: &Path,
    task: &str,
    provider: &str,
    goals: Goals,
    rationale: Option<String>,
) -> io::Result<()> {
    let model = dorobot_nexus_native::inspect_urdf("Nano", urdf, dir)?;
    let plan = json!({
        "kind":KIND, "task_mode":"pair_transfer", "placement":"two_fixed_floor_targets",
        "task":task, "provider":provider, "agent_rationale":rationale,
        "robot":"Nano", "arm":"right", "joint":"right_j2_pitch",
        "model_hash":model.model_hash, "target_objects":OBJECTS, "goals_xy_m":goals,
        "position_tolerance_m":0.03, "minimum_settle_s":1.0,
        "simulation_only":true, "solver":"Nexus3D contact simulation with prescribed base path"
    });
    fs::write(
        dir.join("controller.json"),
        serde_json::to_vec_pretty(&plan)?,
    )
}

impl Workbench {
    pub fn floor_pair_goals(&self) -> Option<[[f64; 2]; 2]> {
        if self.robot != Robot::Nano
            || !self.plan["bound_task_sha256"].is_string()
            || !matches!(self.plan["kind"].as_str()?, KIND | "table-transfer")
        {
            return None;
        }
        parse(self.plan["task"].as_str()?).ok().flatten()
    }

    /// Single runs and batch trials use the same validated, fixed destinations.
    /// Older table controllers stored just the first object in target_objects.
    pub fn floor_pair_command(
        plan: &Value,
        out: &Path,
        scene: Option<&Path>,
        controller: &Path,
        digest: Option<&str>,
        fps: u32,
    ) -> io::Result<Option<Command>> {
        let kind = plan["kind"].as_str().unwrap_or_default();
        if !matches!(kind, KIND | "table-transfer") {
            return Ok(None);
        }
        let task = plan["task"].as_str().unwrap_or_default();
        let Some(goals) = resolve(task, scene)? else {
            if kind == KIND {
                return Err(io::Error::other(
                    "地面任务未绑定有效场景或落点，请重新生成控制器。",
                ));
            }
            return Ok(None);
        };
        if kind == KIND && plan["goals_xy_m"] != json!(goals) {
            return Err(io::Error::other(
                "地面落点与任务指令不一致，请重新生成控制器。",
            ));
        }
        let studio = crate::runtime::root();
        let mut cmd = python_command(&studio)?;
        let digest = digest
            .ok_or_else(|| io::Error::other("控制器缺少校验值"))?;
        cmd.arg(studio.join("tools/aisle_workbench/mobile_room/floor_pair.py"))
            .arg("--out")
            .arg(out)
            .arg("--scene")
            .arg(scene.ok_or_else(|| io::Error::other("缺少双块任务的场景文件。"))?)
            .arg("--controller")
            .arg(controller)
            .arg("--digest")
            .arg(digest)
            .arg("--model-dir")
            .arg(studio.join("data/adora_nano"))
            .arg("--goals")
            .arg(serde_json::to_string(&goals)?)
            .arg("--fps")
            .arg(fps.to_string())
            .env("PYTHONIOENCODING", "utf-8");
        #[cfg(unix)]
        cmd.process_group(0);
        #[cfg(windows)]
        {
            use std::os::windows::process::CommandExt;
            cmd.creation_flags(0x08000000);
        }
        Ok(Some(cmd))
    }

    pub(super) fn run_floor_pair(
        &mut self,
        out: &Path,
        scene: Option<&Path>,
        controller: &Path,
        status: &str,
    ) -> io::Result<bool> {
        if self.robot != Robot::Nano {
            return Ok(false);
        }
        let Some(mut cmd) = Self::floor_pair_command(
            &self.plan, out, scene, controller, self.prepared_sha256.as_deref(),
            if self.record_video { self.record_video_fps } else { 0 },
        )? else {
            return Ok(false);
        };
        fs::create_dir(out)?;
        let log = fs::File::create(out.join("worker.log"))?;
        let child = cmd
            .stdin(Stdio::null())
            .stdout(log.try_clone()?)
            .stderr(log)
            .spawn()?;
        self.live = Some(out.to_owned());
        self.start_clock();
        self.history.push(out.to_owned());
        self.select_run(out.to_owned());
        self.status = status.to_owned();
        self.job = Some(Job {
            runner: JobRunner::Subprocess(child),
            dir: out.to_owned(),
            op: "run",
            last: Instant::now(),
        });
        Ok(true)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn floor_pair_resolves_legacy_single_target_without_inventing_objects() {
        let temp = tempfile::tempdir().unwrap();
        let file = temp.path().join("task.json");
        let mut doc = json!({"scene":{"instances":[{"name":"白色方块"},{"name":"黑块"},{"name":"放置台"}]},"target_objects":["白色方块"]});
        fs::write(&file, doc.to_string()).unwrap();
        let task="先夹起并抬离地面，将白块放到世界坐标 (0.52, 0.55) 米处的地面上。再将箱顶黑块放到世界坐标（0.42，−0.46）米处的地面上。";
        assert_eq!(
            resolve(task, Some(&file)).unwrap(),
            Some([[0.52, 0.55], [0.42, -0.46]])
        );
        doc["scene"]["instances"].as_array_mut().unwrap().remove(1);
        fs::write(&file, doc.to_string()).unwrap();
        assert!(resolve(task, Some(&file)).is_err());
    }
    #[test]
    fn floor_pair_rejects_missing_destinations_without_affecting_table_jobs() {
        assert!(parse("将白块放到世界坐标(0.1,0.2)米处的地面上，随后抓取黑块。").is_err());
        assert!(parse("将白块放到放置台，再将黑块放在白块上。")
            .unwrap()
            .is_none());
        assert!(parse("把地面上的白块放到桌面。").unwrap().is_none());
        assert!(
            parse("把地面上的白块放到世界坐标 (0.1,0.2) 处的桌面，再把黑块放在白块上。")
                .unwrap()
                .is_none()
        );
        assert_eq!(
            parse("白块放在地面坐标(52,55)厘米，黑块放在地面坐标(42,-46)厘米。").unwrap(),
            Some([[0.52, 0.55], [0.42, -0.46]])
        );
    }

    // Point AISLE_FLOOR_PAIR_FIXTURE to an exported legacy run. Work only on a
    // copy, so the test cannot change Studio's active scene or controller.
    #[test]
    #[ignore = "requires a legacy floor-pair fixture, Nano model, Python and Nexus3D"]
    fn floor_pair_replays_bound_controller_and_prepares_both_goals() {
        let fixture = PathBuf::from(std::env::var_os("AISLE_FLOOR_PAIR_FIXTURE").unwrap());
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path();
        let controller = root.join("controller.json");
        fs::copy(fixture.join("controller.json"), &controller).unwrap();
        let bytes = fs::read(fixture.join("scene-task.json")).unwrap();
        let sha = format!("{:x}", Sha256::digest(&bytes));
        fs::create_dir_all(root.join("survey/tasks")).unwrap();
        fs::write(root.join(format!("survey/tasks/{sha}.json")), &bytes).unwrap();
        fs::write(root.join("survey/active-task"), &sha).unwrap();
        let mut w = Workbench::with_root(root.to_owned());
        w.activate_revision(controller, None, false).unwrap();
        let goals = w.floor_pair_goals().unwrap();
        let wait = |w: &mut Workbench| {
            let start = Instant::now();
            while w.busy() {
                assert!(start.elapsed().as_secs() < 180, "worker timeout");
                std::thread::sleep(std::time::Duration::from_millis(30));
                w.poll();
            }
            assert!(w.error.is_none(), "{:?} {}", w.error, w.status);
        };
        let video_out = std::env::var_os("AISLE_FLOOR_PAIR_VIDEO_OUT").map(PathBuf::from);
        for regenerate in [false, true] {
            if regenerate {
                w.dispatch(Action::Prepare {
                    task: w.task.clone(),
                    planner: Planner::Reference,
                    revise: false,
                });
                wait(&mut w);
                assert_eq!(w.plan["kind"], KIND);
                assert_eq!(w.plan["target_objects"], json!(OBJECTS));
                assert_eq!(w.plan["goals_xy_m"], json!(goals));
            }
            w.record_video = !regenerate && video_out.is_some();
            w.record_video_fps = 20;
            w.dispatch(Action::Run);
            wait(&mut w);
            assert_eq!(w.evidence["task_success"], true, "{}", w.evidence);
            assert_eq!(w.evidence["cubes_placed"], 2);
            assert_eq!(w.evidence["source_sha256"], sha);
            let run = w.history.last().unwrap();
            assert_eq!(fs::read(run.join("scene-task.json")).unwrap(), bytes);
            assert!(w.evidence["steps"].as_u64().unwrap() > 220);
            if let Some(out) = video_out.as_ref().filter(|_| !regenerate) {
                assert!(w.evidence["video_frames"].as_u64().unwrap() > 0);
                fs::create_dir(out).unwrap();
                for file in [
                    "simulation.mp4",
                    "result.json",
                    "mission.json",
                    "observations.json",
                ] {
                    fs::copy(run.join(file), out.join(file)).unwrap();
                }
            } else {
                assert_eq!(w.evidence["video_frames"], 0);
                assert!(!run.join("simulation.mp4").exists());
            }
            for (i, goal) in goals.iter().enumerate() {
                assert_eq!(w.evidence["placements"][i]["goal_xy_m"], json!(goal));
            }
        }
    }
}
