//! Read a recorded experiment without changing simulation artifacts.
use anyhow::{Context, Result};
use serde_json::{json, Value};
use std::{
    fs::{self, File},
    io::{BufRead, BufReader, Seek, SeekFrom},
    path::{Path, PathBuf},
};

pub fn read(p: &Path) -> Result<Value> {
    Ok(serde_json::from_reader(BufReader::new(File::open(p)?))?)
}
pub fn files(dir: &Path) -> Result<Vec<PathBuf>> {
    if !dir.exists() {
        return Ok(vec![]);
    }
    let mut all = fs::read_dir(dir)?
        .map(|e| e.map(|e| e.path()))
        .collect::<std::io::Result<Vec<_>>>()?;
    all.sort();
    Ok(all)
}

#[derive(Clone)]
pub struct Entry {
    pub batch: PathBuf,
    pub batch_name: String,
    pub scene_name: String,
    pub instruction: String,
    pub row: Value,
    pub notes: Value,
}
impl Entry {
    pub fn id(&self) -> &str {
        self.row["run_id"].as_str().unwrap_or("")
    }
    /// The trial's folder: `trials/<run id>` in a worker batch, `<run id>` beside `batch.json`
    /// in a batch simulated by the native engine.
    pub fn trial(&self) -> PathBuf {
        let worker = self.batch.join("trials").join(self.id());
        let native = self.batch.join(self.id());
        if !worker.is_dir() && native.is_dir() && !self.id().is_empty() {
            return native;
        }
        worker
    }
    pub fn revisions(&self) -> Result<Vec<PathBuf>> {
        Ok(files(&self.batch.join("annotations").join(self.id()))?
            .into_iter()
            .filter(|p| p.extension().is_some_and(|e| e == "json"))
            .collect())
    }
    pub fn matches(&self, query: &str) -> bool {
        let haystack = format!(
            "{} {} {} {} {} {}",
            self.batch_name,
            self.scene_name,
            self.instruction,
            self.id(),
            self.row,
            self.notes
        )
        .to_lowercase();
        query
            .split_whitespace()
            .all(|term| haystack.contains(&term.to_lowercase()))
    }
    pub fn label(&self) -> String {
        format!(
            "{}  ·  {}  ·  {}",
            self.notes["name"].as_str().unwrap_or(&self.batch_name),
            self.row["status"].as_str().unwrap_or("unknown"),
            self.id().get(..8).unwrap_or("")
        )
    }
    pub fn variants(&self) -> Result<Vec<Value>> {
        let mut list = files(&self.batch.join("variants").join(self.id()))?
            .into_iter()
            .filter(|p| p.extension().is_some_and(|e| e == "json"))
            .map(|p| read(&p))
            .collect::<Result<Vec<_>>>()?;
        list.sort_by(|a, b| a["created"].as_str().cmp(&b["created"].as_str()));
        Ok(list)
    }
}
pub fn catalog(root: &Path) -> Result<Vec<Entry>> {
    let mut entries = vec![];
    for batch in files(root)? {
        if !batch.join("batch.json").is_file()
            || batch
                .file_name()
                .is_some_and(|s| s.to_string_lossy().starts_with('.'))
        {
            continue;
        }
        let job = read(&batch.join("batch.json"))?;
        // A worker batch keeps its task beside the controller copy, a native batch beside
        // `batch.json`; a native batch of a controller with no bound task has none.
        let task = match [batch.join("controller/bound-task.json"), batch.join("bound-task.json")]
            .iter()
            .find(|p| p.is_file())
        {
            Some(p) => read(p)?,
            None => Value::Null,
        };
        let name = job["configuration"]["name"]
            .as_str()
            .unwrap_or("Experiment");
        for row in job["repetitions"]
            .as_array()
            .context("Missing trial index")?
        {
            let mut e = Entry {
                batch: batch.clone(),
                batch_name: name.into(),
                scene_name: task["scene"]["name"].as_str().unwrap_or("").into(),
                instruction: task["instruction"].as_str().unwrap_or("").into(),
                row: row.clone(),
                notes: json!({"name":format!("{} · {}",name,row["repetition"]),"notes":"","tags":[],"fields":{},"revision":0}),
            };
            if let Some(p) = e.revisions()?.last() {
                e.notes = read(p)?;
            }
            entries.push(e);
        }
    }
    entries.sort_by(|a, b| {
        b.row["created"]
            .as_str()
            .cmp(&a.row["created"].as_str())
            .then(a.id().cmp(b.id()))
    });
    Ok(entries)
}

pub struct Replay {
    dir: PathBuf,
    pub steps: Vec<u64>,
    pub camera_frames: usize,
    pub tick_ns: u64,
    pub interval_ms: u64,
    pub phases: Vec<Value>,
    pub events: Vec<Value>,
    pub cameras: Vec<String>,
    trace: Option<BufReader<File>>,
    offsets: Vec<u64>,
}
impl Replay {
    pub fn open(entry: &Entry) -> Result<Self> {
        let dir = entry.trial();
        let g1 = entry.row["robot"] == "G1";
        let record = dir.join("recording.json");
        let rec = if record.is_file() {
            read(&record)?
        } else {
            Value::Null
        };
        // A native recording names its own step length and has one camera, the operator view,
        // whose frames it counts in `video_frames`.
        let native_frames = rec["video_frames"].as_u64();
        let tick_ns = match rec["dt_s"].as_f64().filter(|dt| *dt > 0.0) {
            Some(dt) => (dt * 1e9).round() as u64,
            None if g1 => 5_000_000,
            None => 10_000_000,
        };
        let mut steps = rec["samples"]
            .as_array()
            .into_iter()
            .flatten()
            .map(|v| v["step"].as_u64().context("Missing sample time"))
            .collect::<Result<Vec<_>>>()?;
        if let Some(ticks) = rec
            .get("video_steps")
            .filter(|_| native_frames.is_some_and(|n| n > 0))
        {
            let recorded = ticks.as_array().context("Missing video tick index")?;
            anyhow::ensure!(
                Some(recorded.len() as u64) == native_frames,
                "Video tick count differs from recorded frames"
            );
            steps = recorded
                .iter()
                .map(|v| v.as_u64().context("Invalid video tick"))
                .collect::<Result<_>>()?;
            anyhow::ensure!(
                steps.windows(2).all(|t| t[0] <= t[1]),
                "Video ticks are out of order"
            );
        }
        let cameras: Vec<String> = rec["cameras"]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(Value::as_str)
            .filter(|s| {
                if g1 {
                    *s == "operator"
                } else {
                    ["head", "left_wrist", "right_wrist"].contains(s)
                }
            })
            .map(String::from)
            .chain(native_frames.filter(|n| *n > 0).map(|_| "operator".to_owned()))
            .collect();
        let phases = if dir.join("phases.json").is_file() {
            read(&dir.join("phases.json"))?
                .as_array()
                .cloned()
                .unwrap_or_default()
        } else if g1 && dir.join("result.json").is_file() {
            let mut marks = vec![json!({"name":"standing reach","tick":1})];
            let contacts = dir.join("impact-contacts.json");
            if contacts.is_file() {
                if let Some(t) = read(&contacts)?.get(0).and_then(|r| r["step"].as_u64()) {
                    marks.push(json!({"name":"block contact","tick":t}));
                }
            }
            if let Some(t) =
                read(&dir.join("result.json"))?["disturbance"]["recovered_step"].as_u64()
            {
                marks.push(json!({"name":"stable recovery","tick":t}));
            }
            marks
        } else {
            vec![]
        };
        let history = dir.join("agent-history.jsonl");
        let mut events = vec![];
        if history.is_file() {
            for line in BufReader::new(File::open(history)?).lines() {
                let line = line?;
                events.push(serde_json::from_str(&line)?);
            }
        }
        let mut trace = None;
        let mut offsets = vec![];
        let trace_path = dir.join("robot-trace.jsonl");
        if trace_path.is_file() {
            let mut file = BufReader::new(File::open(trace_path)?);
            let mut pos = 0;
            let mut line = String::new();
            loop {
                line.clear();
                let n = file.read_line(&mut line)?;
                if n == 0 {
                    break;
                }
                offsets.push(pos);
                pos += n as u64;
            }
            trace = Some(file);
        }
        let camera_frames = native_frames.map_or(steps.len(), |n| n as usize);
        if steps.is_empty() && !offsets.is_empty() {
            // Recorded traces use a 100 Hz clock. Show five points per second in the player.
            steps = (1..=offsets.len() as u64)
                .step_by(if g1 { 40 } else { 20 })
                .collect();
            if steps.last() != Some(&(offsets.len() as u64)) {
                steps.push(offsets.len() as u64);
            }
        }
        Ok(Self {
            dir,
            camera_frames,
            tick_ns,
            interval_ms: rec["fps"]
                .as_u64()
                .filter(|n| *n > 0)
                .map_or(200, |fps| (1000 / fps).max(1)),
            steps,
            cameras,
            phases,
            events,
            trace,
            offsets,
        })
    }
    pub fn index_at(&self, tick: u64) -> usize {
        self.steps
            .partition_point(|v| *v < tick)
            .min(self.steps.len().saturating_sub(1))
    }
    pub fn rgb(&self, index: usize, camera: &str) -> Result<image::RgbImage> {
        anyhow::ensure!(
            self.cameras.iter().any(|s| s == camera) && index < self.steps.len(),
            "No recorded RGB at this position"
        );
        let root = self.dir.join("camera");
        let (root, frame_idx) = if camera == "operator" {
            let mapped = if self.camera_frames > 0 && self.steps.len() > 1 {
                (index * (self.camera_frames - 1)) / (self.steps.len() - 1)
            } else {
                index.min(self.camera_frames.saturating_sub(1))
            };
            (root, mapped)
        } else {
            (root.join(camera), index)
        };
        let frame = root.join(format!("{frame_idx:04}.png"));
        let frame = if frame.is_file() {
            frame
        } else if camera == "operator" && root.join(format!("{frame_idx:05}.jpg")).is_file() {
            // The Nano floor contact simulator uses the Studio replay JPEG sequence.
            root.join(format!("{frame_idx:05}.jpg"))
        } else {
            // The native engine numbers its frames with six digits.
            root.join(format!("{frame_idx:06}.png"))
        };
        Ok(image::open(frame)?.into_rgb8())
    }
    pub fn trace_at(&mut self, tick: u64) -> Result<Option<Value>> {
        let Some(file) = &mut self.trace else {
            return Ok(None);
        };
        let Some(offset) = tick
            .checked_sub(1)
            .and_then(|i| self.offsets.get(i as usize))
        else {
            return Ok(None);
        };
        file.seek(SeekFrom::Start(*offset))?;
        let mut line = String::new();
        file.read_line(&mut line)?;
        let point: Value = serde_json::from_str(&line)?;
        anyhow::ensure!(
            point["physics_step"].as_u64() == Some(tick),
            "Trace time differs from camera time"
        );
        Ok(Some(point))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    #[ignore = "requires recorded Metal simulation trials"]
    fn replay_audit_recorded_recipes() {
        let batch = PathBuf::from(
            std::env::var_os("DOROBOT_KEEP_VIDEO_AUDIT").expect("video audit directory"),
        );
        for id in [
            "joint_nano",
            "joint_g1",
            "visual_approach",
            "pickup",
            "pickup_rgb",
            "g1_standing",
            "g1_impact",
        ] {
            let dir = batch.join(id);
            let rec = read(&dir.join("recording.json")).unwrap();
            let entry = Entry {
                batch: batch.clone(),
                batch_name: String::new(),
                scene_name: String::new(),
                instruction: String::new(),
                row: json!({"run_id":id,"robot":rec["robot"]}),
                notes: Value::Null,
            };
            let mut clip = Replay::open(&entry).unwrap();
            assert_eq!(clip.steps.len(), clip.camera_frames, "{id}");
            assert_eq!(
                serde_json::json!(clip.steps),
                rec["video_steps"],
                "{id} tick index"
            );
            for (i, &tick) in clip.steps.clone().iter().enumerate() {
                let scrubbed = clip.rgb(i, "operator").unwrap();
                let expected = image::open(dir.join(format!("camera/{i:06}.png")))
                    .unwrap()
                    .into_rgb8();
                assert_eq!(scrubbed.dimensions(), (640, 400), "{id} frame {i}");
                assert!(
                    scrubbed.as_raw() == expected.as_raw(),
                    "{id} returned a different image at frame {i}"
                );
                clip.trace_at(tick).unwrap();
            }
            println!("{id}: {} frames decoded", clip.steps.len());
        }
    }

    fn write(path: &Path, value: Value) {
        fs::create_dir_all(path.parent().unwrap()).unwrap();
        fs::write(path, value.to_string()).unwrap();
    }

    #[test]
    fn the_catalog_lists_worker_batches_and_native_batches_and_replays_a_native_trial() {
        let root = tempfile::tempdir().unwrap();
        // A worker batch: task beside the controller copy, trials under `trials/`.
        let worker = root.path().join("100-worker");
        write(&worker.join("batch.json"), json!({"configuration": {"name": "Worker sweep"},
            "repetitions": [{"run_id": "aaaa1111", "repetition": 1, "status": "completed", "created": "2026-01-01T00:00:00+00:00"}]}));
        write(&worker.join("controller/bound-task.json"), json!({"instruction": "Lift the cube", "scene": {"name": "Bench"}}));
        fs::create_dir_all(worker.join("trials/aaaa1111")).unwrap();
        // A native batch of a bound task: task beside batch.json, trials beside it too.
        let native = root.path().join("200-native-batch");
        write(&native.join("batch.json"), json!({"engine": "nexus3d-native", "configuration": {"name": "Native sweep"},
            "repetitions": [{"run_id": "rep-0001", "repetition": 1, "status": "failed", "robot": "Nano", "created": "200",
                             "recording": {"robot_trace": true, "agent_history": false}}]}));
        write(&native.join("bound-task.json"), json!({"instruction": "Reach the shelf", "scene": {"name": "Tabletop"}}));
        let trial = native.join("rep-0001");
        write(&trial.join("recording.json"), json!({"fps": 20, "dt_s": 0.01, "video_frames": 2, "samples": [{"step": 1}, {"step": 6}]}));
        fs::create_dir_all(trial.join("camera")).unwrap();
        for index in 0..2u8 {
            image::RgbImage::from_pixel(4, 2, image::Rgb([index, 0, 0]))
                .save(trial.join(format!("camera/{index:06}.png")))
                .unwrap();
        }
        let lines: String = (1..=6).map(|step| json!({"physics_step": step, "target_joint": "j"}).to_string() + "\n").collect();
        fs::write(trial.join("robot-trace.jsonl"), lines).unwrap();
        // A native batch of a controller with no bound task has no task file at all.
        let unbound = root.path().join("300-native-batch");
        write(&unbound.join("batch.json"), json!({"configuration": {"name": "Unbound"},
            "repetitions": [{"run_id": "rep-0001", "repetition": 1, "status": "planned", "created": "300"}]}));

        let entries = catalog(root.path()).expect("every batch is listed");
        let find = |name: &str| entries.iter().find(|e| e.batch_name == name).unwrap();
        assert_eq!(entries.len(), 3);
        assert_eq!((find("Worker sweep").scene_name.as_str(), find("Worker sweep").trial()), ("Bench", worker.join("trials/aaaa1111")));
        assert_eq!((find("Native sweep").scene_name.as_str(), find("Native sweep").instruction.as_str()), ("Tabletop", "Reach the shelf"));
        assert_eq!(find("Native sweep").trial(), trial);
        assert_eq!(find("Unbound").scene_name, "");

        let mut clip = Replay::open(find("Native sweep")).expect("a native trial opens");
        assert_eq!(clip.steps, vec![1, 6]);
        assert_eq!((clip.camera_frames, clip.tick_ns, clip.interval_ms), (2, 10_000_000, 50));
        assert_eq!(clip.cameras, vec!["operator".to_owned()]);
        assert_eq!(clip.rgb(1, "operator").unwrap().get_pixel(0, 0).0, [1, 0, 0]);
        assert_eq!(clip.trace_at(6).unwrap().unwrap()["physics_step"], 6);
        assert!(clip.trace_at(7).unwrap().is_none());
        fs::remove_file(trial.join("camera/000001.png")).unwrap();
        image::RgbImage::new(12, 6).save(trial.join("camera/00001.jpg")).unwrap();
        assert_eq!(clip.rgb(1, "operator").unwrap().dimensions(), (12, 6));

        // A trial that has not run yet opens empty instead of failing the page.
        let waiting = Replay::open(find("Unbound")).expect("a planned trial opens");
        assert!(waiting.steps.is_empty() && waiting.cameras.is_empty() && waiting.camera_frames == 0);
    }
}
