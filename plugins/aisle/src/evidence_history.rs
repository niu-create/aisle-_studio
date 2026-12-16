//! Evidence-only index. Workbench.history stays chronological; every selection
//! is translated back to an absolute trial index before it leaves the panel.
use serde_json::Value;
use std::path::{Path, PathBuf};

const PAGE: usize = 200;

#[derive(Default)]
pub(super) struct History {
    groups: Vec<Group>,
    media: Vec<Media>,
    group: usize,
    cursor: usize,
    last_sync: Option<(usize, Option<PathBuf>, bool, bool)>,
}

struct Group {
    name: String,
    rows: Vec<usize>,
}

#[derive(Clone, Copy)]
enum Media {
    Movie,
    Trace,
    Unknown,
}

fn read(path: &Path) -> Value {
    std::fs::read(path)
        .ok()
        .and_then(|v| serde_json::from_slice(&v).ok())
        .unwrap_or_default()
}

// Native runs keep a reference to the bound task in controller.json rather
// than a scene-task.json copy. Never use the currently active scene for history.
fn native_task(dir: &Path) -> Option<Value> {
    let controller = read(&dir.join("controller.json"));
    let sha = controller["bound_task_sha256"].as_str()?;
    if sha.len() != 64 || !sha.bytes().all(|b| b.is_ascii_hexdigit()) {
        return None;
    }
    Some(read(&dir.parent()?.join("survey/tasks").join(format!("{sha}.json"))))
}

fn task_name(
    dir: &Path,
    r: &Value,
    saved: &[dorobot_studio_core::survey::task::SavedTask],
    zh: bool,
) -> String {
    let tr = |cn: &str, en: &str| if zh { cn.to_owned() } else { en.to_owned() };
    if let Some(name) = r["task_name"].as_str().filter(|s| !s.trim().is_empty()) {
        return name.to_owned();
    }
    // These two recipes override the bound task. Varying the pick coordinates
    // creates a new scene ID per sample, but does not create a new task.
    match r["task_mode"].as_str() {
        Some("dual_transfer") => {
            return if r["placement"] == "stack" {
                tr("双臂叠放 · 左白右黑", "Dual arms · stack")
            } else { tr("双臂并排 · 左白右黑", "Dual arms · side by side") }
        }
        Some("pair_transfer") => {
            return tr(
                "双块搬运 · 白块和黑块并排放置",
                "White and black · side by side",
            )
        }
        Some("stack_transfer") => {
            return tr(
                "双块叠放 · 白块上台，黑块叠放",
                "Stack black on white · platform",
            )
        }
        _ => {}
    }
    let robot = r["robot"].as_str().unwrap_or("");
    // Whole-body controllers also report a representative joint.
    let native = match r["kind"].as_str() {
        Some("table-transfer") => Some(tr("抓取放置", "Pick and place")),
        Some("visual-approach") => Some(tr("视觉接近", "Visual approach")),
        Some("standing-inspection") => Some(tr("站立检查", "Standing inspection")),
        _ => None,
    };
    if native.is_none() {
        if let Some(joint) = r["joint"].as_str() {
            return format!("{robot} · {} · {joint}", tr("关节测试", "Joint test"));
        }
    }
    let mut doc = read(&dir.join("scene-task.json"));
    if doc.is_null() && native.is_some() {
        doc = native_task(dir).unwrap_or_default();
    }
    if let Some(name) = doc["task_name"].as_str().filter(|s| !s.trim().is_empty()) {
        return name.to_owned();
    }
    if let Some(text) = doc["instruction"].as_str().filter(|s| !s.trim().is_empty()) {
        if let Some(task) = saved.iter().find(|t| {
            t.instruction == text
                && t.robot == robot
                && t.scene
                    .as_ref()
                    .is_some_and(|s| doc["scene"]["id"] == s.id.as_str())
        }) {
            return task.name.clone();
        }
        return text.split_whitespace().collect::<Vec<_>>().join(" ");
    }
    if let Some(kind) = native {
        return format!("{robot} · {kind}");
    }
    match r["kind"].as_str() {
        Some("nano-right-fixed-transfer") => {
            tr("右臂抓方块 · 固定工位", "Right arm · fixed workcell")
        }
        Some("nano-room-mobile-pick") => tr("右臂移动夹取", "Right arm · mobile pick"),
        Some("nano-room-stationary-pick") => tr("右臂原地夹取", "Right arm · stationary pick"),
        Some("nano-right-scene-transfer") => tr("右臂场景抓放", "Right arm · scene transfer"),
        Some("nano-left-scene-transfer") => tr("左臂场景抓放", "Left arm · scene transfer"),
        Some(kind) => format!("{robot} · {kind}"),
        None => tr("其他运行", "Other runs"),
    }
}

impl History {
    fn rebuild(&mut self, history: &[PathBuf], zh: bool) {
        self.groups.clear();
        self.groups.push(Group {
            name: if zh { "全部任务" } else { "All tasks" }.into(),
            rows: (0..history.len()).collect(),
        });
        self.media.clear();
        let saved = history
            .first()
            .and_then(|p| p.parent())
            .and_then(|root| {
                dorobot_studio_core::survey::Survey::new(root.join("survey"))
                    .saved_tasks()
                    .ok()
            })
            .unwrap_or_default();
        let mut by_name = std::collections::HashMap::new();
        for (idx, dir) in history.iter().enumerate() {
            let r = read(&dir.join("result.json"));
            let name = task_name(dir, &r, &saved, zh);
            let group = *by_name.entry(name.clone()).or_insert_with(|| {
                self.groups.push(Group {
                    name,
                    rows: Vec::new(),
                });
                self.groups.len() - 1
            });
            self.groups[group].rows.push(idx);
            self.media.push(
                if r["video_frames"].as_u64().unwrap_or(0) > 0 || r["video_trace"] == true {
                    Media::Movie
                } else if r["video_trace"] == false && dir.join("trajectory.json").is_file() {
                    Media::Trace
                } else {
                    Media::Unknown
                },
            );
        }
    }

    // Workbench appends new jobs before result.json exists. Re-index after
    // completion, never on a playback tick or while scrolling the menu.
    pub fn sync(
        &mut self,
        paths: &[PathBuf],
        selected: Option<&PathBuf>,
        busy: bool,
        zh: bool,
    ) -> bool {
        let key = (paths.len(), selected.cloned(), busy, zh);
        if self.last_sync.as_ref() == Some(&key) {
            return false;
        }
        let all = self.last_sync.is_some() && self.group == 0;
        if self
            .last_sync
            .as_ref()
            .is_none_or(|old| old.0 != key.0 || old.3 != zh || (old.2 && !busy))
        {
            self.rebuild(paths, zh);
        }
        let idx = paths.iter().position(|p| Some(p) == selected).unwrap_or(0);
        self.group = if all {
            0
        } else {
            self.groups
                .iter()
                .enumerate()
                .skip(1)
                .find(|(_, g)| g.rows.binary_search(&idx).is_ok())
                .map_or(0, |(i, _)| i)
        };
        self.cursor = self.groups[self.group]
            .rows
            .binary_search(&idx)
            .unwrap_or(0);
        self.last_sync = Some(key);
        true
    }

    fn rows(&self) -> &[usize] {
        self.groups
            .get(self.group)
            .map_or(&[], |g| g.rows.as_slice())
    }
    pub fn choose_group(&mut self, index: usize) -> Option<usize> {
        let first = *self.groups.get(index)?.rows.first()?;
        self.group = index;
        // The new group may start on the already selected trial.
        if let Some(old) = &mut self.last_sync {
            old.1 = None;
        }
        Some(first)
    }
    pub fn page_start(&self, index: usize) -> Option<usize> {
        self.rows().get(index.checked_mul(PAGE)?).copied()
    }
    pub fn choose_run(&self, index: usize) -> Option<usize> {
        self.rows()
            .chunks(PAGE)
            .nth(self.cursor / PAGE)?
            .get(index)
            .copied()
    }
    pub fn step(&self, delta: isize) -> Option<usize> {
        self.rows()
            .get(self.cursor.checked_add_signed(delta)?)
            .copied()
    }
    pub fn tasks(&self) -> (Vec<String>, usize) {
        (
            self.groups
                .iter()
                .map(|g| format!("{} ({})", g.name, g.rows.len()))
                .collect(),
            self.group,
        )
    }
    pub fn pages(&self) -> (Vec<String>, usize) {
        (
            self.rows()
                .chunks(PAGE)
                .enumerate()
                .map(|(i, c)| format!("{}–{}", i * PAGE + 1, i * PAGE + c.len()))
                .collect(),
            self.cursor / PAGE,
        )
    }
    pub fn runs(&self, zh: bool) -> (Vec<String>, usize) {
        let start = self.cursor / PAGE * PAGE;
        let labels = self
            .rows()
            .iter()
            .skip(start)
            .take(PAGE)
            .enumerate()
            .map(|(i, &idx)| {
                let n = start + i + 1;
                let title = if zh {
                    format!("第 {n} 条")
                } else {
                    format!("Run {n}")
                };
                let suffix = match (self.media[idx], zh) {
                    (Media::Movie, true) => " · 有视频",
                    (Media::Movie, false) => " · Video",
                    (Media::Trace, true) => " · 仅轨迹",
                    (Media::Trace, false) => " · Trace only",
                    _ => "",
                };
                title + suffix
            })
            .collect();
        (labels, self.cursor % PAGE)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn native_recipes_keep_their_kind_even_when_a_joint_is_reported() {
        for (kind, label) in [
            ("table-transfer", "抓取放置"),
            ("visual-approach", "视觉接近"),
            ("standing-inspection", "站立检查"),
            ("joint-inspection", "关节测试 · left_j2_pitch"),
        ] {
            let result = serde_json::json!({"robot":"Nano","kind":kind,"joint":"left_j2_pitch"});
            assert_eq!(
                task_name(Path::new("no-such-trial"), &result, &[], true),
                format!("Nano · {label}")
            );
        }
    }

    #[test]
    fn paging_preserves_global_indices() {
        let mut h = History::default();
        h.groups.push(Group {
            name: String::new(),
            rows: (0..803).step_by(2).collect(),
        });
        h.media = vec![Media::Trace; 803];
        h.cursor = 199;
        assert_eq!(h.pages().0, ["1–200", "201–400", "401–402"]);
        assert_eq!(h.step(1), Some(400));
        h.cursor = 200;
        assert_eq!(h.page_start(1), Some(400));
        assert_eq!(h.choose_run(0), Some(400));
        assert_eq!(h.choose_run(199), Some(798));
        assert_eq!(h.choose_run(200), None);
        assert_eq!(h.step(-1), Some(398));
        h.cursor = 401;
        assert_eq!(h.runs(true).0.len(), 2);
        assert_eq!(h.step(1), None);
        assert_eq!(h.choose_run(2), None);
    }
}
