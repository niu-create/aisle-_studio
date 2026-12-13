//! Display-only localization. Protocol values and user-authored data stay intact.
use makepad_widgets::*;
use serde::{Deserialize, Serialize};
use std::cell::Cell;
use std::collections::{BTreeMap, HashMap, HashSet};
use std::sync::OnceLock;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum Language {
    #[serde(rename = "zh-CN", alias = "zh", alias = "zh-Hans")]
    Chinese,
    #[default]
    #[serde(rename = "en", other)]
    English,
}

impl Language {
    pub fn code(self) -> &'static str {
        match self {
            Self::English => "en",
            Self::Chinese => "zh-CN",
        }
    }

    pub fn parse(value: &str) -> Self {
        match value {
            "zh" | "zh-CN" | "zh-Hans" => Self::Chinese,
            _ => Self::English,
        }
    }
}

thread_local! {
    static ACTIVE_LANGUAGE: Cell<Language> = const { Cell::new(Language::English) };
    static LANGUAGE_REVISION: Cell<u64> = const { Cell::new(1) };
}

pub fn current_language() -> Language {
    ACTIVE_LANGUAGE.with(|l| l.get())
}

pub fn language() -> Language {
    current_language()
}

pub fn language_revision() -> u64 {
    LANGUAGE_REVISION.with(|r| r.get())
}

pub fn set_language(language: Language) {
    let changed = ACTIVE_LANGUAGE.with(|l| {
        let prev = l.get();
        l.set(language);
        prev != language
    });
    if changed {
        LANGUAGE_REVISION.with(|r| r.set(r.get().wrapping_add(1)));
    }
}

/// Translate a display string according to the currently active UI language.
pub fn tr(source: &str) -> String {
    text(current_language(), source)
}

/// Translate a list of display labels according to the currently active UI language.
pub fn tr_list<S: AsRef<str>>(items: &[S]) -> Vec<String> {
    let lang = current_language();
    items.iter().map(|item| text(lang, item.as_ref())).collect()
}

fn catalog() -> &'static BTreeMap<String, String> {
    static CATALOG: OnceLock<BTreeMap<String, String>> = OnceLock::new();
    CATALOG.get_or_init(|| {
        serde_json::from_str(include_str!("../resources/i18n/zh-CN.json"))
            .expect("Validated Chinese UI catalog")
    })
}

fn patterns() -> &'static Vec<(&'static str, &'static str)> {
    static PATTERNS: OnceLock<Vec<(&str, &str)>> = OnceLock::new();
    PATTERNS.get_or_init(|| {
        let mut patterns: Vec<_> = catalog()
            .iter()
            .filter(|(k, _)| k.contains("{0}"))
            .map(|(a, b)| (a.as_str(), b.as_str()))
            .collect();
        patterns.sort_by_key(|(source, _)| std::cmp::Reverse(source.len()));
        patterns
    })
}

/// Match a complete application message. Captured parameters are opaque: paths,
/// identifiers and user text must never be translated recursively.
fn parameters<'a>(pattern: &str, source: &'a str) -> Option<Vec<&'a str>> {
    let mut values = Vec::new();
    let mut rest = source;
    let mut pattern = pattern;
    while let Some(open) = pattern.find('{') {
        rest = rest.strip_prefix(&pattern[..open])?;
        let close = pattern[open..].find('}')? + open;
        if pattern[open + 1..close].parse::<usize>().ok()? != values.len() {
            return None;
        }
        pattern = &pattern[close + 1..];
        let separator = pattern.split('{').next()?;
        if separator.is_empty() {
            if !pattern.is_empty() {
                return None;
            }
            values.push(rest);
            rest = "";
        } else {
            let at = if !pattern.contains('{') {
                rest.strip_suffix(separator)?.len()
            } else {
                rest.find(separator)?
            };
            values.push(&rest[..at]);
            rest = &rest[at..];
        }
    }
    (rest == pattern).then_some(values)
}

fn substitute(template: &str, values: &[&str]) -> String {
    let mut out = String::new();
    let mut rest = template;
    while let Some(open) = rest.find('{') {
        out.push_str(&rest[..open]);
        let Some(close) = rest[open..].find('}').map(|n| n + open) else {
            break;
        };
        let value = rest[open + 1..close]
            .parse::<usize>()
            .ok()
            .and_then(|i| values.get(i));
        if let Some(value) = value {
            out.push_str(value);
        } else {
            out.push_str(&rest[open..=close]);
        }
        rest = &rest[close + 1..];
    }
    out.push_str(rest);
    out
}

pub fn text(language: Language, source: &str) -> String {
    if language == Language::English || source.is_empty() {
        return source.to_owned();
    }
    if let Some(value) = catalog().get(source) {
        return value.clone();
    }
    // These are structured, app-owned controller/status lines, never dataset
    // task strings. Other unmatched text (including native diagnostics) survives.
    if [
        "LIVE · ",
        "STALE · ",
        "ENDED · ",
        "Simulation · ",
        "Preview only · ",
        "Recording · Gamepad · ",
        "Connecting · ",
        "Disconnected · ",
        "Reconnecting · ",
        "Ended · ",
        "Left · J1",
        "Right · J1",
    ]
    .iter()
    .any(|prefix| source.starts_with(prefix))
    {
        return source
            .split(" · ")
            .map(|part| text(language, part))
            .collect::<Vec<_>>()
            .join(" · ");
    }
    let rig_hint = "Rig loaded. Continue starts LeRobot calibration; follow the prompts and press Continue when asked.";
    if let Some(prefix) = source
        .strip_suffix(rig_hint)
        .and_then(|s| s.strip_suffix('\n'))
    {
        return format!("{}\n{}", text(language, prefix), text(language, rig_hint));
    }
    for (pattern, translated) in patterns() {
        if let Some(values) = parameters(pattern, source) {
            return substitute(translated, &values);
        }
    }
    source.to_owned()
}

#[derive(Default)]
struct Entry {
    source: String,
    rendered: String,
    language: Language,
}

impl Entry {
    fn render(&mut self, current: &str, language: Language) -> Option<String> {
        if current != self.rendered {
            self.source = current.to_owned();
        }
        if current == self.rendered && language == self.language {
            return None;
        }
        self.rendered = text(language, &self.source);
        self.language = language;
        (current != self.rendered).then(|| self.rendered.clone())
    }
}

#[derive(Default)]
struct ListEntry {
    source: Vec<String>,
    rendered: Vec<String>,
    language: Language,
}

impl ListEntry {
    fn render(&mut self, current: &[String], language: Language) -> Option<Vec<String>> {
        if current != self.rendered.as_slice() {
            self.source = current.to_vec();
        }
        if current == self.rendered.as_slice() && language == self.language {
            return None;
        }
        self.rendered = self
            .source
            .iter()
            .map(|item| text(language, item))
            .collect();
        self.language = language;
        (current != self.rendered.as_slice()).then(|| self.rendered.clone())
    }
}

/// Keeps source captions alongside their rendered form, so switching back never
/// relies on reverse translation. Widgets, focus and all application state stay.
#[derive(Default)]
pub struct Localizer {
    entries: HashMap<WidgetUid, Entry>,
    list_entries: HashMap<WidgetUid, ListEntry>,
}

/// Proper nouns, brand names, and universal keyboard/format tokens intentionally
/// kept verbatim in Simplified Chinese UI.
const KEEP_VERBATIM: &[&str] = &[
    "Tab",
    "JSON",
    "#RRGGBB",
    "Codex",
    "DeepSeek",
    "Adora Nano",
    "Unitree G1",
    "AISLE Studio",
];

fn is_kept_verbatim(s: &str) -> bool {
    KEEP_VERBATIM.contains(&s)
}

impl Localizer {
    pub fn untranslated(&self) -> Vec<String> {
        let mut out = std::collections::BTreeSet::new();
        for e in self.entries.values() {
            if e.language == Language::Chinese
                && e.source == e.rendered
                && !is_kept_verbatim(&e.source)
                && e.source.bytes().filter(u8::is_ascii_alphabetic).count() > 2
            {
                out.insert(e.source.clone());
            }
        }
        for le in self.list_entries.values() {
            if le.language == Language::Chinese {
                for (src, ren) in le.source.iter().zip(&le.rendered) {
                    if src == ren
                        && !is_kept_verbatim(src)
                        && src.bytes().filter(u8::is_ascii_alphabetic).count() > 2
                    {
                        out.insert(src.clone());
                    }
                }
            }
        }
        out.into_iter().collect()
    }

    pub fn apply(
        &mut self,
        cx: &mut Cx,
        root: &WidgetRef,
        language: Language,
        protected: &HashSet<WidgetUid>,
    ) {
        let mut seen = HashSet::new();
        self.visit(cx, root, language, protected, &mut seen);
        self.entries.retain(|id, _| seen.contains(id));
        self.list_entries.retain(|id, _| seen.contains(id));
    }

    /// Translate a `DropDown` widget's labels while preserving selection index and original English source.
    pub fn apply_drop_down<S: AsRef<str>>(
        &mut self,
        cx: &mut Cx,
        widget: &WidgetRef,
        sources: &[S],
        language: Language,
    ) {
        if widget.is_empty() {
            return;
        }
        let id = widget.widget_uid();
        let raw: Vec<String> = sources.iter().map(|s| s.as_ref().to_owned()).collect();
        let entry = self.list_entries.entry(id).or_default();
        if entry.source != raw || entry.language != language {
            entry.source = raw;
            entry.rendered = entry
                .source
                .iter()
                .map(|s| text(language, s))
                .collect();
            entry.language = language;
            widget.as_drop_down().set_labels(cx, entry.rendered.clone());
        }
    }

    pub fn apply_panel(&mut self, cx: &mut Cx, panel: &WidgetRef, language: Language) {
        self.visit(cx, panel, language, &HashSet::new(), &mut HashSet::new());
    }

    fn visit(
        &mut self,
        cx: &mut Cx,
        widget: &WidgetRef,
        language: Language,
        protected: &HashSet<WidgetUid>,
        seen: &mut HashSet<WidgetUid>,
    ) {
        let id = widget.widget_uid();
        if !seen.insert(id) {
            return;
        }
        if protected.contains(&id) {
            self.entries.remove(&id);
            self.list_entries.remove(&id);
            return;
        }
        if let Some(mut input) = widget.borrow_mut::<TextInput>() {
            // Only the placeholder is UI text. The editable value, selection and
            // IME composition are never read or changed by localization.
            let current = input.empty_text().to_owned();
            if current != "Your text here" {
                if let Some(value) = self
                    .entries
                    .entry(id)
                    .or_default()
                    .render(&current, language)
                {
                    input.set_empty_text(cx, value);
                }
            }
        } else if let Some(mut seg) = widget.borrow_mut::<SegmentedControl>() {
            let current = seg.options.clone();
            if let Some(rendered) = self
                .list_entries
                .entry(id)
                .or_default()
                .render(&current, language)
            {
                seg.options = rendered;
                drop(seg);
                widget.redraw(cx);
            }
        } else if let Some(mut vi) = widget.borrow_mut::<ValueInput>() {
            let current = vi.label.clone();
            if !current.is_empty() {
                if let Some(value) = self
                    .entries
                    .entry(id)
                    .or_default()
                    .render(&current, language)
                {
                    vi.label = value;
                    drop(vi);
                    widget.redraw(cx);
                }
            }
        } else if widget.borrow::<Label>().is_some() || widget.borrow::<Button>().is_some() {
            let current = widget.text();
            if let Some(value) = self
                .entries
                .entry(id)
                .or_default()
                .render(&current, language)
            {
                widget.set_text(cx, &value);
            }
        }
        let mut children = Vec::new();
        widget.children(&mut |name, child| {
            // Reusable rows carry raw dataset/device/joint/scene-object identifiers.
            if ![
                live_id!(name),
                live_id!(jname),
                live_id!(jn),
                live_id!(dev_name),
                live_id!(dev_detail),
                live_id!(name_0),
                live_id!(name_1),
                live_id!(name_2),
                live_id!(name_3),
                live_id!(name_4),
                live_id!(name_5),
                live_id!(object),
                live_id!(collection),
                live_id!(data_name),
                live_id!(title),
                live_id!(row_btn),
            ]
            .contains(&name)
            {
                children.push(child);
            }
        });
        for child in children {
            self.visit(cx, &child, language, protected, seen);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn switching_back_and_dynamic_updates_preserve_original_sources() {
        let mut entry = Entry::default();
        assert_eq!(
            entry.render("Record", Language::Chinese).as_deref(),
            Some("录制")
        );
        assert_eq!(entry.render("录制", Language::Chinese), None);
        assert_eq!(
            entry.render("录制", Language::English).as_deref(),
            Some("Record")
        );
        assert_eq!(
            entry.render("Stop", Language::Chinese).as_deref(),
            Some("停止")
        );
        assert_eq!(
            entry.render("停止", Language::English).as_deref(),
            Some("Stop")
        );
    }
    #[test]
    fn parameters_are_opaque_and_not_recursive() {
        assert_eq!(
            parameters("Saved {0} · Discarded {1}", "Saved 2 · Discarded 1"),
            Some(vec!["2", "1"])
        );
        assert_eq!(
            parameters("Saved {0} frames", "Saved 2 frames trailing"),
            None
        );
        assert_eq!(
            substitute("已打开 {0}", &["Record/{1}/中文"]),
            "已打开 Record/{1}/中文"
        );
        assert_eq!(text(Language::Chinese, "Speed 0.5×"), "速度 0.5×");
        assert_eq!(
            text(Language::Chinese, "/tmp/Record/机器人"),
            "/tmp/Record/机器人"
        );
        assert_eq!(
            text(Language::Chinese, "unknown native diagnostic"),
            "unknown native diagnostic"
        );
        assert_eq!(text(Language::Chinese, "LIVE · Simulation · Drive · Controller disconnected · ● Recording · 2.8 fps preview"),
            "实时 · 仿真 · 底盘 · 手柄未连接 · ● 录制中 · 预览 2.8 fps");
        assert_eq!(text(Language::Chinese, "Found a port: /dev/Record\nRig loaded. Continue starts LeRobot calibration; follow the prompts and press Continue when asked."),
            "发现串口：/dev/Record\n设备配置已加载。点击“继续”开始校准，随后按提示操作。");
    }
    #[test]
    fn catalog_parameters_are_complete_and_unambiguous() {
        fn slots(s: &str) -> Vec<String> {
            s.split('{')
                .skip(1)
                .map(|p| p.split('}').next().unwrap().to_owned())
                .collect()
        }
        for (source, target) in catalog() {
            assert!(!target.is_empty(), "{source}");
            let mut a = slots(source);
            let mut b = slots(target);
            a.sort();
            b.sort();
            assert_eq!(a, b, "{source}");
            if source.contains("{0}") {
                assert!(
                    source.chars().any(|c| c.is_ascii_alphabetic()),
                    "Unanchored template: {source}"
                );
                let sample = substitute(source, &["0", "1", "2", "3", "4", "5"]);
                assert!(parameters(source, &sample).is_some(), "{source}");
            }
        }
    }
    #[test]
    fn old_and_unknown_locale_preferences_fall_back_to_english() {
        let old: crate::preferences::Session = serde_json::from_str("{}").unwrap();
        assert_eq!(old.language, Language::English);
        let unknown: crate::preferences::Session =
            serde_json::from_str(r#"{"language":"xx"}"#).unwrap();
        assert_eq!(unknown.language, Language::English);
        let chinese: crate::preferences::Session =
            serde_json::from_str(r#"{"language":"zh-CN"}"#).unwrap();
        assert_eq!(chinese.language, Language::Chinese);
    }

    #[test]
    fn list_entry_round_trips_losslessly_and_tracks_dynamic_updates() {
        let mut list = ListEntry::default();
        let src = vec!["X".to_owned(), "Y".to_owned(), "Z".to_owned(), "Normal".to_owned()];
        let zh = list.render(&src, Language::Chinese).unwrap();
        assert_eq!(zh, vec!["X", "Y", "Z", "法线"]);
        // Unchanged on repeated pass
        assert_eq!(list.render(&zh, Language::Chinese), None);
        // Switching back restores exact English without reverse translation
        let en = list.render(&zh, Language::English).unwrap();
        assert_eq!(en, src);
    }

    #[test]
    fn global_language_and_tr_list_follow_active_locale() {
        let prev = current_language();
        set_language(Language::Chinese);
        assert_eq!(tr("Robot"), "机器人");
        assert_eq!(tr("Scene"), "场景");
        assert_eq!(tr("Task"), "任务");
        assert_eq!(tr("Run"), "运行");
        assert_eq!(tr("Evidence"), "证据");
        assert_eq!(tr_list(&["Object Mode", "Edit Mode"]), vec!["物体模式", "编辑模式"]);
        set_language(Language::English);
        assert_eq!(tr("Robot"), "Robot");
        assert_eq!(tr_list(&["Object Mode", "Edit Mode"]), vec!["Object Mode", "Edit Mode"]);
        set_language(prev);
    }
}
