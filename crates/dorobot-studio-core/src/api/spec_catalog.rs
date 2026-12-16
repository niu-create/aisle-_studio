//! Pure-Rust Octos/AISLE skill catalog replacing `tools/aisle_workbench/spec_catalog.py`.
//!
//! Lists, validates, selects, clears, and locks installed skill packages by SHA-256 content
//! digest and robot sensor/action-unit contract with zero Python dependencies.

use std::collections::{BTreeMap, HashSet};
use std::fs;
use std::io;
use std::path::{Path, PathBuf};

use serde_json::{json, Value};
use sha2::{Digest, Sha256};

fn sha256_hex(bytes: &[u8]) -> String {
    let digest = Sha256::digest(bytes);
    let mut out = String::with_capacity(digest.len() * 2);
    for b in digest {
        use std::fmt::Write;
        let _ = write!(&mut out, "{b:02x}");
    }
    out
}

fn canonical_json_bytes(value: &Value) -> Vec<u8> {
    serde_json::to_vec(value).unwrap_or_default()
}

fn save_atomic(path: &Path, value: &Value) -> io::Result<()> {
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent)?;
    }
    let tmp = path.with_extension("json.tmp");
    fs::write(&tmp, canonical_json_bytes(value))?;
    fs::rename(&tmp, path)?;
    Ok(())
}

fn allowed_sensors(robot: &str) -> io::Result<HashSet<&'static str>> {
    match robot {
        "G1" => Ok(["joint_encoders", "imu"].into_iter().collect()),
        "Nano" => Ok(["joint_encoders", "onboard_rgb"].into_iter().collect()),
        other => Err(io::Error::other(format!("Unsupported skill robot '{other}'"))),
    }
}

fn required_units(robot: &str) -> io::Result<HashSet<&'static str>> {
    match robot {
        "G1" => Ok(["rad"].into_iter().collect()),
        "Nano" => Ok(["rad", "m/s", "rad/s"].into_iter().collect()),
        other => Err(io::Error::other(format!("Unsupported skill robot '{other}'"))),
    }
}

fn sources(studio_root: &Path) -> io::Result<BTreeMap<String, PathBuf>> {
    let mut map = BTreeMap::new();
    map.insert(
        "Studio".to_owned(),
        studio_root.join("skills/aisle-nexus-task"),
    );
    if let Ok(reg_path) = std::env::var("DOROBOT_SPEC_SOURCES") {
        let raw = fs::read(&reg_path)?;
        let extra: Value = serde_json::from_slice(&raw)
            .map_err(|e| io::Error::other(format!("Invalid DOROBOT_SPEC_SOURCES: {e}")))?;
        let Some(obj) = extra.as_object() else {
            return Err(io::Error::other(
                "Configure a map of unique package source names. Studio is reserved.",
            ));
        };
        if obj.contains_key("Studio") {
            return Err(io::Error::other(
                "Configure a map of unique package source names. Studio is reserved.",
            ));
        }
        for (k, v) in obj {
            if let Some(p) = v.as_str() {
                map.insert(k.clone(), PathBuf::from(p));
            }
        }
    }
    Ok(map)
}

fn is_executable(meta: &fs::Metadata) -> bool {
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        meta.permissions().mode() & 0o111 != 0
    }
    #[cfg(not(unix))]
    {
        let _ = meta;
        true
    }
}

fn describe_package(root: &Path, source: &str, robot: &str) -> io::Result<Option<Value>> {
    if !root.is_dir() {
        return Err(io::Error::other(format!(
            "Missing installed package from {source}"
        )));
    }
    let mut files = BTreeMap::<String, Value>::new();
    let mut manifest: Option<Value> = None;

    let mut stack = vec![root.to_path_buf()];
    while let Some(dir) = stack.pop() {
        for entry in fs::read_dir(&dir)? {
            let entry = entry?;
            let path = entry.path();
            let meta = fs::symlink_metadata(&path)?;
            if meta.is_dir() {
                stack.push(path);
                continue;
            }
            if !meta.is_file() {
                return Err(io::Error::other(format!(
                    "Unsupported package file {}",
                    path.file_name().and_then(|s| s.to_str()).unwrap_or("")
                )));
            }
            let rel = path
                .strip_prefix(root)
                .unwrap_or(&path)
                .to_string_lossy()
                .replace('\\', "/");
            let data = fs::read(&path)?;
            let exec = is_executable(&meta);
            let sha = sha256_hex(&data);
            if rel == "manifest.json" {
                manifest = Some(
                    serde_json::from_slice(&data)
                        .map_err(|e| io::Error::other(format!("Invalid manifest.json: {e}")))?,
                );
            }
            files.insert(rel, json!({ "executable": exec, "sha256": sha }));
        }
    }

    let Some(manifest) = manifest else {
        return Err(io::Error::other(
            "An installed Octos app skill needs manifest.json and an executable main",
        ));
    };
    let main_exec = files
        .get("main")
        .and_then(|v| v["executable"].as_bool())
        .unwrap_or(false);
    if !main_exec {
        return Err(io::Error::other(
            "An installed Octos app skill needs manifest.json and an executable main",
        ));
    }

    let contract = &manifest["aisle"];
    let profile = &contract["profiles"][robot];
    if !profile.is_object() {
        return Ok(None);
    }
    let allowed = allowed_sensors(robot)?;
    let sensors: Vec<String> = profile["sensors"]
        .as_array()
        .map(|a| a.iter().filter_map(|v| v.as_str().map(str::to_owned)).collect())
        .unwrap_or_default();
    if sensors.iter().any(|s| !allowed.contains(s.as_str())) {
        return Err(io::Error::other(format!(
            "{source} requests a sensor outside the {robot} observation contract"
        )));
    }
    let units_req = required_units(robot)?;
    let units: Vec<String> = profile["action_units"]
        .as_array()
        .map(|a| a.iter().filter_map(|v| v.as_str().map(str::to_owned)).collect())
        .unwrap_or_default();
    let unit_set: HashSet<&str> = units.iter().map(String::as_str).collect();
    if unit_set != units_req {
        return Err(io::Error::other(format!(
            "{source} action units differ from the {robot} adapter"
        )));
    }
    let has_run_task = manifest["tools"]
        .as_array()
        .is_some_and(|a| a.iter().any(|t| t["name"].as_str() == Some("run_task")));
    if contract["verb"].as_str() != Some("vendor.dorobot.aisle.task.run") || !has_run_task {
        return Err(io::Error::other(
            "The package does not expose the AISLE task verb",
        ));
    }

    let files_val = Value::Object(files.into_iter().collect());
    let package_sha256 = sha256_hex(&canonical_json_bytes(&files_val));
    let main_sha256 = files_val["main"]["sha256"]
        .as_str()
        .unwrap_or_default()
        .to_owned();

    Ok(Some(json!({
        "source": source,
        "name": manifest["name"],
        "version": manifest["version"],
        "package_sha256": package_sha256,
        "main_sha256": main_sha256,
        "robot": robot,
        "sensors": sensors,
        "action_units": units,
        "verb": contract["verb"],
    })))
}

fn selected_path(state_dir: &Path, robot: &str) -> PathBuf {
    state_dir.join(format!("selected-{robot}.json"))
}

pub fn selected(state_dir: &Path, robot: &str) -> Option<Value> {
    let p = selected_path(state_dir, robot);
    fs::read(&p)
        .ok()
        .and_then(|b| serde_json::from_slice(&b).ok())
}

pub fn list(studio_root: &Path, state_dir: &Path, robot: &str) -> io::Result<Value> {
    let mut entries = Vec::new();
    let mut errors = Vec::new();
    for (source, root) in sources(studio_root)? {
        match describe_package(&root, &source, robot) {
            Ok(Some(entry)) => entries.push(entry),
            Ok(None) => {}
            Err(e) => errors.push(format!("{source} · {e}")),
        }
    }
    Ok(json!({
        "entries": entries,
        "errors": errors,
        "selected": selected(state_dir, robot),
    }))
}

pub fn select(studio_root: &Path, state_dir: &Path, robot: &str, pin: &Value) -> io::Result<Value> {
    let source = pin["source"]
        .as_str()
        .ok_or_else(|| io::Error::other("Missing skill source"))?;
    let srcs = sources(studio_root)?;
    let root = srcs
        .get(source)
        .ok_or_else(|| io::Error::other(format!("Install the selected skill source {source}")))?;
    let current = describe_package(root, source, robot)?
        .ok_or_else(|| io::Error::other(format!("Skill {source} does not support {robot}")))?;
    if &current != pin {
        return Err(io::Error::other(
            "The installed skill differs from the selected package. Review it in Task.",
        ));
    }
    save_atomic(&selected_path(state_dir, robot), &current)?;
    list(studio_root, state_dir, robot)
}

pub fn clear(studio_root: &Path, state_dir: &Path, robot: &str) -> io::Result<Value> {
    let _ = fs::remove_file(selected_path(state_dir, robot));
    list(studio_root, state_dir, robot)
}

/// Pure-Rust replacement for `spec_catalog.py lock`: verifies the pinned skill package against
/// disk and binds it to the native Rust `dorobot-nexus-native` runtime identity.
pub fn lock(studio_root: &Path, state_dir: &Path, robot: &str) -> Value {
    let Some(pin) = selected(state_dir, robot) else {
        return json!({ "spec_skill": Value::Null });
    };
    let res: io::Result<Value> = (|| {
        let source = pin["source"]
            .as_str()
            .ok_or_else(|| io::Error::other("Missing skill source"))?;
        let srcs = sources(studio_root)?;
        let root = srcs
            .get(source)
            .ok_or_else(|| io::Error::other(format!("Install the selected skill source {source}")))?;
        let current = describe_package(root, source, robot)?
            .ok_or_else(|| io::Error::other(format!("Skill {source} does not support {robot}")))?;
        if current != pin {
            return Err(io::Error::other(
                "The installed skill differs from the selected package. Review it in Task.",
            ));
        }
        Ok(json!({
            "package": current,
            "runtime": {
                "engine": "dorobot-nexus-native",
                "version": env!("CARGO_PKG_VERSION"),
                "mode": "pure-rust",
            }
        }))
    })();
    match res {
        Ok(spec_skill) => json!({ "spec_skill": spec_skill }),
        Err(e) => json!({ "spec_skill": Value::Null, "error": e.to_string() }),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{SystemTime, UNIX_EPOCH};

    #[test]
    fn native_spec_catalog_lists_selects_locks_and_clears_builtin_skill() {
        let studio = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
        if !studio.join("skills/aisle-nexus-task/manifest.json").is_file() {
            return;
        }
        let state = std::env::temp_dir().join(format!(
            "spec_catalog_test_{}",
            SystemTime::now().duration_since(UNIX_EPOCH).unwrap().as_nanos()
        ));
        let listed = list(&studio, &state, "Nano").expect("list Nano skills");
        let entries = listed["entries"].as_array().unwrap();
        assert_eq!(entries.len(), 1);
        assert_eq!(entries[0]["name"], "aisle-nexus-task");

        let sel = select(&studio, &state, "Nano", &entries[0]).expect("select skill");
        assert_eq!(sel["selected"], entries[0]);

        let locked = lock(&studio, &state, "Nano");
        assert_eq!(locked["spec_skill"]["package"], entries[0]);
        assert_eq!(locked["spec_skill"]["runtime"]["mode"], "pure-rust");

        let cleared = clear(&studio, &state, "Nano").expect("clear skill");
        assert!(cleared["selected"].is_null());
        let _ = fs::remove_dir_all(&state);
    }
}
