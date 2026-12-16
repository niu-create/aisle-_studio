use std::env;
use std::ffi::{OsStr, OsString};
use std::path::{Path, PathBuf};

/// Finder launches Studio with a system PATH. Keep explicit shell overrides first,
/// then look in the usual user and package-manager installation directories.
pub(crate) fn agent_path() -> OsString {
    search_path(
        env::var_os("PATH").as_deref(),
        env::var_os("HOME").or_else(|| env::var_os("USERPROFILE")).as_deref().map(Path::new),
        env::var_os("CARGO_HOME").as_deref().map(Path::new),
    )
}

fn search_path(
    inherited: Option<&OsStr>,
    home: Option<&Path>,
    cargo_home: Option<&Path>,
) -> OsString {
    let mut dirs = Vec::new();
    let mut add = |dir: PathBuf| {
        // Relative entries would resolve against the agent's workspace when it launches.
        if dir.is_absolute() && !dirs.contains(&dir) && env::join_paths([&dir]).is_ok() {
            dirs.push(dir);
        }
    };
    if let Some(path) = inherited {
        for dir in env::split_paths(path) {
            add(dir);
        }
    }
    if let Some(home) = home {
        add(home.join(".local/bin"));
    }
    if let Some(cargo_home) = cargo_home {
        add(cargo_home.join("bin"));
    }
    if let Some(home) = home {
        add(home.join(".cargo/bin"));
        add(home.join(".octos/bin"));
    }
    #[cfg(target_os = "macos")]
    add("/opt/homebrew/bin".into());
    #[cfg(unix)]
    for dir in ["/usr/local/bin", "/usr/bin", "/bin"] {
        add(dir.into());
    }
    env::join_paths(dirs).expect("all search directories are valid PATH entries")
}

pub fn which_binary(name: &str) -> Option<PathBuf> {
    find_in_path(name, &agent_path())
}

fn find_in_path(name: &str, path: &OsStr) -> Option<PathBuf> {
    env::split_paths(path)
        .filter(|dir| dir.is_absolute())
        .flat_map(|dir| {
            let exact = dir.join(name);
            #[cfg(windows)]
            let exe = (!name.to_ascii_lowercase().ends_with(".exe"))
                .then(|| dir.join(format!("{name}.exe")));
            #[cfg(not(windows))]
            let exe = None;
            std::iter::once(exact).chain(exe)
        })
        .find(|candidate| {
            let Ok(metadata) = candidate.metadata() else {
                return false;
            };
            #[cfg(unix)]
            {
                use std::os::unix::fs::PermissionsExt;
                metadata.is_file() && metadata.permissions().mode() & 0o111 != 0
            }
            #[cfg(not(unix))]
            metadata.is_file()
        })
}

#[cfg(all(test, unix))]
mod tests {
    use super::*;
    use std::fs;
    use std::os::unix::fs::{symlink, PermissionsExt};
    use std::process::Command;

    #[test]
    fn finder_path_discovers_user_installs_and_runs_env_shims() {
        let home = crate::security::short_runtime_dir("agent-path").unwrap();
        let inherited = home.join("system");
        let local = home.join(".local/bin");
        let cargo = home.join(".cargo/bin");
        let octos = home.join(".octos/bin");
        for dir in [&inherited, &local, &cargo, &octos] {
            fs::create_dir_all(dir).unwrap();
        }
        let write_exe = |path: &Path, body: &str| {
            fs::write(path, body).unwrap();
            fs::set_permissions(path, fs::Permissions::from_mode(0o755)).unwrap();
        };
        write_exe(
            &cargo.join("test-agent-interpreter"),
            "#!/bin/sh\necho ok\n",
        );
        write_exe(
            &home.join("codex-cli"),
            "#!/usr/bin/env test-agent-interpreter\n",
        );
        symlink(home.join("codex-cli"), local.join("codex")).unwrap();
        write_exe(&cargo.join("claude"), "#!/bin/sh\n");
        write_exe(&octos.join("octos"), "#!/bin/sh\n");
        fs::write(inherited.join("claude"), "non-executable shadow").unwrap();
        fs::create_dir(inherited.join("octos")).unwrap();

        let path = search_path(Some(inherited.as_os_str()), Some(&home), None);
        assert_eq!(find_in_path("codex", &path), Some(local.join("codex")));
        assert_eq!(find_in_path("claude", &path), Some(cargo.join("claude")));
        assert_eq!(find_in_path("octos", &path), Some(octos.join("octos")));
        let out = Command::new(local.join("codex"))
            .env_clear()
            .env("PATH", &path)
            .output()
            .unwrap();
        assert!(out.status.success());
        assert_eq!(out.stdout, b"ok\n");

        write_exe(&inherited.join("codex"), "#!/bin/sh\n");
        assert_eq!(find_in_path("codex", &path), Some(inherited.join("codex")));
        assert_eq!(find_in_path("missing-aisle-test-agent", &path), None);
        let dirs: Vec<_> = env::split_paths(&search_path(
            Some(OsStr::new(".::tools")),
            Some(&home),
            None,
        ))
        .collect();
        assert!(dirs.iter().all(|dir| dir.is_absolute()));
        fs::remove_dir_all(home).unwrap();
    }
}

#[cfg(all(test, windows))]
mod which_binary_tests {
    use super::find_in_path;

    #[test]
    fn finds_exe_when_runtime_name_has_no_extension() {
        let dir = std::env::temp_dir().join(format!("aisle-runtime-probe-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let binary = dir.join("aisle-runtime-probe.exe");
        std::fs::write(&binary, b"").unwrap();
        let found = find_in_path("aisle-runtime-probe", dir.as_os_str());
        std::fs::remove_dir_all(&dir).unwrap();
        assert_eq!(found, Some(binary));
    }
}
