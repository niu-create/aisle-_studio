# AISLE Studio

**AISLE Studio** is a standalone, pure-Rust [Makepad](https://github.com/makepad/makepad) desktop workbench for developing, simulating, diagnosing, and evaluating robot tasks with **AISLE** and **Nexus 3D**.

The core workflow runs **100% natively in Rust** — in-process **Nexus 3D (`nexus3d` + `rapier3d-urdf`)** GPU multibody physics on Apple Metal, pure-Rust **LeRobot v2.1** Parquet + MP4 dataset export and synchronized multi-panel Replay, pure-Rust local batch **Experiments** and **Batch evaluation**, a built-in Blender-style 3D **Mesh Editor**, and **native stdio coding-agent bridges** for **Codex**, **Claude Code**, and **Octos** — with **zero Python worker and zero MCP server required**.

**Adora Nano** (dual-arm mobile manipulator, 17 DOF) and **Unitree G1** (humanoid, 29 DOF) are included as reference robots.

[![AISLE Studio running the Nano transfer](media/nano-three-cubes.jpg)](media/nano-three-cubes-3x.mp4)

- [Watch the Nano three-cube transfer at 3× speed](media/nano-three-cubes-3x.mp4) ([run measurements](media/nano-three-cubes.json))
- [Watch the beginner walkthrough](media/beginner-walkthrough.mp4) ([measurements](media/beginner-walkthrough.json))
- [3D Mesh modeling guide](docs/mesh-editor.md)

---

## Highlights

- **Pure-Rust Nexus 3D Physics (`dorobot-nexus-native`)** — URDF inspection, SHA-256 hashing, OBB collision conversion, closed-loop PD motor control on Apple Metal (with automatic CPU fallback), and live 640×400 articulated operator frames.
- **Native Coding-Agent Integration (`dorobot-agent-bridge`)** — Dockable **Studio Agent** (`⌘J`, side or bottom dock) with local **⚙ Agent setup** onboarding for **Codex** (`codex app-server`), **Claude Code** (`claude -p --output-format stream-json`), and **Octos** (`octos serve --stdio` OUP). Live agents build scenes, synthesize controllers, run the full AISLE loop, and diagnose & repair failed trials directly from real telemetry.
- **Host-Enforced Safety Gate** — Read-only/draft actions run safely with 1-click Undo; physical hardware/DDS and release actions raise a default-deny **Approval Modal** (`Esc` denies).
- **Native 3D Scene & Mesh Editor** — Build or import rooms, register robot poses and room photos, and edit polygon meshes (`Subdivide`, `Extrude`, `Move`, `Rotate`, `Scale`, `Undo`/`Redo`, `Apply mesh`) with full revision history.
- **Pure-Rust Experiments, Batch Evaluation & LeRobot Replay** — Run multi-seed local simulation batches with layout preview and retry, verify cohorts with 95% Wilson intervals and matched baseline comparison, export LeRobot v2.1 episodes (Parquet + H.264 MP4), and inspect synchronized 3D URDF + MP4 + Tracking Error + Signals panels in Replay.
- **Themes & Bilingual Localization** — Instant **Dark / Light** theme switching (`⌘⇧L`) and full **English / Simplified Chinese (`中文`)** UI localization persisted across restarts.

---

## Use an existing agent account

Open **Agent setup** to see the Codex, Claude Code, and Octos installations Studio detected on this computer. On first launch, Studio checks each CLI and connects the first verified runtime in that order. Choose another signed-in runtime to switch. A saved provider selection or explicit disconnect takes precedence on later launches.

Codex and Claude Code reuse their own signed-in sessions. For Octos, choose a local profile whose selected provider has an available credential. Credentials stay with the CLI. If you sign in or change a profile while Studio is open, select that runtime and click **Check local account**.

To use the selected agent without its normal permission prompts, choose **Runtime permissions → YOLO · Bypass permissions**, then **Save local agent profile**. The next turn uses that provider’s bypass mode. Codex and Octos request full host access, and Claude Code skips its tool permission checks. Studio remembers this choice separately for each provider. Select **Standard** and save to restore the default for future turns. Studio’s own edit, hardware, and release approvals apply independently.

---

## Quick start (run from source)

### Prerequisites

- **Apple Silicon Mac** (macOS with Metal) or Linux/macOS CPU fallback
- **Rust** toolchain (`cargo`)
- **FFmpeg** with development headers (for MP4 encoding and Replay video decoding; e.g. `brew install ffmpeg` on macOS)
- *Optional*: one or more local coding-agent CLIs installed and signed in (`codex`, `claude`, or `octos`) for AI-authored scenes, controllers, and live trial diagnosis. Built-in reference tasks run completely offline.

### Build and run

```sh
# Optional: fetch high-resolution Unitree G1 CAD meshes (Adora Nano meshes are bundled)
python3 tools/fetch_robot_meshes.py g1

# Launch pure-native AISLE Studio (no Python runtime or MCP server needed)
cargo run --locked --bin aisle-studio
```

> **Legacy Python worker fallback**: Pure-Rust execution is the default. To explicitly route jobs through the legacy Python AISLE worker instead, set `DOROBOT_USE_PYTHON_WORKER=1` and point `DOROBOT_AISLE_PYTHON` / `DOROBOT_AISLE_ROOT` at your Python environment.

---

## Five-stage workflow (`⌘1` – `⌘5`)

A new session opens on **Robot**; existing sessions resume on the last active tab.

1. **Robot (`⌘1`)** — Choose **Adora Nano** (17 DOF) or **Unitree G1** (29 DOF), toggle **Standard** or **Compliant** simulation fixtures, hash and inspect URDF kinematics, jog live forward kinematics in **Joint limits**, import measured head/wrist camera surveys under **Cameras**, and check DDS preflight readiness under **Hardware**.
2. **Scene (`⌘2`)** — Start from the empty-scene launcher (**Ask Agent to Build & Optimize Room**, **Load Starter Cube**, **Build from Photos**, or **Skip → Built-in Room**), compose and register room layouts, edit native polygon assets in **Mesh Edit Mode** (`Tab`), and configure **Physics** conditions.
3. **Task (`⌘3`)** — Bind a saved scene revision (or use the built-in reference room), review **Skill library**, write a task instruction, and prepare a controller with **Use reference task**, **Ask Codex**, **Ask Claude**, **Ask Octos**, or **Prepare with DeepSeek**.
4. **Run (`⌘4`)** — Execute local **Nexus 3D** Apple Metal closed-loop physics with live 640×400 operator video and telemetry, launch multi-seed pure-Rust batches with layout preview and retry under **Experiments**, or connect to a registered **Remote worker** ([worker setup guide](docs/product/aisle-studio/environment/experiments.md#run-on-a-registered-worker)).
5. **Evidence (`⌘5`)** — Inspect pass/fail outcomes and interactive joint-angle curves against target tolerances, click **✦ Diagnose & Fix** on a failed trial to have the connected coding agent diagnose telemetry, repair controller gains, and re-run to convergence, verify or compare cohorts under **Batch evaluation**, export pure-Rust **LeRobot v2.1** episodes, and inspect synchronized 3D + MP4 + Signals in **Replay**.

### Keyboard shortcuts

| Shortcut | Action |
| --- | --- |
| `⌘1` – `⌘5` | Switch between **Robot**, **Scene**, **Task**, **Run**, and **Evidence** |
| `⌘J` | Toggle the dockable **Studio Agent** drawer |
| `⌘⇧L` | Toggle **Dark / Light** theme |
| `Tab` | Toggle **Object Mode / Mesh Edit Mode** in Scene |
| `Esc` | Deny an active host safety approval prompt |

---

## Session storage & environment variables

Sessions default to `~/Library/Application Support/AISLE Studio/aisle` on macOS and `~/.local/share/aisle-studio/aisle` on Linux.

- `DOROBOT_STUDIO_STATE_DIR` — isolate session data, saved agent profiles, scenes, batches, and trials into a custom directory.
- `DOROBOT_NEXUS_FORCE_CPU=1` — force CPU physics fallback instead of Apple Metal.
- `DOROBOT_USE_PYTHON_WORKER=1` — opt into the legacy external Python worker (disabled by default).

---

## Install the macOS release candidate

Open `AISLE-Studio-0.1.0-rc.1-macOS-arm64.dmg`, drag **AISLE Studio** into **Applications**, and launch it. The bundle uses ad-hoc signing; if macOS blocks the first launch, allow it under **System Settings → Privacy & Security → Open Anyway**.

[Build and verify the installer](tools/release/README.md)

---

## Architecture

| Crate / Plugin | Responsibility |
| --- | --- |
| `aisle-studio` (`src/`) | Top-level Makepad shell, 5-stage navigation, dockable Studio Agent (`agent_panel.rs`), local CLI onboarding (`agent_onboarding.rs`), host safety approval modal (`approval_modal.rs`), and bilingual/theme coordination. |
| `crates/dorobot-nexus-native` | Pure-Rust in-process `nexus3d` + `rapier3d-urdf` Apple Metal / CPU physics engine, URDF inspector, OBB mesh collider conversion, and 640×400 operator preview renderer. |
| `crates/dorobot-agent-bridge` | Native stdio transports for Codex (`app-server`), Claude Code (`stream-json`), and Octos (`serve --stdio` OUP), local CLI qualification, sanitized process environments, and host security dispatcher. |
| `crates/dorobot-studio-core` | Core workbench API, pure-Rust LeRobot v2.1 Parquet + MP4 writer, native cohort evaluator, bilingual `i18n` (`en` / `zh-CN`), and multi-panel Replay UI (`play.rs`, `time_series_plot.rs`). |
| `plugins/aisle` | Robot, Scene (3D editor & polygon mesh modeler), Task, Run (live simulation & pure-Rust batch Experiments), and Evidence panels. |
| `crates/dorobot-ux` | Shared design-system tokens, theme shaders, buttons, chips, and `Spark` telemetry charts. |

---

## Verification & testing

### Rust workspace tests (including Apple Metal Nano & G1 closed-loop physics)

```sh
cargo test --workspace
```

### Native offscreen UI verification suites

Build `makepad-remote` from the same Makepad revision as `Cargo.lock`, then run the pure-native offscreen verification scripts:

```sh
cargo build --bin aisle-studio

# Five-stage navigation, responsive sizes (1024×768–1440×900), Nano camera calibration, G1 inspection & room registration
python3 tools/check_navigation.py --studio ./target/debug/aisle-studio \
  --remote "$(command -v makepad-remote)" --session /tmp/aisle-check-nav --backend offscreen

# Dark/Light themes, EN/zh-CN localization, 0 layout overruns, and restart persistence
python3 tools/check_i18n_and_theme.py --studio ./target/debug/aisle-studio \
  --remote "$(command -v makepad-remote)" --session /tmp/aisle-check-i18n --backend offscreen

# Windowless end-to-end smoke check
python3 tools/check_headless.py --studio ./target/debug/aisle-studio \
  --remote "$(command -v makepad-remote)" --session /tmp/aisle-smoke
```

### Screen recording

```sh
python3 tools/record_demo.py --studio ./target/debug/aisle-studio \
  --remote "$(command -v makepad-remote)" --session /tmp/aisle-nano-demo \
  --output /tmp/aisle-nano-3x.mp4
```

Makepad's `offscreen` backend renders full window frames headlessly without requiring a visible desktop window.

---

## Architecture decisions & docs

- [ADR 0001 — Unified Studio Shell & Workflow Consolidation](docs/adr/0001-unified-studio-shell-and-workflow-consolidation.md)
- [ADR 0002 — Unified Design System & Bilingual i18n](docs/adr/0002-unified-design-system-and-bilingual-i18n.md)
- [ADR 0003 — Guided Workflow, Agent Panel & Dynamic Control](docs/adr/0003-guided-workflow-agent-panel-and-dynamic-control.md)
- [Mesh Modeling Guide](docs/mesh-editor.md) · [SPEC Skills Bridge](docs/product/aisle-studio/environment/spec-skills.md) · [DevHub Qualification](docs/product/aisle-studio/environment/devhub/README.md)
- [Product Requirements](docs/product/aisle-studio/PRD.md) · [Navigation Review](docs/product/aisle-studio/environment/robot-first/README.md) · [Qualification Results](docs/product/aisle-studio/environment/skill-qualification/README.md)
- [Original Workbench Design](docs/product/aisle-studio/design-review.md) · [AISLE Runtime](https://github.com/moxin-org/AISLE)
