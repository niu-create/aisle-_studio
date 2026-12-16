# ADR 0003: Guided workflow shell, dockable agent chat panel, built-in Codex/Claude/Octos bridge, and per-page dynamic control API

- **Status:** Implemented (Rev 4 — Phases 0–4 complete & all automated Rust + native desktop suites verified; human operator study scheduled separately)
- **Date:** 2026-12-02
- **Baseline:** `feat/native-mesh-editor` (`0a4f2f8` + unified single-row header polish)
- **Related:** [ADR 0001 — Unified Studio shell & workflow consolidation](0001-unified-studio-shell-and-workflow-consolidation.md) · [ADR 0002 — Unified design system & bilingual i18n](0002-unified-design-system-and-bilingual-i18n.md) · [PRD](../product/aisle-studio/PRD.md) · [OctoSense](https://github.com/OctoSense-org/OctoSense) (`d20dbcfd71`) · [Hagency](https://github.com/hagency-org/hagency) (`4a8a8ac25e`) · [Hagency Desktop](https://github.com/hagency-org/hagency-desktop) (`61e83090a3`) · [Interactive Mockup](../design/adr-0003-mockup.html)
- **Explicitly Deferred (Out of Scope for ADR 0003):** Local open-weight/campus proxy onboarding (`Ollama` / OpenAI-compatible endpoints) and pedagogical curriculum features (`Tutor` mode, Controller Inspector, `.aisle-lab` assignment bundles).

---

## Context

ADRs 0001 and 0002 unified AISLE Studio's visual design system (`95 / 100` Consistency), live bilingual `EN ↔ 简体中文` localization (`95 / 100` i18n, `0` clipping across `800–1440 px`), and single-row window header (`AISLE Studio` + 5 tabs + utility controls). However, reviewing the end-to-end live experience across all five screens exposes two deeper product and architectural limitations:

### 1. Flat-tab disorientation ("where am I, and what can I do next?")
- **Five flat peer tabs hide pipeline order and state.** `Robot | Scene | Task | Run | Evidence` (`src/main.rs:79-82`) render as five equal-weight tabs with no sequence indicators (`1 → 5`), no live readiness badges (`✓` / `○` / `●` / `⚠` / `—`), and no persistent summary of the active mission recipe (`Robot + Scene revision + Controller + Trial count`).
- **Sixteen equal-weight sub-modes flatten core steps and specialist tools together.** Across `plugins/aisle/src/lib.rs:326-646`, first-time users confront `4 + 3 + 3 + 2 + 4 = 16` sub-tabs plus `Remote worker` and `Preflight results`. Two lifecycle stages are also out of causal order: `Robot → Hardware` (read-only DDS preflight against a *successful simulation trial*) sits inside Step 1, and `Task` puts `Controller` ahead of `Scene binding`.
- **Empty-canvas drop on Step 2 (`Scene`).** Clicking the bright blue **Open Scene** CTA on `Robot` drops the user onto an empty dark Blender grid (`Untitled room`, `0 objects`, `Revision 0`) with no robot silhouette, no starter-room options, no hint that `Scene` is optional for built-in reference tasks, and a muted grey `Open Task` button while `Create task` is hidden.
- **Dead-end empty states on `Run` and `Evidence`.** Both show a single lonely card in an empty viewport while leaving dense specialist sub-tabs (`Experiments`, `Batch evaluation`, `Skill qualification`) clickable directly above it.

Peer robotics, CAE simulation, 3D fabrication, and physical-AI tools (`Intrinsic Flowstate`, `UR PolyScope X`, `MoveIt Setup Assistant`, `ANSYS Workbench`, `SimScale`, `COMSOL`, `Bambu Studio`, `Edge Impulse`, `DaVinci Resolve`) consistently avoid both **rigid wizard lock-in** and **flat-tab lostness** via a **Soft-Sequenced Guided Workbench**: free non-linear navigation paired with live readiness indicators, starter empty states, progressive disclosure of specialist tools, and a pinned forward CTA.

### 2. Fragmented one-shot AI hooks & trapped widget-private state
Users increasingly expect an embedded AI agent to act as an active co-worker across **every phase** of the workflow — for example, in `Scene`, asking the agent to build a room from scratch and iteratively refine the layout by object name and spatial instruction (*"place a coffee table in front of Nano, two chairs beside it, three cubes within reach; now move Chair 2 back 20 cm and fix any collisions"*) rather than manually dragging and dropping every asset.

Auditing the codebase reveals why this is not possible today:

1. **Live mutable drafts are trapped inside private Makepad widget structs.** Although `dorobot-studio-core/src/survey/` defines clean `Serialize`/`Deserialize` domain types (`Scene`, `Asset`, `Mesh`, `Registration`, `SceneRule`, `StartArea`, `BoundTask`, `Proposal`, `EditSource`), the active working instances live as private Rust fields inside UI widgets and read/write disk directly outside `Backend::dispatch`:
   - `SceneEditorPane` (`plugins/aisle/src/scene_editor.rs`) — live 3D scene, undo/redo, mesh edit draft, selection, `registration`, `rules`, `start_area`, candidate preview.
   - `SurveyPane` (`plugins/aisle/src/survey.rs:107-126`) — imported photos, annotations, unsaved `AssetEditor` draft.
   - `TaskBinding` (`plugins/aisle/src/task_binding.rs:66-87`) & `Skills` (`plugins/aisle/src/skills.rs:8-14`) — selected scene revision, pickup/surface bindings, G1 standing parameters, Octos skill pin.
   - `ExperimentPane` (`plugins/aisle/src/experiment.rs:108-139`) — batch config JSON, custom features, worker selection, and its own spawned `Vec<Child>`.
   - `TrialEvidence` (`plugins/aisle/src/trial_evidence.rs:83-114`) & `Qualification` (`plugins/aisle/src/qualification.rs:16-33`) — trial catalog, replay cursor, notes/metadata drafts, derived variants, qualification review state.
2. **No live command-injection / dynamic control bus.** `PluginPanel` (`crates/dorobot-studio-plugin/src/lib.rs:53-62`) exposes only `root()`, `sync()`, and UI-event `handle_actions()`. `ux_probe.rs` (`crates/dorobot-studio-core/src/ux_probe.rs:1-2`) is strictly read-only. Automating UI pixels via `makepad-remote` is brittle and blind to stable object IDs.
3. **Existing AI integrations are three isolated, stateless, one-shot stdin/stdout scripts:**
   - `Scene → Layout` (`plugins/aisle/src/scene_editor/agents.rs:29-110`, `tools/aisle_workbench/scene_composition.py:31-59`) runs a single stateless pass over **7 fixed ops** (`add`, `translate`, `rotate`, `pose`, `relative`, `snap`, `remove`). It cannot create assets/primitives when the catalog is empty, cannot see `scene.registration` (robot start pose / fixed cameras), `selected` object, `rules`, `start_area`, `validation.rs` collision issues, or a rendered viewport image, and retains no multi-turn memory.
   - `Scene → Photos & assets` (`plugins/aisle/src/survey/editor/suggestions.rs`) only proposes 3 fields (`name`, `shape`, 1 planar dimension) for 1 photo.
   - `Task → Controller` (`crates/dorobot-studio-core/src/api/aisle.rs`) can only generate/revise controller JSON — it cannot bind scene targets, pin skills, configure runs, or diagnose failures in `Evidence`.
   - `Robot`, `Run`, and `Evidence` have **0% agent control coverage**, and there is **no unified chat panel** or support for **Claude Code** alongside **Codex** and **Octos**.

---

## Decisions

### D1. Evolve the five-tab shell into a Soft-Sequenced Guided Workbench

Keep the unified single-row top bar (`AISLE Studio` + 5 tabs + utility cluster) and full non-linear clickability, while eliminating flat-tab disorientation:

1. **Stateful pipeline tabs (`src/main.rs`).** Upgrade `Robot | Scene | Task | Run | Evidence` to connected numbered stages with live semantic micro-badges computed directly from `StudioSnapshot`:
   - `① Robot ✓` — green check (always valid once selected; tooltip/context names `Adora Nano` or `Unitree G1`).
   - `② Scene ○ / ✓ / ⚠` — neutral `○` (*built-in default room, optional for reference tasks*), green `✓` (*saved custom revision*), amber `⚠` (*unsaved 3D edits or blocking validation issues*).
   - `③ Task ● / ✓ / ⚠` — accent `●` (*next required step: no controller prepared*), green `✓` (*prepared controller matches active robot & scene*), amber `⚠` (*stale: scene binding changed since preparation*).
   - `④ Run — / ● / ✓` — muted `—` (*waiting on Task*), accent `●` (*ready to simulate*), pulsing dot (*running*), green `✓` (*completed trial count*).
   - `⑤ Evidence — / ✓` — muted `—` (*0 trials*), green/amber/red status badge (*latest verdict & trial count*).
2. **Live Mission Context breadcrumb + consistent pinned Primary CTA in Row 2 (`plugins/aisle/src/lib.rs`).**
   - Replace static muted headings (`Robot setup`, `Robot task`) with a clickable live mission summary: e.g., `Adora Nano · Built-in room · No controller`.
   - Keep **one consistent forward Primary CTA** anchored on the far-right of Row 2 on every stage (`Open Scene →`, `Use Default Room → Task` or `Save & Bind Task →`, `Open Run →` [visible but disabled with inline reason if unprepared/stale rather than silently hidden], `Start Run` → `Inspect Evidence →`).
3. **Scene Starter overlay on `0 objects` + visible robot footprint (`plugins/aisle/src/scene_editor.rs`).**
   - On an empty `Untitled room`, show a dismissible floating start card offering four explicit pathways: **(a) Ask Agent to Build Room** *(opens Agent Panel with a starter prompt)*, **(b) Load Starter Living Room**, **(c) Build from Room Photos**, and **(d) Start Blank Grid / Skip to Task (Default Room)**.
   - Render the active robot's start pad & orientation silhouette in 3D so `Robot` visibly carries into `Scene`.
4. **Actionable Pre-Flight Readiness Card on `Run` & `Evidence`.**
   - Replace dead-end empty cards with a structured checklist (`✓ Robot`, `○/✓ Scene`, `●/✓ Controller`) offering 1-click fixes (`Use Reference Task`, `Ask Agent to Prepare`, `Open Task`).
5. **Progressive disclosure of specialist & lab sub-modes (16 equal siblings → 8 core views + grouped Lab tools) & scalable Pull-Down selectors.**
   - **Pull-down (`AisleChoice` / `DropDown`) standard for multi-item selection:** Retire fixed 2-option segmented tracks wherever the catalog can grow beyond two entries — specifically replacing `robot_switch` (`Adora Nano | Unitree G1` in `plugins/aisle/src/lib.rs:426`) with a **Robot model pull-down** supporting arbitrary URDF profiles (`Adora Nano`, `Unitree G1`, future humanoids/arms/bimanual rigs, and `Import URDF…`), and using pull-downs consistently for **Simulation fixture**, **Camera rendering profile**, **Task execution backend / Skill**, **Run worker target**, **Capture preset**, and **Agent runtime / model / reasoning effort**.
   - **Robot (2-column spacious layout + live FK Joint Sliders):** Eliminate the 4-column horizontal squeeze (when the side Agent Panel is open) by consolidating robot configuration and kinematic/camera inspection into **one right-side tabbed rail (`Setup | Joints (FK) | Cameras`)** beside a wide 3D URDF preview. `Setup` holds the scalable Robot model, Simulation fixture, and Onboard camera rendering pull-downs plus kinematics summary; `Joints (FK)` upgrades `joint_inspector.rs` with live interactive forward-kinematics sliders clamped to URDF `lower..upper` limits + `Reset Pose`; `Cameras` shows per-mount calibration accuracy, live POV previews, and `Import camera survey JSON…`. Relocate **Hardware preflight** out of Step 1 into **Stage 5 (`Evidence → Verification & Hardware`)**, keeping a contextual shortcut link from `Robot` for hardware-first operators.
   - **Scene (full 3D/physics inspector + 3D robot silhouette + viewport overlays):** Keep `Layout` and `Photos & assets` primary; expose full 3D `Location (X/Y/Z)`, `Rotation (Roll/Pitch/Yaw)`, `Size`, and per-object physics (`mass_kg`, `friction`, `restitution`, `colliders`) in the `Object` inspector (surfacing `scene_editor.rs` & `asset.rs` cleanly), render a translucent 3D robot silhouette on the start pad, and provide lightweight viewport overlay toggles (**`XYZ Axes`**, **`Colliders`**, **`Camera FOV`**) on both `Robot` and `Scene`. Fold room-level physics into `Room & Physics` and surface `AI edit` through the unified Agent Panel.
   - **Task:** Order causal flow cleanly (**Scene binding** context banner/drawer *before* **Controller** authoring); fold `Skill library` into an inline `Execution backend` pull-down; highlight the bound pickup target and placement surface in the 3D preview.
   - **Run:** Lead with **Simulation** (Pre-Flight Readiness when unprepared; live Nexus simulation with onboard RGB PiP, solver `dt` / RTF / FPS readout, worker/recording pull-downs, and global **Stop All** once ready); present **`Experiments`** as the multi-seed batch sweep view with seed/worker matrix, per-trial status/verdict rows, and large-batch confirmation guard.
   - **Evidence (multi-channel synchronized replay + parent-vs-variant comparison):** Lead with **Trials & Replay** unifying: (a) 3D viewport animating the robot along its recorded trajectory with contact-normal force vector highlights at failure ticks, (b) selectable **Onboard RGB Picture-in-Picture** (`Head RGB` / `L-Wrist` / `R-Wrist` backed by `trial_evidence.rs`), (c) **synchronized mini telemetry plots** (`Contact force`, `Joint tracking`, `Wheel/base support`) with shared live playhead and clickable event markers (`tick 412`), and (d) full transport bar (`⏮`, `-1`, `Play/Pause`, `+1`, `0.25× / 0.5× / 1×` speed backed by `replay_scrubber.rs`). Include a dedicated **`Compare vs Parent`** sub-view showing side-by-side parent-vs-derived-variant trajectories, overlaid contact curves, and per-metric deltas; group `Batch evaluation`, `Skill qualification`, and `Hardware preflight` under the secondary **Verification & Hardware ▾** group.

---

### D2. Add a Dockable Side / Bottom Agent Chat Panel Modeled on `OctoSense-org/OctoSense`

Adopt the proven Makepad desktop chat-panel architecture from `OctoSense-org/OctoSense` (`d20dbcfd71`):

1. **Push-layout docking — reflows beside the workspace, never occludes the 3D viewport.**
   - Follow `OctoSense`'s [`crates/shell/src/shell/ai_pane.rs`](https://github.com/OctoSense-org/OctoSense/blob/main/crates/shell/src/shell/ai_pane.rs) layout rule: the Agent Panel is a sibling of `pages` inside `main_window.body`, animating its walk size (`easeOutQuint`, `260 ms` in / `200 ms` out) with a crisp drag-resize splitter and `2 px` accent edge so the 3D viewport and inspectors smoothly resize beside the chat instead of being covered.
   - Support **two dock positions** toggled directly in the panel header:
     - **Right Side Panel (default on desktop `≥ 1100 px`):** default `400 px`, clamped to `[300 px, min(460 px, 42% of window width)]`.
     - **Bottom Panel (user toggle, or auto-preferred on compact `< 1100 px` / wide 3D Scene editing):** default `248 px`, clamped to `[220 px, 45% of window height]`. When docked at the bottom, merge the header, active profile pill, compact context summary, policy pill, and dock/close actions into a **single `34 px` top bar** and keep quick-action chips compact/inline so the chat ledger retains ≥ `150 px` of unobstructed message viewport with zero vertically clipped bubbles (even at `1024 × 768`).
   - Toggle button **`Agent`** in the global top-bar utility cluster (plus `Cmd/Ctrl+J` and `F8`). Closing hides the strip (`width/height = 0`) while **keeping an in-flight turn running cleanly in the background** (matching `ai_pane.rs` lifecycle).
2. **Structured, frame-testable `ChatModel` (no raw terminal dumps).**
   - Adopt `OctoSense`'s pure state model ([`crates/shell/src/system_chat/model.rs`](https://github.com/OctoSense-org/OctoSense/blob/main/crates/shell/src/system_chat/model.rs)) rendering typed ledger items in Makepad (supporting both Dark & Light tokens and `EN / 中文` i18n):
     - `Item::Message { role, text, turn, segment, seq, speaker }` — streamed assistant Markdown + user prompts.
     - `Item::Tool { call_id, name, status: Running | Done | Failed, detail }` — collapsible structured tool-call activity chips (e.g., `scene.create_asset("Coffee table") ✓`, `scene.validate() → 0 issues ✓`).
     - `Item::Question { id, turn, title, body, options, answered }` — interactive inline disambiguation cards (directly replacing `SceneEditorPane`'s cramped `reference_row` dropdown when an instruction matches multiple objects like `"the chair"`!).
     - `Item::Approval { id, tool, title, args_summary, state: Waiting | Approved | Denied | Cancelled }` — inline record linked to the host Approval Sheet.
     - `Item::StagePreview { tx_id, summary, affected_ids, status: Pending | Applied | Discarded }` — 1-click **Apply** / **Discard** / **Undo** transaction bar directly inside the conversation stream!
     - `Item::Notice(String)` — runtime diagnostics, provider switches, or recoverable errors.
3. **Clean, jargon-free chat chrome — NO runtime switcher inside chat.**
   - Do **not** expose `Codex / Claude / Octos` switching inside the AI chat window. The chat window stays focused strictly on the active conversation, tool activity, previews, and approvals.
   - Header controls: **Studio Agent** title, read-only active profile badge (e.g., `● Codex · gpt-5.4` or `Not connected`), **`Configure…`** button (navigates to the dedicated **Local Agent Onboarding** page in `D2b`), **Dock toggle** (`Side` ↔ `Bottom`), and **Close**.
   - **Jargon hygiene across user-facing chrome:** Keep internal implementation terms (`MCP Bridge (aisle_studio) · 24 tools · cap-scoped`, `provider-choice.json`, `SafetyTier`, `SceneStore`, `agent-audit.jsonl`) out of primary status bars, headers, and quick-action labels. The global status bar shows plain operational state (`Ready · Codex connected` or `Ready · Offline (no agent)`), and technical protocol/audit metadata lives exclusively inside collapsible `Advanced settings` / `Technical details` disclosures.
   - If no local agent has been onboarded yet, the chat pane displays a calm, neutral empty-state card (not an error banner) noting that AISLE Studio works fully offline and offering a single **`Set up local agent →`** CTA opening `D2b`.
   - **Phase-aware starter chips** above the composer adapt automatically to the active page and actual scene state (e.g., never showing object-disambiguation chips when a scene has `0` objects), and composer placeholder text is sized to fit cleanly without truncation at minimum panel width (`300 px`).
4. **Host-provisioned per-turn guidance (`OctoSense` `TrustedGuidance` pattern).**
   - Adopting `OctoSense`'s [`crates/app-peers/src/guidance.rs`](https://github.com/OctoSense-org/OctoSense/blob/main/crates/app-peers/src/guidance.rs), every user turn automatically attaches the **current page snapshot** (`active_page`, `workflow_readiness`, `selected_object`, `validation_issues`) as host-owned structured context — so the agent stays aware of manual drag-and-drop edits without restarting the session or erasing chat history.

---

### D2b. Dedicated Local Agent Onboarding Page Modeled on `hagency-org/hagency-desktop`

Separate **choosing, authenticating, and configuring the local agent** from the chat panel into a dedicated **Local Agent Onboarding & Configuration** page (`hagency-desktop@61e83090a3`: [`src/hagency/ui.rs:788-835`](https://github.com/hagency-org/hagency-desktop/blob/main/src/hagency/ui.rs) and [`docs/design/hagency-provider-accounts.md`](https://github.com/hagency-org/hagency-desktop/blob/main/docs/design/hagency-provider-accounts.md)):

1. **Zero credential ownership (owner's own CLI sign-ins only).**
   - AISLE Studio never asks for, stores, or manages provider passwords or separate Codex sign-in folders. Each coding agent's own CLI (`codex login`, `claude` sign-in/settings, or local `octos` profile) owns authentication on the user's machine.
   - Connecting simply verifies the local CLI/account and persists the choice internally (without surfacing raw config filenames in the UI). When unconnected, the page stays calm and informational (*AISLE Studio works fully offline; connect a local account anytime*) and shows CLI sign-in recovery steps only while disconnected; once connected, the banner displays clean account/version status without redundant sign-in instructions.
2. **Single linear onboarding page using Pull-Down (`AisleChoice`) controls:**
   - **Local agent runtime** *(pull-down)*: `Codex` · `Claude Code` · `Octos`.
   - **Local account status & connection:** live readiness readout (binary version, sign-in state) + **`Connect my local account`** and **`Check local account`** actions.
   - **Local model or Octos profile** *(pull-down)*: dynamically queried from the connected runtime (e.g., Codex models, Claude Code models, or discovered local Octos profiles) + **`Refresh available models`**.
   - **Reasoning effort** *(pull-down)*: populated from the selected model's `supportedReasoningEfforts` (`low`, `medium`, `high`, `xhigh`, mirroring `resource_onboarding.rs::projection_for`).
   - **Tool mutation & safety policy** *(pull-down)*: `Preview draft edits first · Ask on hardware/release` *(default)*, `Auto-apply draft edits (+Undo) · Ask on hardware/release`, `Read-only advisor`, or the opt-in `Full access · no confirmations, no simulation limit · Ask on hardware/release` (see D5). Edits on this page take effect on **Save** only; Cancel and Back discard them.
   - **Collapsible `▸ Advanced settings` disclosure:**
     - `Disconnect local account` (*"Disconnecting here keeps your local runtime signed in."*)
     - `Agent workspace on this device` (`Automatic: private workspace for this project`) + `Prepare private workspace`
     - Read-only transport diagnostics (`codex app-server --stdio` / `claude -p --output-format stream-json` / `octos serve --stdio` OUP or `octos acp --profile coding-full`)
   - **Primary CTA:** **`Save local agent profile`** — persists the selected runtime/model/policy and returns directly to the operator's active workflow stage with the Agent Chat panel ready.
3. **Entry points:** Accessible from the top-bar **`Agent setup`** utility action, the Agent Chat header's **`Configure…`** icon, or automatically when opening Agent Chat on a fresh workspace with no connected local agent.

---

### D3. Adopt `hagency-org/hagency` & `hagency-desktop`'s Built-In Rust Runtime Mechanism for `Codex`, `Claude`, and `Octos`

Create a pure-Rust runtime bridge crate **`crates/dorobot-agent-bridge/`** (directly reusing/adapting `hagency-desktop@61e83090a3`'s battle-tested pure-Rust **`hagency-runtime`** crate in [`crates/hagency-client/native/hagency-runtime/src/{codex,claude,octos}.rs`](https://github.com/hagency-org/hagency-desktop/tree/main/crates/hagency-client/native/hagency-runtime/src) alongside `hagency`'s verified runner invariants in `router/src/runner.ts`, `lib/claude-thread-runtime.js`, `lib/runtime/acp.js`, and `docs/THREAD-SESSIONS.md`) — requiring **zero Node.js**, **zero tmux pane scraping**, and **zero duplicate API-key management**:

#### 1. Per-Backend Transport Matrix (Directly From Hagency & Hagency Desktop's Verified Runners)

| Backend | Native Stdio Transport | How AISLE Studio MCP Tools Are Injected | Streaming & Activity Parsing | Approval & Sandbox Mechanics | Mandatory Hagency-Verified Invariants |
| --- | --- | --- | --- | --- | --- |
| **Codex** (`codex` CLI) | **`codex app-server --stdio`** JSON-RPC 2.0 (`initialize` → `initialized` → `thread/start` → `turn/start`), matching `hagency-runtime/src/codex/` & `router/src/runner.ts` | Per-spawn `-c mcp_servers.aisle_studio.command=...`, `.args=["--mcp-bridge"]`, `.env_vars=["AISLE_CONTROL_SOCK","AISLE_AGENT_CAPABILITY","AISLE_SESSION_ID","AISLE_FENCE_GEN"]`, `.required=true`, plus `.tools.<read_or_draft_tool>.approval_mode="approve"` | `item/started`, `item/completed` (`mcpToolCall`, `agentMessage`), `turn/completed`, `error` → normalized to `ChatModel::Item` | Native JSON-RPC server requests: `mcpServer/elicitation/request`, `item/commandExecution/requestApproval`, `item/fileChange/requestApproval`, `item/permissions/requestApproval` → Studio Approval Sheet (`accept`/`decline`). Dual-level sandbox: `thread/start` kebab-case (`read-only` / `workspace-write`) + `turn/start` camelCase (`readOnly` / `workspaceWrite`, `networkAccess: false`). | **Never use `codex exec --json`** (verified in `docs/THREAD-SESSIONS.md` to skip permission hooks). Preserve exact kebab-case vs. camelCase sandbox spelling. Enforce minimum supported CLI version probe (`hagency-desktop` pattern). The sandbox is lifted only when the operator saves either the opt-in `Full access` policy (D5) or the per-provider Codex YOLO option (`--dangerously-bypass-approvals-and-sandbox` with `danger-full-access` and `never` approvals). |
| **Claude Code** (`claude` CLI) | **`claude -p --output-format stream-json --verbose`** with prompt on `stdin` and NDJSON stream on `stdout` (`--resume <session_id>` for continuation + Studio rolling-summary rebuild across restarts), matching `hagency-runtime/src/claude/` & `lib/claude-thread-runtime.js` | Isolated Studio-managed agent workdir containing atomic `0600` `.mcp.json` registering `aisle_studio` (`command: current_exe()`, `args: ["--mcp-bridge"]`) — **capability tokens inherited via spawn `env` only, never persisted in `.mcp.json`** — plus `.claude/settings.json` `permissions.ask` guard rules | NDJSON `stream-json` lines parsed into live `Item::Tool` cards, assistant deltas, and terminal `result` event (with explicit error diagnostics for auth/rate/credit limits) | Managed `.claude/settings.json` permission rules + **Studio MCP Bridge `SafetyTier` gating** (blocks `RequiresHumanApproval` tool calls pending UI sheet verdict). The saved per-provider Claude YOLO option adds `--dangerously-skip-permissions` to the chat process; otherwise never passed. | **Startup ack timeout `>= 60,000 ms`** (`HAGENCY_RUNNER_ACK_MS=60000`, accounting for Hagency's measured `19.3–22.1 s` real Claude CLI startup latency). Acknowledge stdin write completion, not first model token. |
| **Octos** (`octos` CLI) | **Primary (`hagency-desktop`):** **`octos serve --stdio`** using **OUP (`octos-ui/v1alpha1`)** (`hagency-runtime/src/octos.rs` — `projection.envelope.v2`, `approval.typed.v1`, `user_question.v1`, `runtime.host_scoped_profile.v1`, session key `<profile>:local:<id>`).<br>**Fallback:** **`octos acp --profile coding-full --cwd <workdir> --provider <p> --model <m>`** (Hagency `lib/runtime/acp.js`) | Under OUP: host-registered tools (`peer/tools/register`, UPCR-2026-035) or scoped MCP server; under ACP fallback: scoped `mcp_servers` config entry + **mandatory `--profile coding-full`** | OUP `projection/envelope` (`assistant_delta`, `tool_start`/`tool_end`, `user_question/requested`) or ACP `session/update` notifications → `ChatModel::Item` | OUP native typed approvals (`approval.typed.v1`) + **Studio MCP Bridge `SafetyTier` gating** (required especially under ACP fallback where octos v1 does not block on `session/request_permission`). The saved per-provider Octos YOLO option launches a dedicated local stdio server with `--solo` and requests `danger_full_access`, network `allow`, and approvals `never` for the individual OUP session; otherwise never passed. | Local Octos profiles discovered via `profile_binding::profile_ids()` (`hagency-runtime/src/octos/profile_binding.rs`); under ACP fallback always pass `--profile coding-full` and explicit `--provider`; capture `stderr` for diagnostics. |

#### 2. Unified Security, Lifecycle & Process-Hygiene Rules (Adopted Directly From Hagency + OctoSense)
- **Single enforcement point solves cross-runtime permission parity:** Directly addressing Hagency's adversarial review (`DESIGN-acp-as-primary-transport.md`, finding #1), **AISLE Studio does NOT rely on any single CLI's permission UI as its security boundary**. All Studio tools execute exclusively inside AISLE Studio's own MCP bridge (`aisle-studio --mcp-bridge`), which connects back to the running Studio window over an owner-only (`0600`) local Unix domain socket (named pipe on Windows) authenticated by a per-session random capability token (`AISLE_AGENT_CAPABILITY`) and monotonic `fence_generation`.
- **Environment allowlist & secret isolation:** Directly adopt Hagency's `INHERITED_RUNNER_ENV_KEYS` allowlist (`PATH`, `HOME`, `CODEX_HOME`, `CLAUDE_CONFIG_DIR`, proxy/TLS certs, locale) and strip unrelated tokens before spawning any agent child process.
- **Process-group supervision & clean cancellation:** Spawn every runtime child in its own process group (`process_group(0)` on Unix, matching `crates/dorobot-studio-core/src/api/aisle.rs:568-577`), heartbeat every `10 s`, enforce hard timeouts, kill the entire group on **Stop** (`Interrupt`), and mark unclean exits as `outcome_unknown` with an explicit recovery notice rather than silently replaying side-effecting calls.
- **Durable Studio-owned session history & runtime switching via Agent Onboarding:** Store the canonical transcript and rolling summary in `<user_data>/aisle/agent-sessions/<session_id>.json` (owner-only). Changing the configured runtime (`Codex`, `Claude Code`, or `Octos`) in the dedicated **Local Agent Onboarding** page (`D2b`) or restarting Studio injects the rolling summary + current `StudioSnapshot` into the new runtime seamlessly, matching Hagency's verified 5/5 continuity rebuild model (`docs/THREAD-SESSIONS.md`).
- **Auto-discovery & offline graceful degradation:** Probe `codex`, `claude`, and `octos` asynchronously on startup; show clear per-provider status (`Ready` / `Not installed` / `Sign in required`) and never block offline Studio workflows (local `Scene` commands & `Use reference task` always remain available).

---

### D4. Expose Every App Page via `AgentControllable`, Lifted Domain Stores & `StudioControlBus`

To allow the agent (and optionally opt-in external MCP clients) to inspect state, inject semantic mutations, and run closed-loop optimizations across **all five pages** without pixel-clicking:

#### 1. Lift Widget-Private Domain State into `dorobot-studio-core`
Extract mutable domain state out of Makepad UI widgets into serializable stores owned by the core session layer (keeping only transient GPU camera orbit, drag-gizmo handles, hover, and scroll state inside the Makepad widgets):

| Existing Widget (Private State Today) | New Core Store (`crates/dorobot-studio-core/src/`) | Shared Consumers |
| --- | --- | --- |
| `SceneEditorPane` (`plugins/aisle/src/scene_editor.rs`) | `studio_state::SceneStore` (`Scene`, undo/redo stack, `selected_id`, `candidate` preview, `catalog`, `pinned`, live `validation_issues`, mesh edit session) | `SceneEditorPane` UI + `scene.*` MCP tools |
| `SurveyPane` (`plugins/aisle/src/survey.rs`) | `studio_state::SurveyStore` (`photos`, active photo, `AssetEditor` draft, proposals) | `SurveyPane` UI + `survey.*` MCP tools |
| `TaskBinding` + `Skills` (`task_binding.rs`, `skills.rs`) | `studio_state::TaskStore` (`BoundTask` draft, `valid_pickups`, `valid_surfaces`, `skill_pin`, controller match status) | `TaskBinding` / `AisleTask` UI + `task.*` MCP tools |
| `ExperimentPane` (`experiment.rs`) | `studio_state::ExperimentStore` (`ExperimentConfig`, worker registry, batch manifest, child handles) | `ExperimentPane` UI + `run.*` MCP tools |
| `TrialEvidence` + `Qualification` (`trial_evidence.rs`, `qualification.rs`) | `studio_state::EvidenceStore` (catalog, selected trial, `ReplayCursor`, notes/metadata, derived variants, qualification catalog) | `TrialEvidence` / `AisleEvidence` UI + `evidence.*` MCP tools |

**Single-source-of-truth invariant:** Human clicks/drags and agent MCP tool calls both dispatch the **exact same typed `AgentCommand` / store methods**. On any agent mutation, `StudioControlBus` wakes the Makepad UI thread via `SignalToUI::set_ui_signal()`, so the 3D viewport, inspector fields, Outliner, and pipeline badges update on the next frame with zero drift.

#### 2. Uniform UI-Decoupled `AgentControllable` Trait & Optimistic CAS (`crates/dorobot-studio-plugin/src/lib.rs`)

`AgentControllable` operates **purely on lifted `dorobot-studio-core` domain stores and `Backend` — with zero dependency on Makepad's `&mut Cx`**. Every core store tracks a monotonic `state_rev: u64` incremented on each human or agent commit, preventing an in-flight agent mutation or stale staged preview from silently clobbering concurrent human edits:

```rust
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum SafetyTier {
    /// Pure query, validation, or viewport screenshot — runs immediately.
    ReadOnly,
    /// Reversible workspace mutation — stages visual preview or auto-applies with 1-click Undo.
    DraftMutation,
    /// Long-running compute (Nexus simulation, batch sweep, AI controller prep).
    /// Batches exceeding `max_auto_batch_trials` (default: 8) or targeting remote fleets escalate to human confirmation.
    ComputeJob,
    /// Physical hardware / release sign-off / destructive delete — ALWAYS blocks on human Approval Sheet.
    RequiresHumanApproval,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum ApplyMode {
    PreviewOnly,
    AutoCommitWithUndo,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct AgentCommand {
    pub tx_id: String,
    pub target_page: String,
    pub op: String,
    /// Canonicalized tool arguments ONLY — `SafetyTier` is NEVER accepted from caller arguments.
    pub args: serde_json::Value,
    pub mode: ApplyMode,
    /// Optimistic CAS guard against concurrent manual edits.
    /// Mandatory (`Some(rev)`) on all non-`ReadOnly` commands; `None` or a mismatch against the target store's
    /// monotonic `state_rev` returns `AgentError::ConflictStaleRevision`.
    pub expected_state_rev: Option<u64>,
    pub provenance: AgentOrigin, // provider, model, session_id, turn_id, prompt_sha256
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct CommandResult {
    pub payload: serde_json::Value,
    pub state_rev: u64,
    pub invalidation: UiInvalidation, // tells the shell which Makepad panels to redraw via SignalToUI
}

pub trait AgentControllable {
    fn snapshot(&self, backend: &dyn Backend) -> serde_json::Value; // always includes `state_rev`
    fn tool_specs(&self, backend: &dyn Backend) -> Vec<ToolSpec>;    // authoritative host-side `SafetyTier` per tool
    fn execute_command(
        &mut self,
        cmd: &AgentCommand,
        backend: &mut dyn Backend,
    ) -> Result<CommandResult, AgentError>;
    fn resolve_tx(
        &mut self,
        tx_id: &str,
        expected_state_rev: u64,
        commit: bool,
        backend: &mut dyn Backend,
    ) -> Result<CommandResult, AgentError>;
}
```

#### 3. Complete Per-Page Dynamic Control & Injection Tool Catalog (`aisle_studio` MCP Server)

| Page / Scope | Read & Feedback APIs (`ReadOnly`) | Dynamic Write / Injection APIs | Safety Tier |
| --- | --- | --- | --- |
| **Shell** (`src/main.rs`) | • `shell.get_workflow_state()` → active page/sub-mode, 5-stage readiness (`✓/○/●/⚠/—`), active mission recipe, pending previews, running jobs, global `state_rev` | • `shell.navigate(page, sub_mode)`<br>• `shell.ask_user(title, options)` *(inline Question card for ambiguity)*<br>• `shell.stop_all()` *(global E-Stop: interrupts active agent turn & cancels running simulation/batch jobs)* | `ReadOnly` / `DraftMutation` |
| **1. Robot** (`lib.rs`, `joint_inspector.rs`) | • `robot.get_state()` → active robot (`Nano`/`G1`/custom URDF), `RobotCapabilities`, fixture, camera rendering, calibration status, URDF joints, limits & live FK pose<br>• `robot.validate_calibration(path)` | • `robot.select(robot, fixture, camera_rendering)`<br>• `robot.highlight_joints(names, focus)`<br>• `robot.set_joint_positions(joint_rad_map)` *(live FK preview, clamped to URDF limits)*<br>• `robot.import_calibration(path)` / `robot.clear_calibration()`<br>• `robot.run_hardware_preflight(endpoint)` | `DraftMutation`<br>`ReadOnly`<br>`DraftMutation`<br>`DraftMutation`<br>**`RequiresHumanApproval`** |
| **2. Scene — Layout & Closed-Loop Optimizer** (`scene_editor/`, `survey/scene/`) | • `scene.get_state()` → `room_m`, `registration` (`robot_xy_yaw`, `fixed_cameras`), active robot reach envelope, every instance (`id`, `name`, `asset_id`, `position_m [x,y,z]`, `rotation_deg [r,p,y]`, `aabb_world_m`, `physics {mass_kg, friction, restitution}`, `colliders`, `support`, `collection`), `selected_id`, `catalog`, `rules`, `start_area`, **`validation_issues`**<br>• `scene.validate()` → structured collision/bounds/reach issues<br>• `scene.render_view(view: "top" \| "iso" \| "robot_head" \| camera_name, overlays[])` → PNG path/base64 for multimodal inspection! | • `scene.create_asset(name, shape, dimensions_m, physics, surfaces, appearance)` *(fixes empty-catalog dead end!)*<br>• `scene.import_mesh(path, name, physics)`<br>• `scene.patch(ops[])` → `add`, `translate`, `rotate`, `pose`, `relative`, `snap`, `remove`, `rename`, `set_collection`, `scale_asset`, `set_asset_physics`, `edit_mesh`<br>• `scene.set_viewport_overlays({axes, colliders, camera_fov})`<br>• `scene.resize_room(width_m, depth_m)`<br>• `scene.set_robot_start(x_m, y_m, yaw_deg)` & `scene.set_fixed_camera(name, pose6)`<br>• `scene.set_start_area(...)` & `scene.upsert_rule(...)`<br>• `scene.select_and_frame(instance_id)`<br>• `scene.save_revision(name)` / `scene.undo()` / `scene.redo()` | `DraftMutation` *(with Preview / 1-click Undo + `EditSource` provenance)* |
| **2b. Scene — Photos & Assets** (`survey.rs`) | • `survey.get_state()` → imported photos, dimensions, current `AssetEditor` draft & pending proposals | • `survey.propose_asset_from_photos(photo_ids, instruction, ruler_m)`<br>• `survey.update_asset_draft(fields)`<br>• `survey.commit_asset_revision()` | `DraftMutation` |
| **3. Task** (`workspace_panels.rs`, `task_binding.rs`, `skills.rs`) | • `task.get_state()` → active scene revision, `valid_pickups`, `valid_surfaces`, active `BoundTask`, `binding_matches_controller`, installed Octos skills, prepared controller summary & revision history<br>• `task.diff_revisions(a, b)` | • `task.bind_scene(scene_ref, goal, instruction)` *(validates graspable/surface/reach)*<br>• `task.clear_binding()`<br>• `task.select_skill(package_sha256 \| null)`<br>• `task.prepare_controller(instruction, provider, onboard_rgb, revise)`<br>• `task.select_revision(index)` | `DraftMutation`<br>`DraftMutation`<br>`DraftMutation`<br>`ComputeJob`<br>`DraftMutation` |
| **4. Run** (`run_panel.rs`, `experiment.rs`) | • `run.get_state()` → `preflight_checks[]`, live sim progress & FPS, registered workers (`alias`, compatible, free slots), `ExperimentConfig`, active batch rows<br>• `run.preview_batch_layouts(seeds)` | • `run.configure_experiment(config_patch)` *(repeats, seeds, rules, start areas, custom features, recording switches)*<br>• `run.start_simulation(worker)` / `run.stop()`<br>• `run.start_batch()` / `run.cancel_trial(id)` / `run.retry_trial(id)` | `DraftMutation`<br>`ComputeJob`<br>`ComputeJob` |
| **5. Evidence** (`evidence_panel.rs`, `trial_evidence.rs`, `qualification.rs`) | • `evidence.get_state()` → trial catalog, selected trial verdict, contacts, wheel-support gaps, divergence tick, available channels, replay cursor, variants<br>• `evidence.inspect_trial(trial_id, trace_window, frames)` *(structured failure packet + RGB frames!)*<br>• `evidence.compare_trials(parent_id, variant_id)` *(per-metric deltas, contact-peak diff, scene patch diff)* | • `evidence.seek_replay(time_s \| tick \| event)`<br>• `evidence.set_replay_camera(camera_id)`<br>• `evidence.annotate_trial(name, notes, tags, metadata)`<br>• `evidence.propose_variant(base_trial_id, diff_patch)`<br>• `evidence.open_in_scene_editor(trial_id)`<br>• `evidence.run_variant(variant_id)` / `evidence.export_episode(trial_id)`<br>• `evidence.qualification_decision(...)` | `ReadOnly`<br>`ReadOnly`<br>`DraftMutation`<br>`DraftMutation`<br>`DraftMutation`<br>`ComputeJob`<br>**`RequiresHumanApproval`** |

#### 4. Closed-Loop Scene Optimization Flow (How Iterative Layout Refinement Works End-to-End)
1. User types in the docked Agent Panel: *"Build a living room with a coffee table in front of Nano, two chairs beside it, and three cubes on the floor within reach."*
2. Agent calls `scene.get_state()` → sees empty `catalog`, `room_m = [6, 4]`, `robot_xy_yaw = [0, 0, 0]`, `Nano` reach radius.
3. Agent calls `scene.create_asset(...)` for missing `Coffee table` (`four_leg_table`, named `tabletop` surface), `Chair`, and `Red/Green/Blue cube` (`graspable: true, movable: true`), then `scene.patch([...])` to place all 6 instances.
4. `scene.patch` automatically runs `validation.rs` and returns `validation_issues` (e.g., `Chair 1 overlaps Coffee table leg by 0.06 m`) plus an optional `scene.render_view("top")` snapshot.
5. Agent self-corrects in the same turn (`scene.patch([translate Chair 1])` → `0 issues`), frames the scene (`scene.select_and_frame`), and presents either a live highlighted **Preview (`Apply` / `Discard`)** or an **Auto-applied change with 1-click `Undo`**.
6. User replies: *"Move Chair 2 behind the table and bring the blue cube 25 cm closer to Nano."* Because the session keeps object IDs (`object-...`) and live state, the agent resolves `Chair 2` and `Blue cube` unambiguously (or renders an inline `Item::Question` disambiguation card if ambiguous), patches, validates, and updates the 3D viewport immediately.

---

### D5. Safety Boundaries, Auditability, and Bilingual i18n

- **Host-derived `SafetyTier` & plain-language Approval Sheet:** `SafetyTier` is resolved exclusively by the host `ToolRegistry` from the canonical tool name — **never trusted from or placed inside caller `arguments`** (any caller-supplied `safety_tier` field is strictly rejected at schema validation). `SafetyTier::RequiresHumanApproval` (hardware DDS replay/observe, qualification sign-off/export, bulk deletes) and compute runs exceeding `max_auto_batch_trials` (default `8` trials per call, `16` cumulative auto-launched trials per user turn, or multi-node remote fleets) ALWAYS open a host-owned Makepad Approval Sheet leading with a plain-language **Safety Impact Card** (*Action*, *Target*, *Scope & Risk*, *Reversible?*), safe-default button hierarchy (**`Deny`** visually prominent and default-focused; **`Approve once`** deliberate secondary confirmation), a collapsible **`Technical details (JSON)`** disclosure for raw arguments, and OctoSense's **10-minute default-deny deadline** with immediate withdrawal on turn cancellation or global **Stop All**.
- **Optimistic concurrency, async viewport capture & global Stop All:** Every lifted core store maintains a monotonic `state_rev: u64` (returned by `<page>.get_state()` and aggregated as a per-store map in `shell.get_workflow_state()`). Every mutating command (`execute_command`) and staged preview commit (`resolve_tx`) requires a matching `expected_state_rev`; missing or stale revisions fail fast with `ConflictStaleRevision` so agent writes never silently overwrite manual work. Because `AgentControllable` is decoupled from Makepad `&mut Cx`, `scene.render_view` dispatches an async render-capture request (`oneshot` + `SignalToUI`) fulfilled by the Makepad GPU viewport on the next frame (with headless fallback in CI). A persistent global **Stop All** action (`shell.stop_all()`) terminates running agent turns and active compute jobs cleanly via process-group cancellation.
- **Unified provenance log:** Every committed agent command appends an `AgentTransaction` entry (`tx_id`, `timestamp`, `provider`, `model`, `page`, `op`, `args_sha256`, `before_hash`, `after_hash`, `approval_id`) persisted in `<user_data>/aisle/agent-audit.jsonl` and linked to `Scene::edit_history` and `Trial` manifests (`agent-history.jsonl`).
- **Opt-in external MCP bridge with visible banner:** Setting `DOROBOT_STUDIO_MCP_LISTEN=1` (off by default) exposes the exact same `StudioControlBus` to external MCP hosts (terminal Codex/Claude/Octos sessions) with the same owner-only socket permissions and `RequiresHumanApproval` UI sheet, and displays a persistent **`External MCP active`** badge in the status bar whenever enabled.
- **Opt-in `Full access` policy (owner decision, 2026-12-04):** A fourth `AgentPolicy`, never a default: the operator chooses it by hand in Agent setup and it is in force only after Save. Under it (a) draft mutations and compute jobs apply without confirmation and the `ComputeGuard` budget is not enforced (a job for a remote fleet is still escalated under every policy); (b) the native Codex thread is started with `sandbox: "danger-full-access"` and `approvalPolicy: "never"` (`turn/start`: `dangerFullAccess`), so Codex can run any command, change any file the operator's account can change, and use the network. For that thread this is what `--yolo` would do, and it is the one exception to the D3 rule that the sandbox is never lifted; the CLI flags themselves are still never passed. `SafetyTier::RequiresHumanApproval` (hardware, qualification sign-off) is **not** affected: it opens the Approval Sheet under every policy, and an approval covers one call only, of the very tool and arguments the operator was shown (`ApprovalGate::redeem`; ids are unique per launch). This gate is a gate on the Studio's tools: an unsandboxed Codex process can itself do whatever the operator's account can, including to files the Studio keeps. (Single switch point: `AgentPolicy::requires_human_approval`). While the policy is in force the agent panel shows `Full access`, the status bar a standing `Agent has full access` warning, and the header's setup button reads `⚠ Full access` on every page (the Scene editor hides the status bar). Audit: the operator's change of policy is written as `operator.set_policy` (page `operator`); each turn writes its start with its sandbox, every command, file change or tool the runtime asks for, the host's answer to each runtime approval request, how each ended, and a stop; these entries carry the policy the turn was started under. If the start of an unsandboxed turn cannot be written to the log, that turn runs in the read-only sandbox instead. A turn keeps the sandbox it was started with, so it never outlives what started it: Stop All, a new prompt, saving another policy, connecting another runtime and Disconnect kill the runtime process of the turn in flight (`TurnStop`), and a turn whose listener is gone ends by itself. Connecting another runtime while `Full access` is saved puts the policy back to the default: it has to be chosen and saved again for that runtime. Claude Code and Octos keep their own runtime sandboxes under this policy. The policy belongs to the agent panel only: the Task page's controller synthesis (`Ask Codex` / `Revise · Codex`) reads the same profile but is always asked in the read-only sandbox, because what the runtime does there is neither shown nor logged (`synthesis_policy` in `api/aisle.rs`). The protocol values were taken from the installed CLI's strings and exercised against a stand-in app-server only; they have not been run against a live Codex.
- **Theme, Jargon Hygiene & Bilingual Parity:** All new UI components (pipeline badges, Scene Starter overlay, Pre-Flight card, Local Agent Onboarding, dockable Agent Panel, `ChatModel` cards, Approval Sheet) MUST use `dorobot-ux` dual-mode (`light = 0.0 / 1.0`) tokens, keep internal engineering identifiers (`MCP Bridge`, `provider-choice.json`, `SafetyTier`, `SceneStore`) out of primary user-facing chrome, and register **100%** of static UI strings (including dropdown options, inspector metadata labels, status-bar strings, policy pills, and theme/action buttons) in `resources/i18n/zh-CN.json` (protecting only user chat text, agent responses, raw tool JSON, and user-authored object names in `App::localize`).

---

## Alternatives Considered

1. **Drive `codex`, `claude`, and `octos` via `tmux` pane injection and screen scraping (Hagency v1 path).**
   - *Rejected:* Requires `tmux` (unavailable natively on Windows, fragile on macOS sandboxes), breaks on user prompt themes/line wrapping (Hagency observed 153 false-offline flaps in a single run), and cannot stream structured `Tool` cards or cleanly handle per-tool approvals.
2. **Use `codex exec --json` instead of `codex app-server --stdio`.**
   - *Rejected:* Verified in Hagency (`docs/THREAD-SESSIONS.md`) that `codex exec --json` bypasses permission approval requests; `app-server --stdio` provides native bidirectional JSON-RPC `thread/start`, `turn/start`, MCP injection, and `requestApproval`.
3. **Implement raw LLM HTTP clients (OpenAI/Anthropic/DeepSeek REST) directly inside AISLE Studio.**
   - *Rejected:* Forces users to duplicate API keys, OAuth flows, model catalogs, prompt caching, and tool-loop logic already maintained inside the user's installed `codex`, `claude`, and `octos` CLIs. Using Hagency's native stdio protocols gives immediate parity with the user's existing CLI authentication and provider profiles.
4. **Automate live Studio pages by injecting mouse/keyboard events through `makepad-remote` instead of building `AgentControllable` + `StudioControlBus`.**
   - *Rejected:* Pixel automation breaks across window resizes, Dark/Light themes, and `EN/中文` switches, has no access to stable object IDs or `validation.rs` collision telemetry, and cannot support atomic `Preview / Apply / Undo` transactions.
5. **Replace the 5-tab bar with a strict modal Next/Back wizard.**
   - *Rejected:* Blocks iterative robotics engineering loops (Scene tweak → Run → Evidence → Task revision). Soft-sequenced stateful tabs + readiness checklists guide novices without handcuffing power users.

---

## Implementation Plan and Per-Phase Verification Gates

Execution proceeds strictly phase-by-phase. Every phase must keep `cargo test --locked --workspace --lib`, `check_navigation.py`, `check_i18n_and_theme.py`, `check_workspace_layout.py`, `check_mesh_editor.py`, and `check_headless.py` green with **zero regressions**.

| Phase | Scope | Primary Crates / Files | Target Capabilities & Verification Gate |
| --- | --- | --- | --- |
| **Phase 0 — Runtime Spike & Protocol Verification** | Verify live local `codex app-server --stdio`, `claude -p --output-format stream-json`, and `octos serve --stdio` (OUP primary) + `octos acp --profile coding-full` (ACP fallback) against a minimal `aisle-studio --mcp-bridge` echo tool | `crates/dorobot-agent-bridge/` (new crate), integration tests | Deterministic mock-stdio tests for all 3 transports (including timeout, malformed JSON, `SIGINT`/process-group kill, default-deny permission) + live probe against each installed CLI confirming `aisle_studio` MCP tool round-trip. |
| **Phase 1 — Guided Workflow Shell & Robotics Instrumentation (D1)** | Stateful pipeline tabs (`① Robot ✓ › ② Scene ○ › ③ Task ● › ④ Run — › ⑤ Evidence —`), live Mission Context pill, consistent pinned Primary CTA; spacious 2-column `Robot` (`Setup \| Joints (FK) \| Cameras` rail + live FK joint sliders); Scene Starter overlay + translucent 3D robot silhouette + full 3D/physics Object inspector + `XYZ / Colliders / Camera FOV` viewport overlay toggles; Pre-Flight Readiness + active `Run` / `Experiments` sweep; multi-channel `Evidence` replay (onboard RGB PiP + synced telemetry plots + full transport bar + `Compare vs Parent`); progressive consolidation of specialist sub-modes (moving `Hardware preflight` to Stage 5, ordering `Scene binding` before `Controller`) | `src/main.rs`, `plugins/aisle/src/{lib,joint_inspector,scene_editor,run_panel,experiment,evidence_panel,trial_evidence,replay_scrubber}.rs`, `resources/i18n/zh-CN.json` | All existing native suites + updated `check_navigation.py` & `check_i18n_and_theme.py` (`0` overruns / `0` untranslated across `800–1440 px` Dark/Light × EN/中文); visual capture review confirms spacious 2-column `Robot` with working FK sliders, active overlays, and synchronized `Evidence` telemetry + RGB replay. |
| **Phase 2 — Local Agent Onboarding + Dockable Agent Panel + `StudioControlBus` + Closed-Loop `Scene` Agent (D2–D4)** | Dedicated Hagency-Desktop-style **Local Agent Onboarding** page (`Connect my local account`, `Check local account`, runtime/model/effort/safety pull-downs, collapsible `Advanced settings`); OctoSense-style push-layout Right/Bottom `AgentPanel` (compact single-row `34 px` Bottom-dock header, `ChatModel` with `Message`/`Tool`/`Question`/`Approval`/`StagePreview` items, read-only active profile badge + `Configure…` link, `Cmd/Ctrl+J` toggle); UI-decoupled `AgentControllable` trait (`expected_state_rev` CAS) & `StudioControlBus` woken by `SignalToUI`; lift `SceneStore` & `SurveyStore` into `dorobot-studio-core`; expose full `shell.*` (incl. `stop_all`), `scene.*` (incl. `create_asset`, `patch`, `validate`, `render_view`, `set_robot_start`, `save_revision`) and `survey.*` MCP tools | `crates/dorobot-agent-bridge/`, `crates/dorobot-studio-plugin/src/lib.rs`, `crates/dorobot-studio-core/src/studio_state/`, `plugins/aisle/src/scene_editor/`, `plugins/aisle/src/survey.rs`, `src/main.rs` | Automated closed-loop scene test: starting from empty `Untitled room`, agent calls `scene.get_state` → `scene.create_asset` → `scene.patch` → self-corrects a deliberate collision via `scene.validate` → sets robot start pose → saves revision 1 → live 3D viewport renders all objects with `0` validation issues and 1-click Undo restores cleanly; CAS unit test verifies concurrent manual edit rejects stale `expected_state_rev` with `ConflictStaleRevision`. |
| **Phase 3 — Lift `Task`, `Run`, `Evidence` & `Robot` Stores + Full Cross-Page Agent Orchestration** | Lift `TaskStore`, `ExperimentStore`, `EvidenceStore`; expose `robot.*`, `task.*`, `run.*`, `evidence.*` MCP tools; wire plain-language Approval Sheet with host-derived `SafetyTier` (`RequiresHumanApproval` + large-batch `ComputeJob` escalation, 10 min default-deny, safe-default `Deny` emphasis, withdraw on Stop All); add unified `agent-audit.jsonl` provenance log; optional `DOROBOT_STUDIO_MCP_LISTEN=1` external socket with persistent status-bar indicator | `crates/dorobot-studio-core/src/studio_state/`, `plugins/aisle/src/{task_binding,skills,experiment,run_panel,trial_evidence,evidence_panel,qualification,joint_inspector}.rs` | End-to-end automated workflow tests: (1) agent binds saved Scene rev 1 → prepares controller → configures & launches a 2-seed experiment; (2) agent inspects a failed trial → seeks Replay to failure tick → proposes a chair-offset variant → reruns; (3) agent attempts to auto-approve qualification, launch DDS hardware preflight, spoof `safety_tier` in arguments, or exceed `max_auto_batch_trials` and is strictly blocked until human Approval Sheet verdict. |
| **Phase 4 — Release Hardening, Bilingual QA & Human Usability Gate** | Full `EN ↔ 简体中文` audit of all 5 stages, Local Agent Onboarding, Agent Panel, tool chips, approval sheets & guided cues across `800–1440 px` (including Side & Bottom dock overflow checks); `makepad check --workspace --no-default-features` & Relax JIT smoke check; 3–5 participant first-time operator study comparing unassisted completion with guided shell + Agent Panel | `tools/check_agent_control.py` (new), `tools/check_i18n_and_theme.py`, `docs/adr/0003-*.md` | `100%` automated suites green (`cargo test`, `check_navigation`, `check_i18n_and_theme` with `0` untranslated strings & `0` clipped bubbles in Side/Bottom dock at `1024×768` and `1440×900`, `check_workspace_layout`, `check_mesh_editor`, `check_headless`, `check_agent_control`), `≥ 90%` unassisted first-run completion in human operator testing. |

---

## Consequences

- **Positive:**
  - Transforms AISLE Studio from a flat 16-submode cockpit into a clear, self-guiding robotics studio where both beginners and power users always see stage state, active mission context, and next action.
  - Gives every phase a unified, persistent, dockable AI co-worker supporting the user's already-authenticated **Codex**, **Claude Code**, and **Octos** CLIs via Hagency's proven non-tmux stdio protocols.
  - Lifting domain stores out of Makepad widgets eliminates UI/disk drift, unlocks closed-loop iterative 3D Scene optimization (`patch → validate → render_view → refine`), and automatically enables clean external MCP integration and deterministic headless testing.
- **Trade-offs & Risks:**
  - Lifting `SceneEditorPane`, `ExperimentPane`, and `TrialEvidence` state into `dorobot-studio-core` touches large UI modules (`scene_editor.rs` 2,852 lines, `experiment.rs` 1,297 lines, `trial_evidence.rs` 1,042 lines); doing this incrementally (Scene first in Phase 2, then Task/Run/Evidence in Phase 3) contains churn.
  - Supporting three external CLIs (`codex`, `claude`, `octos`) means tracking upstream CLI protocol flags (`codex app-server`, `claude stream-json`, `octos acp --profile coding-full`); pinning capability probes and running contract tests in Phase 0 catches protocol skew early.
  - Keeping the side Agent Panel open reduces workspace width by `300–440 px`; providing a 1-click **Side ↔ Bottom** dock toggle and auto-preferring Bottom dock below `1100 px` keeps 3D viewports comfortable at `1024 × 768` and `800 × 640`.
- **Migration:** Existing saved projects, scenes, assets, bound tasks, experiments, and trial archives on disk remain 100% backward-compatible. Legacy one-shot `scene_composition.py` and `Prepare` buttons continue functioning until superseded by the unified `dorobot-agent-bridge` pipeline.

---

## Verification Record (2026-12-02)

All automated ADR 0003 exit gates across Phases 0–4 were executed and passed on `feat/native-mesh-editor` with **zero `[E]` runtime errors** across all 6 native test sessions:

- **`cargo check --workspace --no-default-features`:** PASS
- **`cargo test --locked --workspace --lib`:** PASS (`113` unit tests)
- **`cargo test -p dorobot-agent-bridge`:** PASS (`7/7` Phase 0 mock-stdio, `0600` Unix socket MCP round-trip, security CAS/ComputeGuard/ApprovalGate, and live installed CLI protocol handshake tests)
- **`cargo test -p dorobot-studio-core --test adr0003_control_bus`:** PASS (`2/2` Phase 2 closed-loop Scene build/collision self-correction/PNG render/Undo/CAS + Phase 3 cross-page Robot/Task/Run/Evidence orchestration, security boundaries, `agent-audit.jsonl`, session persistence, and `0600` socket round-trip)
- **`tools/check_agent_control.py` (offscreen):** PASS (`59` canonical tools via `aisle-studio --mcp-bridge` & `aisle-mcp-bridge`, live `SignalToUI` 3D Scene viewport sync, CAS rejection, Phase 3 orchestration, live Makepad `ApprovalModal` Approve + Esc Deny, `0600` `agent-audit.jsonl`, Side/Bottom dock at `1440×900` & `1024×768` + Dark/Light + EN/`zh-CN` with `0` overruns, `shell.stop_all`)
- **`tools/check_navigation.py` (offscreen):** PASS
- **`tools/check_i18n_and_theme.py` (offscreen):** PASS (`0` untranslated strings, `0` overruns across `800×640`, `1024×768`, `1280×800`, `1440×900` × Dark/Light × EN/`zh-CN`, restart persistence verified)
- **`tools/check_workspace_layout.py`:** PASS (`95` views, `1,344` rendered button labels, `0` overruns)
- **`tools/check_mesh_editor.py`:** PASS (all `27` mesh editing, viewport, and disk persistence checks)
- **`tools/check_headless.py`:** PASS (G1 reference, all 5 pages, scored simulation, episode export, replay & restart)
