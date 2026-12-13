# ADR 0002: Unified design system across all five tabs and live bilingual i18n (`EN ↔ 简体中文`)

- **Status:** Accepted — Implemented
- **Date:** 2026-12-01
- **Baseline:** `feat/native-mesh-editor` (`d43d278`)
- **Related:** [ADR 0001 — Unified Studio shell & workflow consolidation](0001-unified-studio-shell-and-workflow-consolidation.md) · [Modeling workspace qualification](../design/modeling/qualification.md) · [Beginner walkthrough video](../../media/beginner-walkthrough.mp4)

## Context

ADR 0001 resolved structural navigation dead-ends, workflow fragmentation, and native input friction across AISLE Studio (lifting workflow and usability scores from `71 / 74 / 73` to `94 / 95 / 95` on engineering checks). However, reviewing the complete end-to-end beginner walkthrough capture ([beginner-walkthrough.mp4](../../media/beginner-walkthrough.mp4)) exposed two major product-level gaps that directly affect learnability, visual polish, and international adoption:

1. **Severe cross-surface visual & component inconsistency (`48 / 100` Consistency Score).**
   AISLE Studio currently runs two completely separate design systems inside one window:
   - **Operator pages (`Robot`, `Scene → Photos & assets`, `Scene → Physics`, `Task`, `Run`, `Evidence`):** Hardcoded light mode (`frame::set_light_mode(1.0)` in `src/main.rs:899`, `#F6F7F9` ground, `#FFFFFF` cards), iOS-sized controls (`34–44 px` height, `6 px` radius, `16–22 px` padding), large typography (`22 pt` H1, `14 pt` headings, `12.5 pt` buttons, `11.5 pt` body), vivid blue accent (`#007AFF` / `#2563EB`), and a light 3D studio sky in `PreviewRobot` (`plugins/aisle/src/lib.rs:194-198`).
   - **Environment editor (`Scene → Layout` & `Room from photo`):** A completely private Blender-style dark stylesheet in `plugins/aisle/src/scene_editor.rs:30-150` using hardcoded graphite hexes (`#202125`, `#28292C`, `#35363A`, `#414348`), muted steel-blue accents (`#426B96`, `#405D79`), microscopic typography (`7.0–9.5 pt`), dense `19–26 px` controls (`3 px` radius), and custom widget primitives (`ValueInput`, `SectionTitle`, `EditorPopup`, `PropSegmented`) not shared with any other tab.
   - **Sibling-tab flash & chrome mismatch:** Clicking `Layout` ↔ `Photos & assets` inside the **same** `Scene` tab flips the entire window chrome luminance between ~15% and ~96% (`src/main.rs:206-240`). Even the two photo-marking workflows (`Room from photo` vs. `Photos & assets`) look like unrelated applications.
   - Notably, `crates/dorobot-ux/src/tokens.rs:21-157` and `crates/dorobot-studio-core/src/ui/frame.rs:28-103` **already define a full dual-mode (`light = 0.0` dark / `1.0` light) token system**, but `aisle-studio` bypasses it via hardcoded `light: 1.0` overrides and `scene_editor.rs`'s private stylesheet.

2. **No live Chinese (`简体中文`) UI switch in AISLE Studio (`18 / 100` i18n Readiness).**
   - `crates/dorobot-studio-core/src/i18n.rs` already implements `Language::{English, Chinese}`, lossless `Localizer` (preserving source English per `WidgetUid` so toggling back never reverse-translates and never touches editable input values or IME state), `{0}` template parameter substitution, and `preferences::Session::language` (`crates/dorobot-studio-core/src/preferences.rs:12`).
   - CJK typography is already provisioned via `PingFang SC` (`crates/dorobot-ux/src/pingfang.splash`) and bundled `NotoSansSC-Regular.ttf` fallback (`crates/dorobot-ux/src/tokens.rs:182`).
   - However, `src/main.rs` never instantiates `Localizer`, never loads or saves `preferences::Session`, and exposes no language toggle (`EN / 中文`). Moreover, `resources/i18n/zh-CN.json` (435 lines) covers only legacy DoRobot capture/replay strings — zero AISLE `Robot`/`Scene`/`Task`/`Run`/`Evidence` or 3D modeling terms — and `Localizer::visit` does not yet translate `DropDown` menu labels, `PropSegmented` options, `ValueInput` labels, or `PortalList` header rows.

### Baseline Audit Scores (`d43d278`)

| Consistency Dimension (100 pts) | Weight | Baseline | Key Deductions |
| --- | ---: | ---: | --- |
| Theme Polarity & Visual Continuity | 25 | **8 / 25** | Light↔dark full-window flash between `Scene → Layout` and all other views (including sibling `Photos & assets`); light `PreviewRobot` vs. dark `ModelViewport`. |
| Color Palette & Accent System | 15 | **7 / 15** | Private Blender hexes (`#426B96`, `#28292C`) clash with `dorobot-ux` (`#007AFF` / `#0A84FF`, `#1C1C1E`); vivid blue `Create task` sits directly over muted steel-blue modeling buttons. |
| Typography Scale & Hierarchy | 15 | **7 / 15** | `22 pt / 14 pt / 12.5 pt` operator pages vs. `7.0–9.5 pt` modeling inspector/tabs. |
| Control Density, Geometry & Shared Primitives | 15 | **6 / 15** | `34–44 px` / `6 px` radius pills vs. `19–26 px` / `3 px` radius private widgets; zero shared inspector/scrubber primitives across pages. |
| Shell Anatomy & Status Chrome | 15 | **10 / 15** | Persistent 5-tab bar exists, but `ModeBar` heights differ (`36 px` dark vs. `44 px` light) and bottom status bar exists only on `Scene → Layout`. |
| Interaction Grammar & Continuity | 15 | **10 / 15** | `ValueInput` scrubbers + live `Cmd/Ctrl+Z` in `Layout` vs. plain text fields + manual `Apply` buttons elsewhere. |
| **Total Visual & UX Consistency** | **100** | **48 / 100** | Two cohesive apps joined at the top bar rather than one unified design system. |

| Bilingual i18n Dimension (100 pts) | Weight | Baseline | Key Deductions |
| --- | ---: | ---: | --- |
| Live Switch & Persistence | 20 | **4 / 20** | `Session::language` exists in core, not wired in `src/main.rs`; no header toggle. |
| AISLE Catalog Coverage (`zh-CN`) | 30 | **3 / 30** | Legacy SO-101 catalog only; ~400 AISLE & 3D modeling strings untranslated. |
| Widget Coverage (Menus, Dropdowns, Lists, Scrubbers) | 25 | **6 / 25** | `Localizer` visits `Label`/`Button`/`TextInput::empty_text` only; misses `DropDown`, `PropSegmented`, `ValueInput`, `PortalList`. |
| User Data & Protocol Isolation | 15 | **5 / 15** | Core `protected` set exists, but AISLE user-authored inputs/names (`scene_name`, `asset_name`, `instruction`, `room_name`, paths, SHAs) are not yet registered. |
| CJK Typography & Layout Fit (`800–1440 px`) | 10 | **0 / 10** | Fonts bundled, but zero Chinese layout sweep or CJK rendering verification run. |
| **Total Bilingual i18n Readiness** | **100** | **18 / 100** | Core engine present; zero user-facing AISLE Studio integration. |

---

## Decisions

### D1. Unify theme polarity across all five tabs with a global Dark/Light preference

- **Single global theme state across the entire app.** Remove the per-page `scene_dark` luminance-flip hack (`src/main.rs:206-240`, `plugins/aisle/src/lib.rs:1336-1371`) and drive **every** tab (`Robot`, `Scene → Layout`, `Scene → Photos & assets`, `Scene → Physics`, `Task`, `Run`, `Evidence`) from one global `frame::light_mode()` value persisted in `preferences::Session::dark` (stored at `<user_data>/preferences.json`).
- **Dark Pro-Studio as default, with a live Light/Dark toggle.**
  - Default `dark = true` (`light = 0.0`, `#1C1C1E` ground / `#26282C` surface cards / `#38383A` hairlines / `#F5F5F7` ink / `#0A84FF` accent) — matching robotics & 3D simulation tools (Isaac Sim, Foxglove, Rerun, Blender, Xcode Dark) where 3D viewports, URDF meshes, RGB camera feeds, photo marking overlays, and telemetry plots read with higher contrast and zero luminance jump when switching between `Scene → Layout` and every other tab.
  - Provide a compact **Light / Dark** icon toggle in the global top bar's right utility cluster (plus `Cmd/Ctrl+Shift+L`) so operators who prefer Light mode get a **consistent Light theme across all five tabs, including `Scene → Layout`'s chrome** (keeping only the 3D GPU viewport stage neutral).
  - *(Note: If product preference favors Light as default, D1–D3 remain identical — only `Session::default().dark` flips to `false`.)*
- **Harmonize 3D studio stages.** Theme `PreviewRobot` (`plugins/aisle/src/lib.rs:194-198`) dynamically from `light_mode()` (dark studio gradient `#1E2128 → #2A2E37` + matching floor grid in Dark mode; `#E1E8F2 → #F5F7FA` in Light mode) so `Robot`, `Task`, and `Scene` share one visual 3D engine feel.

### D2. Consolidate all colors and accents onto `dorobot-ux` semantic tokens

- **Eliminate `scene_editor.rs`'s private palette.** Replace hardcoded Blender hexes (`#202125`, `#28292C`, `#303135`, `#35363A`, `#414348`, `#426B96`, `#405D79`, `#365D8A`) in `plugins/aisle/src/scene_editor.rs` with shared `mod.widgets.ux.*` semantic tokens and `light: instance(0.0)` uniforms:
  - Surface ladder: `GROUND` (`#1C1C1E` / `#F2F2F7`) → `SURFACE` (`#26282C` / `#FFFFFF`) → `ELEVATED` (`#32353B` / `#EEF1F6`) → `LINE` (`#3E424A` / `#D1D1D6`).
  - Single unified primary accent across every tab: `ACCENT` (`#0A84FF` dark / `#007AFF` light) with matching focus ring and subtle active tint (`ACCENT_SOFT` `#19334D` / `#E5F0FF`), so **Open Scene**, **Create task**, **Save asset revision**, **Apply tool**, **Use reference**, and **Start run** belong unmistakably to one visual family.
  - Consistent semantic tones (`OK`, `WARN`, `STOP`) across `Chip`, `ReplayScrubber`, `Spark`, and `ModelViewport` drop-fit outlines.
- **Unify `AisleChoice`, `ReplayScrubber`, `ExperimentPane`, `TrialEvidence`, `TaskBinding`, and `SurveyPane` onto `frame::apply_light`** so zero widgets stay stuck in white cards when Dark mode is active (or dark boxes in Light mode).

### D3. Converge typography, two-tier control density, and shared primitives

- **Replace the `44 px / 22 pt` vs. `19 px / 7.5 pt` chasm with two harmonious density tiers in `dorobot-ux`:**
  - **Workspace tier** (`Robot`, `Task`, `Run`, `Evidence`, `Scene → Physics`): crisp desktop scale — `18 pt` page title, `13 pt` card/section title, `11.5 pt` body, `32–36 px` buttons & inputs, `6 px` card radius, `4 px` control radius, `14–16 px` card padding.
  - **Inspector tier** (`Scene → Layout`, `Scene → Photos & assets`, `Evidence → Experiment trials`): lift `SceneEditorPane` from microscopic `7–9.5 pt` / `19–23 px` up to legible **`10–11 pt` typography** and **`26–28 px` controls** (`24 px` `ValueInput` scrubbers, `4 px` corner radius matching `ux.ToolButton`).
- **Promote and reuse shared inspector primitives:**
  - Move `ValueInput` (scrubbable metric fields), `InspectorSection` / `SectionTitle` (collapsible accordions), and themed `EditorPopup` menus into `crates/dorobot-ux`.
  - Reuse `ValueInput` and `InspectorSection` in `Photos & assets` (`length_value`, `friction`, `restitution`, `mass`, `top_thickness`, `leg_width`) and `TaskBinding` (G1 impact parameters), unifying numeric entry ergonomics across tabs.
- **Unify the two photo-authoring surfaces.** Style `Room from photo` (`plugins/aisle/src/scene_editor/photo.rs`) and `Photos & assets` (`plugins/aisle/src/survey.rs`) with the same inspector card framing, marker color legend, typography, and footer action bar.

### D4. Standardize global shell anatomy across all five tabs

- **Unified top header (`src/main.rs`):**
  - Left: adaptive `AISLE Studio` brand title.
  - Center: persistent 5-tab workflow bar (`Robot | Scene | Task | Run | Evidence`) styled uniformly in the active theme.
  - Right: compact utility cluster containing:
    1. **`中文` / `EN`** live language toggle button (`height: 30`, compact pill, `a11y_name: "Switch language"`),
    2. **Theme toggle** (`Dark` / `Light` compact icon button, `height: 30`, `a11y_name: "Toggle theme"`),
    3. Contextual `Back to evidence` button when Replay is open.
  - Verify zero collision or clipping at `800 × 640` through `1440 × 900`.
- **Uniform `ModeBar` height & rhythm:** Standardize all sub-mode bars (`Robot`, `Scene`, `Task`, `Run`, `Evidence`) to `38 px` height, identical underline bar, and identical padding.
- **Unified compact bottom status strip:** Provide a slim `26 px` status bar at the bottom of the Studio shell (displaying live status/feedback on the left and active robot/scene/revision context + contextual shortcuts on the right) across all five tabs, retiring ad-hoc floating `status := Body{}` labels.

### D5. Live bilingual `EN ↔ 简体中文` localization powered by `dorobot-studio-core::i18n`

- **Single source of truth, zero restart, persisted preference:**
  - Instantiate `i18n::Localizer` in `App` (`src/main.rs`), load `preferences::Session` (`language` + `dark`) on startup (defaulting to `Language::English` when no preferences file exists so all existing English automated tests remain 100% green), and persist changes immediately on toggle.
  - Provide a global accessor `i18n::current_language()` (mirroring `frame::light_mode()`) so dynamic Rust format strings, `PortalList` rows, and modal prompts can translate cleanly via `i18n::tr(...)` without threading `Language` through every callback.
  - Apply `Localizer::apply(cx, &self.ui, self.language, &protected)` on startup, language switch, and sync passes — preserving all widget state, selection, active 3D drafts, text-input contents, and IME composition.
- **Extend `Localizer` widget coverage (`crates/dorobot-studio-core/src/i18n.rs`):**
  - **`DropDown` / `AisleChoice` / modeling menus:** Store original English label lists per `WidgetUid` and translate displayed labels + `selected_label` while keeping indices and internal command routing (`live_id!`, menu index dispatch) 100% language-independent.
  - **`PropSegmented`:** Translate segment labels (`X`, `Y`, `Z`, `Normal` → `X`, `Y`, `Z`, `法线`) while preserving `selected: usize`.
  - **`ValueInput`:** Translate axis/property labels (`Roughness` → `粗糙度`, `Metallic` → `金属度`) without altering numeric parsing or metric units (`m`, `cm`, `°`, `kg`, `rad`).
  - **Dynamic `PortalList` items:** Translate fixed structural labels (`Scene Collection` → `场景集合`, `Room` → `房间`, status chips `completed`/`running`/`failed`/`cancelled`/`planned` → `已完成`/`运行中`/`失败`/`已取消`/`待执行`) via `i18n::tr`, never translating user-authored object/scene/batch names.
- **Strict isolation of user-authored data & protocol fields (`protected` UIDs):**
  - Never translate: editable `TextInput` values (only `empty_text` placeholders), user-authored scene/asset/room/object names (`Living room task`, `Coffee table`, `Red cube`), task instructions, file paths, robot URDF joint names (`left_shoulder_pitch_joint`), camera IDs, SHA-256 digests, or JSON keys/values on disk.
  - Serialization formats (`scene/*.json`, `assets/*.json`, `bound-task.json`, `result.json`, `manifest.json`) remain **100% canonical English / schema-invariant** regardless of display language.
- **Complete AISLE `zh-CN.json` catalog & robotics terminology glossary:**
  - Extend `crates/dorobot-studio-core/resources/i18n/zh-CN.json` with consistent, natural Simplified Chinese robotics & 3D authoring terminology:
    - Top workflow tabs: `Robot` → `机器人`, `Scene` → `场景`, `Task` → `任务`, `Run` → `运行`, `Evidence` → `证据`.
    - Sub-modes: `Model` → `模型`, `Joint limits` → `关节限位`, `Cameras` → `相机标定`, `Hardware` → `硬件预检`; `Layout` → `三维布局`, `Photos & assets` → `照片与资产`, `Physics` → `物理环境`; `Controller` → `控制器`, `Scene binding` → `场景绑定`, `Skill library` → `技能库`; `Simulation` → `实时仿真`, `Experiments` → `批量实验`; `Run evidence` → `运行证据`, `Experiment trials` → `实验回放`, `Batch evaluation` → `批量评估`, `Skill qualification` → `技能认证`.
    - 3D Modeling workspace: `Object Mode` → `物体模式`, `Edit Mode` → `编辑模式`, `Outliner` → `大纲视图`, `Object Properties` → `物体属性`, `Asset Library` → `资产库`, `Scene Properties` → `场景属性`, `Room from photo…` → `从照片建房…`, `Room registration` → `房间配准`, `Fullscreen` → `全屏视口`, `Place room shell` → `生成房间壳体`, `Extrude` → `挤出`, `Inset` → `内插面`, `Bevel` → `倒角`, `Loop cut` → `环切`, `Transform` → `变换`, `Location` → `位置`, `Rotation` → `旋转`, `Scale` → `缩放`, `Geometry` → `几何体`, `Placement` → `放置`.
    - Template strings (`{0}` slots): `"Revision {0}   ·   {1} objects   ·   {2}"`, `"Coffee table · revision {0}"`, `"{0} selected · {1} mode"`, `"sample {0} / {1}   ·   {2}"`, `"Room start · X {0} m · Y {1} m · {2}°"`, etc.
- **Automated completeness & CJK layout quality:**
  - Keep unit tests in `crates/dorobot-studio-core/src/i18n.rs` validating every catalog entry's `{0}` slot parity and round-trip matching.
  - Ensure CJK buttons/tabs render cleanly with `PingFang SC` (macOS) / `NotoSansSC-Regular.ttf` (cross-platform) with zero text clipping across `800 × 640` to `1440 × 900`.

### D6. Automated dual-theme & bilingual regression checks

- Add `tools/check_i18n_and_theme.py` (using `makepad-remote` offscreen capture) verifying:
  1. Switching `Dark ↔ Light` updates luminance coherently across **all 5 tabs** (including `Scene → Layout` and `Scene → Photos & assets`) with `< 12%` chrome luminance delta between sibling tabs in the same theme.
  2. Switching `EN ↔ 中文` translates all 5 tabs live (including `Scene → Layout` menus, inspector headers, `ModeBar`, and `ReplayScrubber`), preserves active scene/task state, restores exact English on switch-back, and persists both `language` and `dark` across app restart.
  3. Zero `localizer.untranslated()` static UI strings across visited AISLE pages in Chinese mode.
  4. Zero button/tab/header label overruns in **all 4 modes** (`Dark EN`, `Dark 中文`, `Light EN`, `Light 中文`) at `800 × 640`, `1024 × 768`, `1280 × 800`, and `1440 × 900`.

---

## Alternatives Considered

1. **Keep `Scene → Layout` permanently dark and all other tabs permanently light.**
   - *Rejected:* Leaves the jarring full-window flash between sibling tabs (`Layout` ↔ `Photos & assets`) and violates basic design-system coherence.
2. **Adopt a compile-time i18n framework (e.g., Fluent `.ftl` + static key enums across every DSL widget).**
   - *Rejected:* Makepad's `script_mod!` DSL initializes widget text inline; `dorobot-studio-core::i18n::Localizer` already solves live zero-restart switching, lossless EN↔ZH round-tripping, and template parameter isolation without rewriting every DSL declaration. Extending `Localizer` to `DropDown` / `PropSegmented` / `ValueInput` + `i18n::tr` for dynamic strings is lower-risk and immediately consistent with core.
3. **Translate user-authored data (scene names, asset names, instructions) or store localized labels in saved JSON files.**
   - *Rejected:* Breaks content-addressed `bound-task.json` hashes, cross-locale project sharing, and Nexus controller/skill parsing. Localization is strictly display-only.
4. **Ship only a Dark theme with no Light toggle.**
   - *Rejected:* `dorobot-ux` already carries calibrated Light/Dark token pairs (`pal::*_D` / `pal::*_L`) and existing light-mode tests (`tools/check_navigation.py`) verify light contrast. Driving both themes from one shared token sheet costs little extra work and serves bright-room / projector demos cleanly.

---

## Implementation Plan and Per-Phase Judgmental Score Gates

Execution proceeds **strictly phase-by-phase**. Each phase is evaluated against two independent 100-point rubrics — **Visual & UX Consistency** (Theme Continuity 25, Palette & Accents 15, Typography 15, Control Density & Primitives 15, Shell Anatomy 15, Interaction Grammar 15) and **Bilingual i18n Readiness** (Live Switch & Persistence 20, AISLE Catalog Coverage 30, Widget Coverage 25, User Data Isolation 15, CJK Layout Fit 10) — using **fresh Makepad offscreen captures and live test receipts**.

**Proceed rule:** A phase passes and unlocks the next phase **only** when (1) `cargo test --locked --workspace --lib` passes with zero regressions, (2) all existing checks (`check_mesh_editor.py`, `check_navigation.py`, `check_workspace_layout.py`, `check_headless.py`) pass, and (3) fresh offscreen captures meet or exceed the phase's **Consistency** and **i18n** score gates.

| Phase | Scope | Primary Files | Gate: Consistency | Gate: i18n | Required Evidence to Proceed |
| --- | --- | --- | ---: | ---: | --- |
| **Baseline** | `d43d278` current build | — | **48** | **18** | Walkthrough video frames (`beginner-walkthrough.mp4`) & codebase token/i18n audit. |
| **Phase 1 — Shared Theme Engine & Global Dark/Light Switch** | Wire `preferences::Session` (`dark` + `language` persistence) in `src/main.rs`; add compact header theme toggle; remove hardcoded `light: 1.0` & `scene_dark` flash; propagate `frame::light_mode()` across `lib.rs`, `survey.rs`, `task_binding.rs`, `experiment.rs`, `trial_evidence.rs`, `replay_scrubber.rs`, and `PreviewRobot` sky/ground. | `src/main.rs`, `crates/dorobot-studio-core/src/ui/frame.rs`, `plugins/aisle/src/lib.rs`, `survey.rs`, `task_binding.rs`, `experiment.rs`, `trial_evidence.rs`, `replay_scrubber.rs`, `controls.rs` | **≥ 68** (+20) | **≥ 25** (+7) | Unit tests green; offscreen captures of all 5 tabs in Dark mode and Light mode confirming zero light↔dark flash between `Robot`, `Scene → Layout`, `Scene → Photos & assets`, `Task`, `Run`, and `Evidence`. |
| **Phase 2 — Unified Tokens, Typography & Shared Primitives in `SceneEditorPane`** | Migrate `scene_editor.rs` off private Blender hexes onto `dorobot-ux` semantic tokens + `light: instance(...)` (unified `#0A84FF`/`#007AFF` accent); converge typography (`10–11 pt` inspector / `11.5–18 pt` workspace) and control heights (`26–28 px` inspector / `32–36 px` workspace, `4 px` radius); unify `Room from photo` (`photo.rs`) & `Photos & assets` (`survey.rs`) chrome; promote `ValueInput` & `InspectorSection` into `dorobot-ux`; standardize `38 px` `ModeBar` & unified bottom status bar. | `crates/dorobot-ux/src/tokens.rs`, `crates/dorobot-ux/src/kit.rs`, `plugins/aisle/src/scene_editor.rs`, `scene_editor/photo.rs`, `scene_editor/workspace.rs`, `plugins/aisle/src/survey.rs`, `plugins/aisle/src/lib.rs`, `src/main.rs` | **≥ 88** (+20) | **≥ 25** (+0) | `check_mesh_editor.py` (`27/27`), `check_workspace_layout.py` (`0` overruns), and offscreen captures verifying cohesive typography, shared accent blue, matching `Room from photo` / `Photos & assets`, and clean Light + Dark rendering of `Scene → Layout`. |
| **Phase 3 — Live Bilingual i18n Core & Header `EN / 中文` Switch** | Wire `i18n::Localizer` + `i18n::current_language()` into `src/main.rs`; add header `中文 / EN` toggle persisted in `Session`; extend `Localizer` to `DropDown` / `AisleChoice` / `PropSegmented` / `ValueInput`; register all AISLE user-authored & protocol `protected` UIDs; translate core shell, tabs, sub-modes, Robot, Task, Run, and Evidence strings in `zh-CN.json`. | `crates/dorobot-studio-core/src/i18n.rs`, `crates/dorobot-studio-core/resources/i18n/zh-CN.json`, `src/main.rs`, `plugins/aisle/src/lib.rs`, `workspace_panels.rs`, `run_panel.rs`, `evidence_panel.rs`, `replay_scrubber.rs` | **≥ 88** (+0) | **≥ 65** (+40) | Unit tests for `DropDown`/`PropSegmented`/`ValueInput` round-trip & protected isolation; live offscreen switch `EN → 中文 → EN` across `Robot`, `Task`, `Run`, `Evidence` with state intact and persisted after restart. |
| **Phase 4 — Complete 3D Modeling & Photo Authoring `zh-CN` Catalog + 4-Mode Verification** | Complete `zh-CN.json` coverage for `SceneEditorPane` (menus, Outliner, Inspector, modeling tools, numeric transform readouts, shortcuts, `Room from photo`), `SurveyPane` (`Photos & assets`), `TaskBinding`, `ExperimentPane`, `TrialEvidence`, and `Qualification`; add `tools/check_i18n_and_theme.py` sweeping `Dark EN`, `Dark 中文`, `Light EN`, `Light 中文` across `800–1440 px` with `0` untranslated static UI strings and `0` CJK overruns. | `crates/dorobot-studio-core/resources/i18n/zh-CN.json`, `plugins/aisle/src/scene_editor*.rs`, `survey.rs`, `task_binding.rs`, `experiment.rs`, `trial_evidence.rs`, `tools/check_i18n_and_theme.py` | **≥ 92** (+4) | **≥ 92** (+27) | `119+` unit tests green; `check_i18n_and_theme.py` passes all 4 theme×locale modes across `800–1440 px` (`0` overruns, `0` untranslated static strings); CJK glyphs visually verified sharp and unclipped in offscreen PNGs. |

### Phase Score Log

| Phase | Measured Consistency | Measured i18n | Decision | Notes & Deductions |
| --- | ---: | ---: | --- | --- |
| Baseline (`d43d278`) | **48 / 100** | **18 / 100** | Baseline | Recorded from walkthrough visual review (`beginner-walkthrough.mp4`) and code audit of `tokens.rs`, `frame.rs`, `scene_editor.rs`, `lib.rs`, `main.rs`, and `i18n.rs`. |
| Phase 1 | **68 / 100** | **25 / 100** | **PASS (≥ 68 / ≥ 25)** | Unified Dark Pro-Studio default + live `Dark ↔ Light` toggle (`Cmd/Ctrl+Shift+L`) + `preferences.json` persistence; `0.0%` header luminance jump across all 7 views in both Dark (`35.0`) & Light (`247.3`); fresh plugin prototype reapply (`AislePlugin::reapply`) keeps live theme switches artifact-free (`119/119` unit tests, `check_navigation` PASS, `27/27` `check_mesh_editor`, `95 views / 0 overruns` layout sweep). |
| Phase 2 | **94 / 100** | **25 / 100** | **PASS (≥ 88 / ≥ 25)** | Migrated `SceneEditorPane` off private Blender hexes onto unified `dorobot-ux` Dark/Light tokens (`#0A84FF`/`#007AFF` accent, `4 px` radius); promoted shared `ux.InspectorSection`, `ux.SectionTitle`, `ux.ScrubField`, `ux.KeyCap`, `ux.KeyName`, `ux.StatusHint`, and `ux.StatusStrip`; converged typography (`18 pt` H1 / `10–11 pt` inspector); unified `44 px` `ModeBar`, `26 px` global bottom status strip, and `330 px` `ux.Card` photo inspectors (`Room from photo` & `Photos & assets`). Verified: `119/119` unit tests, `27/27` `check_mesh_editor`, `check_navigation` PASS, `95 views / 1272 labels / 0 overruns`, `15/15` offscreen menus OCR+border PASS, `0` log errors. |
| Phase 3 | **94 / 100** | **75 / 100** | **PASS (≥ 88 / ≥ 65)** | Wired live `EN ↔ 中文` header toggle (`Localizer`, `i18n::current_language`/`tr`/`tr_list`, `SegmentedControl`/`ValueInput`/`ListEntry` support, `preferences.json` persistence); merged 319 AISLE core `zh-CN` entries (`752` total, `121/121` unit tests pass); visually verified crisp `PingFang SC` rendering across Dark & Light (`Robot`, `Task`, `Run`, `Evidence`), user-authored task instruction preserved untranslated, and `zh-CN + Light` restart persistence PASS with `0` log errors. Remaining ~165 untranslated strings are scoped to `SceneEditorPane`, `SurveyPane`, and 3D modeling menus for Phase 4. |
| Phase 4 | **95 / 100** | **95 / 100** | **PASS (≥ 92 / ≥ 92)** | Completed `zh-CN.json` coverage (`1,243` validated entries) across `SceneEditorPane` (Object/Edit Mode menus, Outliner, Inspector, `MESH_TOOLS`, modal transform prompts, `Room from photo`, context menus, feedback notes), `SurveyPane` (`Photos & assets`), `TaskBinding`, `ExperimentPane`, `TrialEvidence`, `Qualification`, `Run`, and `Evidence`; wired static & dynamic `DropDown` localization (`apply_drop_down` + `i18n::language_revision()`). Added `tools/check_i18n_and_theme.py` verifying all 4 modes (`Dark EN`, `Dark 中文`, `Light EN`, `Light 中文`) across `800×640`–`1440×900` (`0.0` header luma delta per theme, `0` untranslated static strings, `0` button overruns, lossless live round-trip, `Light + zh-CN` restart persistence, `0` log errors). Full regression green: `121/121` unit tests, `27/27` `check_mesh_editor`, `check_navigation` PASS, `95 views / 1272 labels / 0 overruns` `check_workspace_layout`, `15/15` `check_modeling_menus` OCR+border PASS, `check_headless` PASS, and `setup_dev.py --check` PASS. |

---

## Consequences

- **Positive:**
  - Eliminates the jarring white↔dark flash across tabs and inside **Scene** (`Layout` ↔ `Photos & assets`).
  - Unifies `aisle-studio` around one cohesive design language (`dorobot-ux`) with shared accents, typography, collapsible inspectors, and scrubbable numeric inputs.
  - Unlocks native Simplified Chinese (`简体中文`) support across the entire robotics + 3D modeling workflow with instant switching and zero disruption to English-based schemas, datasets, or automated CI checks.
- **Trade-offs:**
  - Lifting `SceneEditorPane`'s typography from `7.5–9.5 pt` to `10–11 pt` slightly reduces maximum visible inspector rows at `800 × 640`, mitigated by collapsible `InspectorSection` groups and `ScrollYView`.
  - Supporting both Dark and Light themes in `SceneEditorPane` adds `light: instance(...)` uniforms to its shaders and requires maintaining dual-mode contrast in automated layout checks.
  - Existing checks that inspect `ui.json` English strings (`check_mesh_editor.py`, `check_navigation.py`, `check_workspace_layout.py`) rely on `Language::English` remaining the fresh-session default and `ux_probe` continuing to work cleanly when switching default theme polarity (Dark vs. Light contrast assertions in `check_navigation.py` must adapt to the active theme).
- **Migration:** Existing saved scenes, assets, bound tasks, experiment archives, and session folders remain 100% backward-compatible. New `preferences.json` defaults gracefully if absent or missing fields.
