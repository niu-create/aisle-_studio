//! Embeddable robot viewer widget (makepad dev script system).
//!
//! Renders the loaded URDF robot into an offscreen 3D pass (color+depth
//! textures, XrCamera orbit) and composites it into the UI — the same
//! viewport pattern as makepad's examples/cad and examples/box3d.
//!
//! Controls: drag = orbit, wheel = zoom, ←/→ = select joint,
//! ↑/↓ = move joint, A = toggle animation, R = reset pose.

use makepad_widgets::*;
use makepad_xr::scene::*;

use crate::render::draw::{
    DrawGridPlane, DrawRobotMesh, DrawRobotReflect, DrawSceneComposite, DrawShadowDepth,
};
use crate::robot::{load_any, load_robot, ForwardKinematics, Robot};

/// Mesh registry keyed by caller-chosen ids, with (geometry, local center,
/// local radius) per entry. A named type rather than the bare HashMap:
/// makepad's `Script` derive parses a restricted type grammar and rejects
/// nested generics outright.
#[derive(Default)]
pub struct ExternalMeshes(std::collections::HashMap<u64, (Geometry, [f32; 3], f32)>);

impl std::ops::Deref for ExternalMeshes {
    type Target = std::collections::HashMap<u64, (Geometry, [f32; 3], f32)>;
    fn deref(&self) -> &Self::Target {
        &self.0
    }
}

impl std::ops::DerefMut for ExternalMeshes {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.0
    }
}

/// One posed instance of a registered external mesh, in the source's Z-up
/// world — the same convention URDF and terrain use; the viewer applies its
/// own Z-up→Y-up world transform on top.
#[derive(Clone, Debug)]
pub struct ExternalItem {
    pub mesh_key: u64,
    /// Column-major 4x4.
    pub transform: [f32; 16],
    /// Per-axis scale of the mesh's local coordinates (the shader corrects
    /// normals for it), so unit primitives serve every size.
    pub scale: [f32; 3],
    pub color: [f32; 4],
    pub roughness: f32,
    pub metallic: f32,
}

script_mod! {
    use mod.prelude.widgets.*
    use mod.widgets.*
    use mod.math.*
    use mod.draw

    mod.widgets.RobotViewBase = #(RobotView::register_widget(vm))
    mod.widgets.RobotView = set_type_default() do mod.widgets.RobotViewBase{
        width: Fill
        height: Fill
        // model to show; leave empty and call `load_robot` from Rust instead
        urdf: ""
        assets: ""
        // environment — the viewer's own daylight look. LOOKS ARE THE
        // HOST'S: these defaults stay as this app authored them, and a host
        // that wants another palette (nexus-studio's menagerie look, with
        // its checker floor and mirror) sets it where it instantiates the
        // widget. A default here repaints every embedder that never asked.
        show_grid: true
        sky_horizon: #xFFFBFB
        sky_zenith: #xFAE5E7
        ground_color: #xFFFFC5
        ground2_color: #xFFFFC5
        grid_color: #x6B6A3D
        floor_reflectance: 0.0
        material_roughness: 0.42
        material_metallic: 0.10
        draw_bg: mod.draw.DrawSceneComposite{}
        draw_mesh: mod.draw.DrawRobotMesh{}
        draw_shadow: mod.draw.DrawShadowDepth{}
        draw_reflect: mod.draw.DrawRobotReflect{}
        draw_grid: mod.draw.DrawGridPlane{}
        camera: mod.widgets.XrCamera{
            fov_y: 45.0
            desktop_target: vec3(0.0, 0.15, 0.0)
            distance: 1.1
            distance_min: 0.02
            distance_max: 50.0
            wheel_zoom_step: 0.08
        }
    }
}

fn set_pass_camera(cx: &mut Cx, pass: &DrawPass, scene: &SceneState3D, pan: Vec2f) {
    // screen-space pan: translate the view output; orbit pivot is untouched
    let mut view = scene.view;
    view.v[12] += pan.x;
    // vertical pan crosses the wasm projection flip below — keep the
    // on-screen direction identical on both platforms
    if cfg!(target_arch = "wasm32") {
        view.v[13] += pan.y;
    } else {
        view.v[13] -= pan.y;
    }
    let camera_inv = view.invert();
    // WebGL samples the offscreen pass texture vertically flipped (Metal
    // does not) — negate the projection Y row on wasm so the scene reads
    // upright; the flip is about the screen centre, so framing and the
    // orbit pivot are unaffected
    let mut projection = scene.projection;
    if cfg!(target_arch = "wasm32") {
        projection.v[1] = -projection.v[1];
        projection.v[5] = -projection.v[5];
        projection.v[9] = -projection.v[9];
        projection.v[13] = -projection.v[13];
    }
    let pass_uniforms = &mut cx.passes[pass.draw_pass_id()].pass_uniforms;
    pass_uniforms.camera_projection = projection;
    pass_uniforms.camera_projection_r = projection;
    pass_uniforms.camera_view = view;
    pass_uniforms.camera_view_r = view;
    pass_uniforms.depth_projection = projection;
    pass_uniforms.depth_projection_r = projection;
    pass_uniforms.depth_view = view;
    pass_uniforms.depth_view_r = view;
    pass_uniforms.camera_inv = camera_inv;
    pass_uniforms.camera_inv_r = camera_inv;
}

/// Per-instance transforms (FK link matrices) copy directly — glam and the
/// shader's instance path agree on layout.
fn m4(m: glam::Mat4) -> Mat4f {
    Mat4f {
        v: m.to_cols_array(),
    }
}

/// The scene world transform (draw_list.view_transform) is consumed with the
/// TRANSPOSED convention relative to instance transforms — verified
/// empirically: a direct copy renders the Z-up->Y-up rotation inverted
/// (model below its own orbit target = the "orbit rail" bug), while
/// instance translations are correct. Transpose only this one.
fn m4_world(m: glam::Mat4) -> Mat4f {
    Mat4f {
        v: m.transpose().to_cols_array(),
    }
}

/// URDF robots are Z-up; the scene camera is Y-up.
fn z_up_to_y_up() -> glam::Mat4 {
    glam::Mat4::from_rotation_x(-std::f32::consts::FRAC_PI_2)
}

/// Default orbit angles. The pitch is POSITIVE (camera tilted up) so the
/// horizon sits low in the frame and the ground stays under ~30% of the view.
const DEFAULT_YAW: f32 = 0.72;
const DEFAULT_PITCH: f32 = 0.16;

/// What the widget reports back to its host. Read these with
/// `robot_view.loaded(actions)` / `.load_failed(actions)` on a `WidgetRef`,
/// or match on the action directly.
#[derive(Clone, Debug, Default, PartialEq)]
pub enum RobotViewAction {
    #[default]
    None,
    /// A model finished loading.
    Loaded { links: usize, movable_joints: usize },
    /// A model failed to load; the scene is unchanged.
    LoadFailed { path: String, error: String },
}

/// Offscreen supersampling factor for the 3D pass. 2.0 = 4 samples/pixel
/// after the composite's bilinear downsample; the cost is 4x the fragment
/// work on a pass that draws a few hundred thousand triangles, which is
/// nothing next to having a readable silhouette.
const SSAA_SCALE: f64 = 2.0;

/// Shadow map resolution. 2048 is what MuJoCo's Filament backend defaults to
/// and is ample for a box fitted to one robot.
const SHADOW_MAP_SIZE: usize = 2048;
/// Cascade count.
///
/// Two, where makepad's CSM uses three. Its cascades slice a view frustum for
/// a village-scale world, and the far rungs of that ladder earn their keep.
/// Here the scene is ONE robot, and the resolution problem has a different
/// shape: the box has to cover the caster *and* the ground its shadow falls
/// on, and those two want opposite extents. So the split runs along the
/// SHADOW rather than along view depth —
///
///   0 = the caster alone, tight, where a contact shadow is actually read
///   1 = caster + ground footprint, loose, carrying the long tail
///
/// Each is fitted by makepad's rules (sphere extent, texel-snapped origin,
/// bias derived from its own texel size); only the choice of what each one
/// covers is ours.
const CSM_N: usize = 2;

const DEFAULT_LINK_COLOR: [f32; 4] = [0.62, 0.65, 0.70, 1.0];
const SELECTED_TINT: [f32; 3] = [1.0, 0.75, 0.25];

#[derive(Script, ScriptHook, WidgetRef, WidgetRegister)]
pub struct RobotView {
    #[uid]
    uid: WidgetUid,
    #[source]
    source: ScriptObjectRef,
    #[walk]
    walk: Walk,
    #[layout]
    layout: Layout,
    #[live(true)]
    visible: bool,
    /// URDF to load on first draw. Empty = start with no model.
    #[live]
    urdf: String,
    /// Directory (or "embedded") the URDF's meshes resolve against.
    #[live]
    assets: String,
    #[live(true)]
    show_grid: bool,
    #[live(vec4(1.0, 0.985, 0.985, 1.0))]
    sky_horizon: Vec4f,
    #[live(vec4(0.98, 0.895, 0.905, 1.0))]
    sky_zenith: Vec4f,
    #[live(vec4(1.0, 1.0, 0.773, 1.0))]
    ground_color: Vec4f,
    /// second checker tone (equal to ground_color = no checker)
    #[live(vec4(1.0, 1.0, 0.773, 1.0))]
    ground2_color: Vec4f,
    #[live(vec4(0.42, 0.41, 0.24, 1.0))]
    grid_color: Vec4f,
    /// mirror-floor blend weight (0 = no reflection), flat scenes only
    #[live(0.0)]
    floor_reflectance: f32,
    /// robot-surface microfacet roughness (0.04 polished … 1 matte)
    #[live(0.42)]
    material_roughness: f32,
    /// robot-surface metalness (0 dielectric … 1 metal)
    #[live(0.10)]
    material_metallic: f32,
    #[live]
    draw_bg: DrawSceneComposite,
    #[live]
    draw_mesh: DrawRobotMesh,
    #[live]
    draw_grid: DrawGridPlane,
    #[live]
    draw_shadow: DrawShadowDepth,
    #[live]
    draw_reflect: DrawRobotReflect,
    #[live(vec4(0.051, 0.067, 0.091, 1.0))]
    clear_color: Vec4f,
    #[live]
    camera: XrCamera,
    #[new]
    pass: DrawPass,
    #[new]
    draw_list: DrawList,
    #[new]
    shadow_pass: DrawPass,
    #[new]
    shadow_list: DrawList,
    #[new]
    shadow_texture: Texture,
    #[new]
    shadow_depth_texture: Texture,
    #[rust]
    light_vp: Mat4f,
    /// Per-cascade light view-projection, WITHOUT the atlas slot transform:
    /// the receiver tests containment in each cascade's own clip box, then
    /// maps into the shared map. The pass applies the slot on top.
    #[rust]
    csm_vp: [Mat4f; CSM_N],
    /// Per-cascade depth bias in z01, derived from that cascade's texel size.
    #[rust]
    csm_bias: [f32; CSM_N],
    #[new]
    color_texture: Texture,
    #[new]
    depth_texture: Texture,
    #[rust]
    area: Area,
    #[rust(false)]
    initialized: bool,
    #[rust]
    robot: Option<Robot>,
    /// per link: index into `geometry_pool` (identical links share a slot)
    #[rust]
    geometries: Vec<Option<usize>>,
    #[rust]
    geometry_pool: Vec<Geometry>,
    #[rust]
    grid_geometry: Option<Geometry>,
    /// Static world geometry drawn under the robot (terrain), if loaded.
    #[rust]
    terrain_geometry: Option<Geometry>,
    #[rust(0usize)]
    terrain_tris: usize,
    /// Externally-fed scene: a mesh registry and a posed instance list, for
    /// callers (the mjvScene bridge) that bring whole worlds of their own.
    /// While items exist they replace the grid floor and the mirror — an
    /// external scene carries its own ground.
    #[rust]
    external_meshes: ExternalMeshes,
    #[rust]
    external_items: Vec<ExternalItem>,
    #[rust(0.05f32)]
    grid_spacing: f32,
    #[rust(2.0f32)]
    grid_extent: f32,
    #[rust(0.0f32)]
    grid_y: f32,
    #[rust(false)]
    geometries_dirty: bool,
    #[rust]
    movable: Vec<usize>,
    #[rust(0usize)]
    selected: usize,
    /// Embedders with their own transport can disable manual pose shortcuts.
    #[live(true)]
    keyboard_controls: bool,
    /// Tint inspected child links even when the joint origin is inside the mesh.
    #[live(false)]
    tint_selected_links: bool,
    #[rust(false)]
    animating: bool,
    #[rust(0.0f32)]
    anim_t: f32,
    #[rust]
    next_frame: NextFrame,
    #[rust(0usize)]
    dbg_frames: usize,
    #[rust]
    pan_last_abs: Option<DVec2>,
    #[rust(vec2(0.0, 0.0))]
    pan_offset: Vec2f,
    #[rust]
    view_rect: Rect,
    // --- draggable lamp (world azimuth / elevation of the sun) ---
    #[rust(0.85f32)]
    light_yaw: f32,
    #[rust(0.80f32)]
    light_pitch: f32,
    /// On by default: MuJoCo's directional light always shines, and with the
    /// lamp off the key runs at 35% and ground seen at grazing angles goes
    /// near-black (the headlight fades with N·V). Alt+drag still moves it.
    #[rust(true)]
    light_on: bool,
    #[rust]
    light_last_abs: Option<DVec2>,
    // camera basis of the last frame, used to drag the sun in screen space
    #[rust([1.0f32, 0.0, 0.0])]
    cam_right: [f32; 3],
    #[rust([0.0f32, 1.0, 0.0])]
    cam_up: [f32; 3],
    #[rust([0.0f32, 0.0, -1.0])]
    cam_fwd: [f32; 3],
    #[rust(0.41f32)]
    cam_tan_x: f32,
    #[rust(0.41f32)]
    cam_tan_y: f32,
    /// world size of one screen pixel per unit of distance — the grid shader
    /// needs it to keep its lines a pixel wide all the way to the horizon
    #[rust(0.001f32)]
    px_scale: f32,
    /// outcome of the last load, emitted as a widget action on the next event
    #[rust]
    last_action: RobotViewAction,
}

impl RobotView {
    fn robot_links_dbg(&self, robot: &Robot) -> usize {
        robot.links.len()
    }

    fn ensure_initialized(&mut self, cx: &mut Cx) {
        if self.initialized {
            return;
        }
        self.initialized = true;
        self.camera.orbit_yaw = DEFAULT_YAW;
        self.camera.orbit_pitch = DEFAULT_PITCH;
        self.color_texture = Texture::new_with_format(
            cx,
            TextureFormat::RenderBGRAu8 {
                size: TextureSize::Auto,
                initial: true,
            },
        );
        self.depth_texture = Texture::new_with_format(
            cx,
            TextureFormat::DepthD32 {
                size: TextureSize::Auto,
                initial: true,
            },
        );
        self.pass.set_color_texture(
            cx,
            &self.color_texture,
            DrawPassClearColor::ClearWith(vec4(0.0, 0.0, 0.0, 0.0)),
        );
        self.pass
            .set_depth_texture(cx, &self.depth_texture, DrawPassClearDepth::ClearWith(1.0));
        cx.passes[self.pass.draw_pass_id()].keep_camera_matrix = true;

        // Shadow map: a float colour target, because makepad binds DepthD32
        // as a pass attachment with no path to sample it as a texture. Fixed
        // size — it covers a box fitted to the robot, so it does not need to
        // follow the viewport.
        // RenderBGRAu8, not RenderRGBAf32: the f32 render target sampled as
        // solid black in the lit pass (unbound-texture signature), while this
        // is the exact format the composite already samples successfully.
        // Depth is packed across RGB below to recover the precision.
        self.shadow_texture = Texture::new_with_format(
            cx,
            TextureFormat::RenderBGRAu8 {
                size: TextureSize::Auto,
                initial: true,
            },
        );
        self.shadow_depth_texture = Texture::new_with_format(
            cx,
            TextureFormat::DepthD32 {
                size: TextureSize::Auto,
                initial: true,
            },
        );
        self.shadow_pass.set_color_texture(
            cx,
            &self.shadow_texture,
            // Cleared to hi=1, lo=1 (alpha 1 — see the encoder note): decodes
            // to just past the far plane, so unrendered texels never occlude.
            DrawPassClearColor::ClearWith(vec4(1.0, 1.0, 0.0, 1.0)),
        );
        self.shadow_pass.set_depth_texture(
            cx,
            &self.shadow_depth_texture,
            DrawPassClearDepth::ClearWith(1.0),
        );
        cx.passes[self.shadow_pass.draw_pass_id()].keep_camera_matrix = true;

        // No built-in model: a library widget shows whatever the host asked
        // for, either via the `urdf`/`assets` properties or `load_robot`.
        if self.robot.is_none() && !self.urdf.is_empty() {
            let (urdf, assets) = (self.urdf.clone(), self.assets.clone());
            // the outcome is published as a widget action on the next event
            let _ = self.load_robot(&urdf, &assets);
        }
    }

    /// Load (or reload) a robot from a URDF path. Geometry uploads happen
    /// lazily on the next draw. Returns the outcome so a host that calls this
    /// directly can react without waiting for the widget action.
    pub fn load_robot(&mut self, urdf_path: &str, assets_dir: &str) -> Result<(), String> {
        log!("RobotView: loading {}", urdf_path);
        self.last_action = match load_robot(urdf_path, assets_dir) {
            Ok(mut robot) => {
                ForwardKinematics::update(&mut robot);
                log!(
                    "RobotView: {} links, {} movable joints",
                    self.robot_links_dbg(&robot),
                    robot.joints.iter().filter(|j| j.is_movable()).count()
                );
                self.adopt_robot(robot)
            }
            Err(e) => {
                error!("RobotView: FAILED to load {}: {}", urdf_path, e);
                RobotViewAction::LoadFailed {
                    path: urdf_path.to_string(),
                    error: e.to_string(),
                }
            }
        };
        match &self.last_action {
            RobotViewAction::LoadFailed { error, .. } => Err(error.clone()),
            _ => Ok(()),
        }
    }

    /// Open a `.urdf`, `.stl` or `.obj` by path. Assets resolve against the
    /// file's own folder, and a bare mesh becomes a single-link model — so a
    /// host can hand this whatever the user picked out of a folder.
    pub fn open_path(&mut self, path: &str) -> Result<(), String> {
        log!("RobotView: opening {}", path);
        self.last_action = match load_any(path) {
            Ok(mut robot) => {
                ForwardKinematics::update(&mut robot);
                self.adopt_robot(robot)
            }
            Err(e) => {
                error!("RobotView: FAILED to open {}: {}", path, e);
                RobotViewAction::LoadFailed {
                    path: path.to_string(),
                    error: e.to_string(),
                }
            }
        };
        match &self.last_action {
            RobotViewAction::LoadFailed { error, .. } => Err(error.clone()),
            _ => Ok(()),
        }
    }

    /// 挂载后台已解析的模型；网格上传仍由下一次绘制完成。
    pub fn set_robot(&mut self, cx: &mut Cx, mut robot: Robot) {
        ForwardKinematics::update(&mut robot);
        self.last_action = self.adopt_robot(robot);
        self.area.redraw(cx);
    }

    /// Shared tail of the load paths: adopt a robot and refresh derived state.
    fn adopt_robot(&mut self, robot: Robot) -> RobotViewAction {
        self.movable = robot
            .joints
            .iter()
            .enumerate()
            .filter(|(_, j)| j.is_movable())
            .map(|(i, _)| i)
            .collect();
        self.selected = 0;
        self.animating = false;
        self.anim_t = 0.0;
        self.frame_camera_on(&robot);
        let links = robot.links.len();
        let joints = self.movable.len();
        self.robot = Some(robot);
        self.geometries.clear();
        self.geometries_dirty = true;
        RobotViewAction::Loaded {
            links,
            movable_joints: joints,
        }
    }

    /// Remove the current model, leaving an empty scene.
    pub fn clear_robot(&mut self, cx: &mut Cx) {
        self.robot = None;
        self.movable.clear();
        self.geometries.clear();
        self.geometry_pool.clear();
        self.selected = 0;
        self.animating = false;
        self.area.redraw(cx);
    }

    /// The loaded model, for hosts that want to inspect links/joints.
    pub fn robot(&self) -> Option<&Robot> {
        self.robot.as_ref()
    }

    /// Refresh display materials from disk during host live reload, retaining
    /// geometry, joint state and the camera. Mesh-authored colours remain the
    /// fallback for visuals that do not define a URDF colour.
    pub fn reload_materials(&mut self, cx: &mut Cx, path: &std::path::Path) -> Result<(), String> {
        let source = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
        let urdf = urdf_rs::read_from_string(&source).map_err(|e| e.to_string())?;
        if let Some(robot) = &mut self.robot {
            for link in &mut robot.links {
                if let Some(color) = urdf.links.iter().find(|v| v.name == link.name)
                    .and_then(|v| v.visual.iter().find_map(|visual| crate::robot::visual_color(visual, &urdf)))
                {
                    link.color = Some(color);
                }
            }
            self.area.redraw(cx);
        }
        Ok(())
    }

    /// Indices into the URDF joint list that this widget treats as movable.
    pub fn movable_joints(&self) -> &[usize] {
        &self.movable
    }

    /// Current angles of the movable joints, in the same order as
    /// `set_joint_angles` expects them.
    pub fn joint_angles(&self) -> Vec<f32> {
        let Some(robot) = &self.robot else {
            return Vec::new();
        };
        self.movable
            .iter()
            .map(|&i| robot.joints[i].angle)
            .collect()
    }

    /// Re-frame the camera on the current model and reset the orbit.
    pub fn reset_view(&mut self, cx: &mut Cx) {
        self.reset_pose(cx);
    }

    /// Direction the key light points FROM, as (azimuth, elevation) radians.
    pub fn light_angles(&self) -> (f32, f32) {
        (self.light_yaw, self.light_pitch)
    }

    /// Aim the key light. Elevation is clamped to the usable range.
    pub fn set_light_angles(&mut self, cx: &mut Cx, yaw: f32, pitch: f32) {
        self.light_yaw = yaw;
        self.light_pitch = pitch.clamp(-1.55, 1.55);
        self.area.redraw(cx);
    }

    /// Aim the orbit camera (radians). Framing and distance are untouched.
    pub fn set_view_angles(&mut self, cx: &mut Cx, yaw: f32, pitch: f32) {
        // A host may frame a recording before the first draw. Initialize the
        // default orbit first so the lazy renderer cannot overwrite that view.
        self.ensure_initialized(cx);
        self.camera.orbit_yaw = yaw;
        self.camera.orbit_pitch = pitch.clamp(-1.55, 1.55);
        self.pan_offset = vec2(0.0, 0.0);
        self.area.redraw(cx);
    }

    /// Set host-selected framing without changing the recorded robot pose.
    pub fn set_view_distance(&mut self, cx: &mut Cx, distance: f32) {
        if distance.is_finite() {
            self.camera.distance = distance.clamp(0.15, 40.0);
            self.area.redraw(cx);
        }
    }

    pub fn is_animating(&self) -> bool {
        self.animating
    }

    pub fn view_distance(&self) -> f32 { self.camera.distance }

    /// Orbit pivot in the same Z-up coordinates accepted by set_camera_target.
    pub fn camera_target(&self) -> [f32; 3] {
        let p = self.camera.desktop_target;
        [p.x, -p.z, p.y]
    }

    pub fn set_animating(&mut self, cx: &mut Cx, on: bool) {
        self.animating = on;
        if on {
            self.next_frame = cx.new_next_frame();
        }
        self.area.redraw(cx);
    }

    /// Drive all movable joints from a state vector (e.g. dataset playback).
    /// Values map to movable joints in URDF order; extra values are ignored.
    /// Names of the movable joints, in the order `set_joint_angles` expects.
    ///
    /// Callers replaying recorded data have their own joint ordering and no
    /// reliable way to reproduce this one — the URDF's movable subset, in file
    /// order, minus anything commented out. Matching by name against this list
    /// is the only way to be sure an angle lands on the joint it names.
    pub fn movable_joint_names(&self) -> Vec<String> {
        let Some(robot) = &self.robot else {
            return Vec::new();
        };
        self.movable
            .iter()
            .filter_map(|&ji| robot.get_joint(ji).map(|j| j.name.clone()))
            .collect()
    }

    /// Place the floating base in the world.
    ///
    /// `pos` is metres in the URDF's own frame and `quat` is xyzw. Without
    /// this a recorded trajectory replays with the robot marching in place,
    /// however far it actually travelled.
    pub fn set_base_pose(&mut self, cx: &mut Cx, pos: [f32; 3], quat: [f32; 4]) {
        let Some(robot) = &mut self.robot else { return };
        let q = glam::Quat::from_xyzw(quat[0], quat[1], quat[2], quat[3]);
        // A zero quaternion would produce NaNs across the whole chain; treat
        // it as "no rotation" rather than poisoning every link transform.
        let q = if q.length_squared() > 1e-12 {
            q.normalize()
        } else {
            glam::Quat::IDENTITY
        };
        robot.base_pose =
            glam::Mat4::from_rotation_translation(q, glam::Vec3::new(pos[0], pos[1], pos[2]));
        ForwardKinematics::update(robot);
        self.area.redraw(cx);
    }

    /// Load static world geometry (terrain) from a binary STL, drawn under the
    /// robot in world coordinates.
    ///
    /// Separate from the robot's own meshes: it has no link, no joint and no
    /// transform of its own, so it cannot ride the link draw path. Returns the
    /// triangle count so a caller can report what it is showing.
    pub fn load_terrain(&mut self, cx: &mut Cx, path: &str) -> Result<usize, String> {
        let mesh = crate::mesh::MeshData::from_stl(path)?;
        let n_verts = mesh.vertices.len() / 9;
        let mut vertices = Vec::with_capacity(n_verts * 8);
        for i in 0..n_verts {
            let v = &mesh.vertices[i * 9..i * 9 + 9];
            vertices.extend_from_slice(&[v[0], v[1], v[2], 1.0, v[4], v[5], v[6], 0.0]);
        }
        let tris = mesh.indices.len() / 3;
        let geometry = Geometry::new(cx);
        geometry.update(cx, mesh.indices, vertices);
        self.terrain_geometry = Some(geometry);
        self.terrain_tris = tris;
        self.area.redraw(cx);
        Ok(tris)
    }

    /// Drop any loaded terrain.
    pub fn clear_terrain(&mut self, cx: &mut Cx) {
        self.terrain_geometry = None;
        self.terrain_tris = 0;
        self.area.redraw(cx);
    }

    pub fn terrain_triangle_count(&self) -> usize {
        self.terrain_tris
    }

    /// Register (or replace) an external mesh under `key`: flat xyz
    /// positions, matching per-vertex normals, triangle indices — the raw
    /// shape callers like the mjvScene bridge already hold. Bounds are kept
    /// for the shadow box.
    pub fn upsert_external_mesh(
        &mut self,
        cx: &mut Cx,
        key: u64,
        positions: &[f32],
        normals: &[f32],
        indices: &[u32],
    ) {
        let n = positions.len() / 3;
        let mut vertices = Vec::with_capacity(n * 8);
        let mut bmin = [f32::MAX; 3];
        let mut bmax = [f32::MIN; 3];
        for i in 0..n {
            let p = &positions[i * 3..i * 3 + 3];
            let nrm: [f32; 3] = match normals.get(i * 3..i * 3 + 3) {
                Some(s) => [s[0], s[1], s[2]],
                None => [0.0, 0.0, 1.0],
            };
            vertices.extend_from_slice(&[p[0], p[1], p[2], 1.0, nrm[0], nrm[1], nrm[2], 0.0]);
            for k in 0..3 {
                bmin[k] = bmin[k].min(p[k]);
                bmax[k] = bmax[k].max(p[k]);
            }
        }
        let center = [
            (bmin[0] + bmax[0]) * 0.5,
            (bmin[1] + bmax[1]) * 0.5,
            (bmin[2] + bmax[2]) * 0.5,
        ];
        let dx = bmax[0] - bmin[0];
        let dy = bmax[1] - bmin[1];
        let dz = bmax[2] - bmin[2];
        let radius = 0.5 * (dx * dx + dy * dy + dz * dz).sqrt();
        let geometry = Geometry::new(cx);
        geometry.update(cx, indices.to_vec(), vertices);
        self.external_meshes
            .insert(key, (geometry, center, radius.max(0.001)));
    }

    /// Replace the posed instance list of the external scene.
    pub fn set_external_items(&mut self, cx: &mut Cx, items: Vec<ExternalItem>) {
        self.external_items = items;
        self.area.redraw(cx);
    }

    /// Read-only control annotations. Marker keys identify joints without
    /// changing authored materials, geometry or the robot's editable selection.
    pub fn set_joint_highlights(&mut self, cx: &mut Cx, selected: &[String], active: &[String]) {
        let Some(robot) = &self.robot else { return; };
        let markers: Vec<_> = robot.joints.iter().enumerate().filter_map(|(index, joint)| {
            if !selected.contains(&joint.name) { return None; }
            let link = robot.get_link_index(&joint.child_link)?;
            let transform = robot.get_link_transform(link)?;
            Some((index, transform.w_axis.truncate(), active.contains(&joint.name)))
        }).collect();
        let mut items = Vec::new();
        for (index, position, moving) in markers {
            let key = 0xD0B00000 + index as u64;
            if !self.external_meshes.contains_key(&key) {
                let (mut positions, mut normals, mut indices) = (Vec::new(), Vec::new(), Vec::new());
                for y in 0..=8 {
                    let phi = std::f32::consts::PI * y as f32 / 8.;
                    for x in 0..=12 {
                        let theta = std::f32::consts::TAU * x as f32 / 12.;
                        let normal = [phi.sin() * theta.cos(), phi.sin() * theta.sin(), phi.cos()];
                        positions.extend(normal);
                        normals.extend(normal);
                    }
                }
                for y in 0..8u32 { for x in 0..12u32 {
                    let i = y * 13 + x;
                    indices.extend([i, i + 13, i + 1, i + 1, i + 13, i + 14]);
                }}
                self.upsert_external_mesh(cx, key, &positions, &normals, &indices);
            }
            let radius = if moving { 0.012 } else { 0.008 };
            items.push(ExternalItem {
                mesh_key: key,
                transform: glam::Mat4::from_translation(position).to_cols_array(),
                scale: [radius; 3],
                color: if moving { [1., 0.85, 0.05, 1.] } else { [0.05, 0.55, 1., 1.] },
                roughness: 0.5, metallic: 0.,
            });
        }
        self.set_external_items(cx, items);
    }

    pub fn control_highlights(&self) -> Vec<(String, bool)> {
        let Some(robot) = &self.robot else { return Vec::new(); };
        self.external_items.iter().filter_map(|item| {
            let index = item.mesh_key.checked_sub(0xD0B00000)? as usize;
            robot.joints.get(index).map(|joint| (joint.name.clone(), item.color[0] > 0.9))
        }).collect()
    }

    pub fn view_angles(&self) -> [f32; 2] {
        [self.camera.orbit_yaw, self.camera.orbit_pitch]
    }

    /// Drop the external scene entirely (registry included).
    pub fn clear_external(&mut self, cx: &mut Cx) {
        self.external_items.clear();
        self.external_meshes.clear();
        self.area.redraw(cx);
    }

    /// Frame the camera on the external scene's robot-scale content — the
    /// same job `frame_camera_on` does at URDF load, with the same
    /// ground-swallowing filter the shadow box uses.
    pub fn frame_camera_on_external(&mut self, cx: &mut Cx) {
        let mut bmin = glam::Vec3::MAX;
        let mut bmax = glam::Vec3::MIN;
        let mut any = false;
        for it in &self.external_items {
            let Some((_, mc, mr)) = self.external_meshes.get(&it.mesh_key) else {
                continue;
            };
            let sc = it.scale[0].max(it.scale[1]).max(it.scale[2]).max(1e-4);
            let r = mr * sc;
            if r > 6.0 {
                continue;
            }
            let t = glam::Mat4::from_cols_array(&it.transform);
            let local = glam::Vec3::new(
                mc[0] * it.scale[0],
                mc[1] * it.scale[1],
                mc[2] * it.scale[2],
            );
            let c = t.transform_point3(local);
            bmin = bmin.min(c - glam::Vec3::splat(r));
            bmax = bmax.max(c + glam::Vec3::splat(r));
            any = true;
        }
        if !any {
            return;
        }
        // Z-up center, same axis mapping as frame_camera_on / set_camera_target.
        let center = (bmin + bmax) * 0.5;
        let radius = ((bmax - bmin).length() * 0.5).max(0.05);
        let distance = (radius * 3.1).clamp(0.15, 40.0);
        self.camera.desktop_target = vec3(center.x, center.z.max(0.2), -center.y);
        self.camera.distance = distance;
        self.pan_offset = vec2(0.0, 0.0);
        self.area.redraw(cx);
    }

    pub fn external_counts(&self) -> (usize, usize) {
        (self.external_meshes.len(), self.external_items.len())
    }

    /// The actual posed instances submitted by a host, for inspection.
    pub fn external_items(&self) -> &[ExternalItem] {
        &self.external_items
    }

    /// Move the orbit pivot to a point in the model's own (Z-up) frame.
    ///
    /// For following a walking robot: the camera is framed once at load, so a
    /// base pose that travels takes the robot straight out of shot. This moves
    /// only the pivot — orbit angles and zoom are the user's and are left
    /// alone. Same axis mapping as `frame_camera_on`: (x, y, z) -> (x, z, -y).
    pub fn set_camera_target(&mut self, cx: &mut Cx, pos: [f32; 3]) {
        self.camera.desktop_target = vec3(pos[0], pos[2], -pos[1]);
        self.area.redraw(cx);
    }

    pub fn set_joint_angles(&mut self, cx: &mut Cx, angles: &[f32]) {
        let Some(robot) = &mut self.robot else { return };
        for (k, &ji) in self.movable.iter().enumerate() {
            let Some(&angle) = angles.get(k) else { break };
            // recorded data is replayed as recorded — clamping to the URDF
            // limits here would silently rewrite the pose
            robot.set_joint_angle_unclamped(ji, angle);
        }
        ForwardKinematics::update(robot);
        self.area.redraw(cx);
    }

    fn ensure_geometries(&mut self, cx: &mut Cx) {
        if !self.geometries_dirty {
            return;
        }
        self.geometries_dirty = false;
        self.geometries.clear();
        self.geometry_pool.clear();
        let Some(robot) = &self.robot else { return };
        // The array repeats two meshes 32 times each; uploading one buffer per
        // link cost ~55 MB of GPU vertex data for 3 distinct shapes. Links are
        // mapped to a shared pool keyed by mesh content, so only the instance
        // transform differs. (Geometry is not Clone — hence indices, not
        // handles, in self.geometries.)
        let mut by_hash: std::collections::HashMap<u64, usize> = Default::default();
        for link in &robot.links {
            let Some(mesh) = &link.mesh_data else {
                self.geometries.push(None);
                continue;
            };
            let key = Self::mesh_key(mesh);
            if let Some(&slot) = by_hash.get(&key) {
                self.geometries.push(Some(slot));
                continue;
            }
            // MeshData: interleaved pos(3), id(1), normal(3), uv(2)
            // IcoVertex geometry: pos.xyzw, normal.xyzw
            let n_verts = mesh.vertices.len() / 9;
            let mut vertices = Vec::with_capacity(n_verts * 8);
            for i in 0..n_verts {
                let v = &mesh.vertices[i * 9..i * 9 + 9];
                vertices.extend_from_slice(&[v[0], v[1], v[2], 1.0, v[4], v[5], v[6], 0.0]);
            }
            let geometry = Geometry::new(cx);
            geometry.update(cx, mesh.indices.clone(), vertices);
            let slot = self.geometry_pool.len();
            self.geometry_pool.push(geometry);
            by_hash.insert(key, slot);
            self.geometries.push(Some(slot));
        }
    }

    /// Content hash of a link mesh, used to share one GPU buffer between
    /// identical links. Hashes the raw float bits, so it only collapses
    /// meshes that are byte-for-byte the same shape.
    fn mesh_key(mesh: &crate::mesh::MeshData) -> u64 {
        use std::hash::{Hash, Hasher};
        let mut hasher = std::collections::hash_map::DefaultHasher::new();
        mesh.vertices.len().hash(&mut hasher);
        mesh.indices.hash(&mut hasher);
        for v in &mesh.vertices {
            v.to_bits().hash(&mut hasher);
        }
        hasher.finish()
    }

    /// Frame the camera on a robot (Z-up URDF -> Y-up world: y' = z).
    fn frame_camera_on(&mut self, robot: &Robot) {
        // world-space: link-local boxes would frame translated models wrong
        let (bmin, bmax) = robot.bounds_world();
        let center = (bmin + bmax) * 0.5;
        let radius = ((bmax - bmin).length() * 0.5).max(0.05);
        let distance = (radius * 3.85).clamp(0.15, 40.0);
        // Face humanoid URDFs (e.g. Unitree G1) toward the operator instead of away.
        self.camera.orbit_yaw = if robot.name.to_ascii_lowercase().contains("g1") {
            -2.42
        } else {
            DEFAULT_YAW
        };
        self.camera.orbit_pitch = DEFAULT_PITCH;
        // The camera sits at target - forward * distance, and forward tilts UP
        // by DEFAULT_PITCH, so a low target drops the camera underneath the
        // ground plane (the 4x8 array ended up 0.14 m below it, looking at the
        // plate from beneath). Lift the orbit target just enough to keep the
        // eye a little above the plane; small models are unaffected.
        let plane_y = bmin.z - 0.002;
        let eye_clearance = 0.15 * radius;
        let min_target_y = plane_y + eye_clearance + DEFAULT_PITCH.sin() * distance;
        // orbit pivots on the body centre (raised only if the eye needs it)
        self.camera.desktop_target = vec3(center.x, center.z.max(min_target_y), -center.y);
        self.camera.distance = distance;
        self.pan_offset = vec2(0.0, 0.0);
        // grid scaled to the model: pick a round spacing near radius/3
        let steps = [0.01f32, 0.02, 0.05, 0.1, 0.2, 0.5, 1.0];
        let want = radius / 3.0;
        self.grid_spacing = steps
            .iter()
            .copied()
            .min_by(|a, b| (a - want).abs().partial_cmp(&(b - want).abs()).unwrap())
            .unwrap();
        // the plane runs out to the horizon: 130 m keeps its corners
        // (130 * sqrt(2) = 184) inside the camera's 200 m far plane, while its
        // own edge sits ~0.03 deg below eye level — i.e. on the horizon line
        self.grid_extent = 130.0;
        // sit the grid just below the model's lowest point (world y = urdf z)
        self.grid_y = plane_y;
    }

    fn ensure_grid_geometry(&mut self, cx: &mut Cx) -> GeometryId {
        let geometry = self.grid_geometry.get_or_insert_with(|| {
            let geometry = Geometry::new(cx);
            let mut vertices: Vec<f32> = Vec::with_capacity(4 * 8);
            for (x, z) in [(-1.0f32, -1.0f32), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
                vertices.extend_from_slice(&[x, 0.0, z, 1.0, 0.0, 1.0, 0.0, 0.0]);
            }
            let indices: Vec<u32> = vec![0, 1, 2, 0, 2, 3];
            geometry.update(cx, indices, vertices);
            geometry
        });
        geometry.geometry_id()
    }

    /// Unit vector towards the lamp, world (Y-up) space.
    fn light_vec(&self) -> [f32; 3] {
        let cp = self.light_pitch.cos();
        [
            cp * self.light_yaw.sin(),
            self.light_pitch.sin(),
            cp * self.light_yaw.cos(),
        ]
    }

    pub fn is_light_on(&self) -> bool {
        self.light_on
    }

    /// Switch the lamp on/off. Moving it is always alt+drag, so orbiting and
    /// the joint keys keep working while the lamp is on.
    /// Switching on parks the sun in the upper right of the current view so
    /// there is something visible to grab.
    pub fn set_light_on(&mut self, cx: &mut Cx, on: bool) {
        self.light_on = on;
        self.light_last_abs = None;
        if on {
            let sx = 0.45 * self.cam_tan_x;
            let sy = 0.55 * self.cam_tan_y;
            let v = [
                self.cam_fwd[0] + self.cam_right[0] * sx + self.cam_up[0] * sy,
                self.cam_fwd[1] + self.cam_right[1] * sx + self.cam_up[1] * sy,
                self.cam_fwd[2] + self.cam_right[2] * sx + self.cam_up[2] * sy,
            ];
            let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt().max(1e-6);
            let n = [v[0] / len, v[1] / len, v[2] / len];
            self.light_yaw = n[0].atan2(n[2]);
            self.light_pitch = n[1].clamp(-1.0, 1.0).asin();
        }
        self.area.redraw(cx);
    }

    /// Point the lamp along the camera ray through an absolute screen point,
    /// so alt+click drops the sun exactly where the cursor is.
    fn aim_light_at(&mut self, abs: DVec2) {
        if self.view_rect.size.x <= 1.0 || self.view_rect.size.y <= 1.0 {
            return;
        }
        let ndc_x = ((abs.x - self.view_rect.pos.x) / self.view_rect.size.x * 2.0 - 1.0) as f32;
        let ndc_y = (1.0 - (abs.y - self.view_rect.pos.y) / self.view_rect.size.y * 2.0) as f32;
        let sx = ndc_x * self.cam_tan_x;
        let sy = ndc_y * self.cam_tan_y;
        let v = [
            self.cam_fwd[0] + self.cam_right[0] * sx + self.cam_up[0] * sy,
            self.cam_fwd[1] + self.cam_right[1] * sx + self.cam_up[1] * sy,
            self.cam_fwd[2] + self.cam_right[2] * sx + self.cam_up[2] * sy,
        ];
        let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt().max(1e-6);
        let n = [v[0] / len, v[1] / len, v[2] / len];
        self.light_yaw = n[0].atan2(n[2]);
        self.light_pitch = n[1].clamp(-1.0, 1.0).asin();
    }

    /// Drag the sun: while it is in front of the camera it follows the
    /// cursor exactly (its screen position is moved by the drag); once it
    /// swings behind, fall back to rotating it in world space.
    fn drag_light(&mut self, delta: DVec2) {
        let d = self.light_vec();
        let dot = |a: [f32; 3], b: [f32; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        let f = dot(d, self.cam_fwd);
        let usable_rect = self.view_rect.size.x > 1.0 && self.view_rect.size.y > 1.0;
        if f > 0.25 && usable_rect {
            let ndc_x = dot(d, self.cam_right) / (f * self.cam_tan_x);
            let ndc_y = dot(d, self.cam_up) / (f * self.cam_tan_y);
            let nx = ndc_x + 2.0 * delta.x as f32 / self.view_rect.size.x as f32;
            let ny = ndc_y - 2.0 * delta.y as f32 / self.view_rect.size.y as f32;
            let sx = nx * self.cam_tan_x;
            let sy = ny * self.cam_tan_y;
            let v = [
                self.cam_fwd[0] + self.cam_right[0] * sx + self.cam_up[0] * sy,
                self.cam_fwd[1] + self.cam_right[1] * sx + self.cam_up[1] * sy,
                self.cam_fwd[2] + self.cam_right[2] * sx + self.cam_up[2] * sy,
            ];
            let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt().max(1e-6);
            let n = [v[0] / len, v[1] / len, v[2] / len];
            self.light_yaw = n[0].atan2(n[2]);
            self.light_pitch = n[1].clamp(-1.0, 1.0).asin();
        } else {
            // behind the camera: keep turning it in world space so the lamp
            // can be walked all the way around the sphere
            self.light_yaw -= delta.x as f32 * 0.006;
            self.light_pitch -= delta.y as f32 * 0.006;
        }
        // full sphere: any azimuth, and elevation from straight down to
        // straight up (short of the poles, where the azimuth degenerates)
        self.light_pitch = self.light_pitch.clamp(-1.55, 1.55);
        if self.light_yaw > std::f32::consts::PI {
            self.light_yaw -= 2.0 * std::f32::consts::PI;
        } else if self.light_yaw < -std::f32::consts::PI {
            self.light_yaw += 2.0 * std::f32::consts::PI;
        }
    }

    fn selected_joint_index(&self) -> Option<usize> {
        self.movable.get(self.selected).copied()
    }

    /// Link highlighted by the current joint selection (the joint's child).
    fn selected_link_index(&self) -> Option<usize> {
        let robot = self.robot.as_ref()?;
        let joint = robot.joints.get(self.selected_joint_index()?)?;
        robot.get_link_index(&joint.child_link)
    }

    fn adjust_selected_joint(&mut self, cx: &mut Cx, delta: f32) {
        let Some(ji) = self.selected_joint_index() else {
            return;
        };
        if let Some(robot) = &mut self.robot {
            let angle = robot.joints[ji].angle + delta;
            robot.set_joint_angle(ji, angle);
            ForwardKinematics::update(robot);
            self.area.redraw(cx);
        }
    }

    fn step_animation(&mut self) {
        let Some(robot) = &mut self.robot else { return };
        self.anim_t += 1.0 / 60.0;
        for (k, &ji) in self.movable.iter().enumerate() {
            let j = &robot.joints[ji];
            let phase = self.anim_t * 1.4 + k as f32 * 0.7;
            let angle = if j.limit_upper > j.limit_lower
                && j.limit_upper.is_finite()
                && j.limit_lower.is_finite()
            {
                let center = 0.5 * (j.limit_upper + j.limit_lower);
                let amp = (0.5 * (j.limit_upper - j.limit_lower)).min(0.8);
                center + amp * phase.sin()
            } else {
                phase
            };
            robot.set_joint_angle(ji, angle);
        }
        ForwardKinematics::update(robot);
    }

    fn reset_pose(&mut self, cx: &mut Cx) {
        if let Some(mut robot) = self.robot.take() {
            robot.reset_joints();
            ForwardKinematics::update(&mut robot);
            self.frame_camera_on(&robot);
            self.robot = Some(robot);
        }
        self.animating = false;
        self.camera.orbit_yaw = DEFAULT_YAW;
        self.camera.orbit_pitch = DEFAULT_PITCH;
        self.pan_offset = vec2(0.0, 0.0);
        self.area.redraw(cx);
    }

    /// Orthographic view-projection looking down the key light, fitted to the
    /// robot's world bounds (plus the ground it stands on, so the shadow it
    /// casts is inside the box). Recomputed per frame because both the light
    /// and the robot move.
    fn compute_light_vp(&mut self) -> glam::Mat4 {
        let world = z_up_to_y_up();
        let mut bmin = glam::Vec3::MAX;
        let mut bmax = glam::Vec3::MIN;
        let mut any = false;
        if let Some(robot) = &self.robot {
            let (rmin, rmax) = robot.bounds_world();
            let c = world.transform_point3((rmin + rmax) * 0.5);
            let r = ((rmax - rmin).length() * 0.5).max(0.05);
            bmin = bmin.min(c - glam::Vec3::splat(r));
            bmax = bmax.max(c + glam::Vec3::splat(r));
            any = true;
        }
        // External items join the box — except grounds (planes, heightfields,
        // anything huge), which would stretch the map until nothing has
        // resolution. They receive shadows; they do not shape the box.
        for it in &self.external_items {
            let Some((_, mc, mr)) = self.external_meshes.get(&it.mesh_key) else {
                continue;
            };
            let sc = it.scale[0].max(it.scale[1]).max(it.scale[2]).max(1e-4);
            let r = mr * sc;
            if r > 6.0 {
                continue;
            }
            let t = glam::Mat4::from_cols_array(&it.transform);
            let local = glam::Vec3::new(
                mc[0] * it.scale[0],
                mc[1] * it.scale[1],
                mc[2] * it.scale[2],
            );
            let c = world.transform_point3(t.transform_point3(local));
            bmin = bmin.min(c - glam::Vec3::splat(r));
            bmax = bmax.max(c + glam::Vec3::splat(r));
            any = true;
        }
        let (caster_c, caster_r, ground_y) = if any {
            (
                (bmin + bmax) * 0.5,
                ((bmax - bmin).length() * 0.5).max(0.05),
                bmin.y,
            )
        } else {
            (glam::Vec3::new(0.0, 0.2, 0.0), 0.5, 0.0)
        };
        // Pad so the ground under the robot — which receives the shadow — is
        // inside the box, and so a limb swinging out does not clip its own
        // shadow off at the edge.
        //
        // Then the two stability rules makepad's own CSM fitter documents
        // (libs/render/src/shadow_csm.rs), both of which this fitter lacked.
        // They matter more here than in the map view they were written for:
        // the caster is a WALKING robot, so `bounds_world` re-walks every
        // link each frame and both inputs move continuously.
        //
        //  * QUANTISE THE RADIUS. A swinging arm resized the ortho box every
        //    frame, so the map rescaled, every texel covered a different
        //    patch of world, and the edges breathed — makepad fits cascades
        //    to a bounding SPHERE for the same reason, its radius being
        //    invariant where a tight box's is not.
        //
        //  * SNAP THE ORIGIN TO WHOLE TEXELS. Sub-texel translation
        //    re-rasterises every edge each frame (makepad: "the crawling-edge
        //    artifact"), and as the robot walks the box translates with it —
        //    so the shadow crawled against the very ground it should have
        //    been lying still on.
        let l = self.light_vec();
        let dir = glam::Vec3::new(l[0], l[1], l[2]).normalize_or_zero();
        let dir = if dir.length_squared() < 1e-6 {
            glam::Vec3::Y
        } else {
            dir
        };

        // Cascade 1 covers the caster AND the ground it throws onto. A box
        // sized to the caster alone is correct only for an overhead sun: at a
        // grazing angle the shadow reaches height/tan(pitch) across the
        // floor, far outside such a box, and everything past the edge clamps
        // to the border texel — the long smear a low sun produced, which read
        // as a broken projection rather than as a box too small.
        //
        // The reach is bounded in caster radii: unbounded, it runs to
        // infinity as the sun nears the horizon and takes the texel density
        // with it, trading the smear for a blur. That bound is also exactly
        // why cascade 0 exists — it keeps a tight, high-resolution box on the
        // caster, so the contact shadow stays crisp however far the tail runs.
        const MAX_REACH: f32 = 3.0;
        let dy_l = dir.y.abs().max(0.20);
        let drop = (caster_c.y - ground_y).max(0.0);
        let reach = (drop / dy_l).min(caster_r * MAX_REACH);
        let foot = caster_c - dir * reach;

        let fits = [
            // 0: the caster, tight.
            (caster_c, caster_r * 1.15),
            // 1: caster + footprint.
            (
                (caster_c + foot) * 0.5,
                (caster_c - foot).length() * 0.5 + caster_r,
            ),
        ];

        for (ci, (c, rad)) in fits.iter().enumerate() {
            // QUANTISE THE EXTENT. `bounds_world` re-walks every link each
            // frame, so a swinging arm resized the box continuously: the map
            // rescaled, every texel covered a different patch of world, and
            // the edges breathed. makepad fits to a bounding SPHERE for the
            // same reason — its radius is invariant where a tight box's is not.
            const R_STEP: f32 = 0.25;
            let r = (rad / R_STEP).ceil() * R_STEP;
            let eye = *c + dir * (r * 2.0);
            let up = if dir.y.abs() > 0.95 {
                glam::Vec3::Z
            } else {
                glam::Vec3::Y
            };
            let view = glam::Mat4::look_at_rh(eye, *c, up);
            let proj = glam::Mat4::orthographic_rh(-r, r, -r, r, 0.01, r * 4.0);
            let vp = proj * view;

            // SNAP THE ORIGIN TO WHOLE TEXELS. Sub-texel translation
            // re-rasterises every edge each frame — makepad calls it the
            // crawling-edge artifact — and as the robot walks the box
            // translates with it, so the shadow crawled against the very
            // ground it should have been lying still on. Snapping is per
            // cascade because each has its own texel size.
            //
            // Measured at a FIXED world point, not the box centre. The view
            // was built to look at the centre, so the centre projects to
            // (0,0) by construction and snapping it corrected nothing — the
            // no-op review caught. The world origin's projected position is
            // where the box's translation actually shows up.
            let cw = SHADOW_MAP_SIZE as f32 * 0.5;
            let o = vp.project_point3(glam::Vec3::ZERO);
            let dx = (o.x * cw).round() / cw - o.x;
            let dy = (o.y * cw).round() / cw - o.y;
            let vp = glam::Mat4::from_translation(glam::Vec3::new(dx, dy, 0.0)) * vp;

            self.csm_vp[ci] = m4(vp);
            // Bias as makepad derives bias01: the world size of one texel
            // times 1.5, plus a 5 mm floor for raster error, expressed in the
            // map's depth range. A constant cannot serve both cascades — they
            // differ in extent by several times over.
            let texel_world = (2.0 * r) / SHADOW_MAP_SIZE as f32;
            self.csm_bias[ci] = (texel_world * 1.5 + 0.005) / (4.0 * r);
        }
        // Kept for the debug view, which draws the widest cascade.
        glam::Mat4::from_cols_array(&self.csm_vp[CSM_N - 1].v)
    }

    /// Render every link (and the terrain) into the shadow map from the
    /// light's point of view. Same geometry as the lit pass — only the
    /// transform and the output differ.
    fn draw_shadow_pass(&mut self, cx: &mut Cx2d, scene_state: SceneState3D) {
        if self.robot.is_none() && self.external_items.is_empty() {
            return;
        }
        let light_vp = self.compute_light_vp();
        self.light_vp = m4(light_vp);
        // set_size takes LOGICAL pixels and the platform multiplies by the
        // dpi factor. A Fixed-size texture therefore disagreed with the pass
        // on retina (2048 texture, 4096 viewport): the map was rasterised at
        // twice the target's size, so every lookup landed scaled — the
        // registration error. Auto textures + a logical size keep them equal.
        let dpi = cx.cx.current_dpi_factor().max(1.0);
        // WIDE, not split. Packing N cascades into a square map would leave
        // each slot SIZE/N x SIZE for a SQUARE ortho box — half the
        // resolution across, full resolution down, so a round shadow would
        // rasterise into an oval. Widening the atlas instead gives every
        // cascade a full SIZE x SIZE slot.
        self.shadow_pass.set_size(
            cx.cx,
            DVec2 {
                x: (SHADOW_MAP_SIZE * CSM_N) as f64 / dpi,
                y: SHADOW_MAP_SIZE as f64 / dpi,
            },
        );
        cx.make_child_pass(&self.shadow_pass);
        cx.begin_pass(&self.shadow_pass, None);
        {
            // Same scoping as draw_scene: the draw list and the instances must
            // live in ONE Cx3d, or the instances are added outside the list
            // that the pass actually submits and the map comes out empty.
            let cx3d = &mut Cx3d::new(cx.cx);
            self.shadow_list.begin_always(cx3d);
            cx3d.begin_scene_3d(scene_state);
            let previous_world = cx3d.set_scene_world_transform_3d(m4(glam::Mat4::IDENTITY));
            let world = z_up_to_y_up();
            self.draw_shadow.scale = vec3(1.0, 1.0, 1.0);
            let mut shadow_draws = 0usize;
            // Every cascade inside ONE begin/end: a second begin_pass would
            // clear the slot the first one just filled. The slot transform
            // rides on the projection, so all that changes per cascade is
            // light_vp.
            for ci in 0..CSM_N {
                // The slot is a separate uniform rather than baked into light_vp:
                // baked in, the hardware clip volume spans the WHOLE atlas, so
                // geometry outside this cascade's own box (a big external ground
                // plane, say) rasterised into the neighbouring cascade's slot.
                // The shader clips against the pre-slot box itself and discards.
                self.draw_shadow.light_vp = self.csm_vp[ci];
                let n = CSM_N as f32;
                self.draw_shadow.slot = vec4((2.0 * ci as f32 + 1.0 - n) / n, 1.0 / n, 0.0, 0.0);
                if let Some(robot) = &self.robot {
                    for (i, _link) in robot.links.iter().enumerate() {
                        let Some(Some(slot)) = self.geometries.get(i) else {
                            continue;
                        };
                        let Some(geometry) = self.geometry_pool.get(*slot) else {
                            continue;
                        };
                        let Some(transform) = robot.get_link_transform(i) else {
                            continue;
                        };
                        self.draw_shadow.transform = m4(world * transform);
                        let gid = geometry.geometry_id();
                        self.draw_shadow.draw(cx3d, gid);
                        shadow_draws += 1;
                    }
                }
                // External items cast too — that is most of the point of feeding
                // a whole scene through here.
                for it in &self.external_items {
                    let Some((geometry, _, _)) = self.external_meshes.get(&it.mesh_key) else {
                        continue;
                    };
                    self.draw_shadow.transform =
                        m4(world * glam::Mat4::from_cols_array(&it.transform));
                    self.draw_shadow.scale = vec3(it.scale[0], it.scale[1], it.scale[2]);
                    let gid = geometry.geometry_id();
                    self.draw_shadow.draw(cx3d, gid);
                    shadow_draws += 1;
                }
                self.draw_shadow.scale = vec3(1.0, 1.0, 1.0);
            }
            if std::env::var("URDF_SHADOW_DEBUG").is_ok() && self.dbg_frames % 120 == 0 {
                eprintln!(
                    "[shadow] {shadow_draws} draws over {CSM_N} cascades, bias={:?}",
                    self.csm_bias
                );
            }
            if let Some(prev) = previous_world {
                cx3d.set_scene_world_transform_3d(prev);
            }
            cx3d.end_scene_3d();
            self.shadow_list.end(cx3d);
        }
        cx.end_pass(&self.shadow_pass);
    }

    fn draw_scene(&mut self, cx: &mut Cx3d, scene_state: SceneState3D) {
        self.draw_list.begin_always(cx);
        cx.begin_scene_3d(scene_state);
        let previous_world = cx.set_scene_world_transform_3d(m4(glam::Mat4::IDENTITY));
        let world = z_up_to_y_up();
        let mut dbg_drawn = 0usize;
        let mut dbg_can = 0usize;

        // Verification hooks: URDF_LIGHT_PITCH / URDF_LIGHT_YAW pin the lamp
        // (radians). Pitch 1.5 is the registration oracle — a near-vertical
        // light must drop the shadow exactly onto the footprint, so any
        // offset there is a projection bug, not a viewing-angle judgement.
        if let Ok(v) = std::env::var("URDF_LIGHT_PITCH") {
            if let Ok(pitch) = v.parse::<f32>() {
                self.light_pitch = pitch;
            }
        }
        if let Ok(v) = std::env::var("URDF_LIGHT_YAW") {
            if let Ok(yaw) = v.parse::<f32>() {
                self.light_yaw = yaw;
            }
        }
        let l = self.light_vec();
        self.draw_mesh.key_light = vec4(l[0], l[1], l[2], if self.light_on { 1.0 } else { 0.0 });
        // Ambient follows the environment the composite actually paints, so a
        // re-themed sky relights the robot instead of leaving it lit for the
        // previous one. Sky ambient is the horizon/zenith average (what a
        // surface facing up integrates); ground ambient is the plane's colour
        // dimmed to a plausible bounce.
        // Shadow lookup state — matrix from the pass we just rendered, texel
        // size so the PCF taps land on neighbouring texels.
        self.draw_mesh.light_vp = self.light_vp;
        let texel = 1.0 / SHADOW_MAP_SIZE as f32;
        // x,y = texel size inside one cascade slot; z,w = the two cascades'
        // depth biases. The slope term rides the selected cascade's bias in
        // the shader, so it scales with that cascade's texel rather than
        // being a constant that suits only one of them.
        self.draw_mesh.shadow_texel = vec4(texel, texel, self.csm_bias[0], self.csm_bias[1]);
        self.draw_mesh.csm_vp0 = self.csm_vp[0];
        self.draw_mesh.csm_vp1 = self.csm_vp[1];
        // The shadow pass rasterises RAW light_vp clip coordinates, without
        // the per-backend projection fixup makepad bakes into its own camera
        // matrices. Metal rasterises NDC +Y to row 0 (top-left origin) but
        // samples v=0 at row 0, so the lookup must flip V; GL's bottom-left
        // origin makes write and read agree, so wasm must NOT flip. This is
        // the OPPOSITE of the composite pass's rule, whose source is a
        // makepad-projected target with the convention already baked in.
        // Proven with an oblique light: unflipped, the lookup mirrors the map
        // across the light-view centreline — through the feet — painting an
        // upside-down silhouette on the near floor; flipped, the silhouette
        // lies flat with the head at the far end and feet anchored.
        // Shadows default ON (URDF_SHADOW=0 disables).
        let shadows_on = std::env::var("URDF_SHADOW")
            .map(|v| v != "0")
            .unwrap_or(true);
        self.draw_mesh.shadow_strength = if shadows_on { 0.75 } else { 0.0 };
        self.draw_grid.shadow_strength = self.draw_mesh.shadow_strength;
        let flip = std::env::var("URDF_SHADOW_FLIP")
            .map(|v| v != "0")
            .unwrap_or(!cfg!(target_arch = "wasm32"));
        self.draw_mesh.shadow_flip = if flip { 1.0 } else { 0.0 };
        self.draw_mesh
            .draw_vars
            .set_texture(0, &self.shadow_texture);

        let sky_amb = 0.23; // 0.46 of the horizon/zenith average
        self.draw_mesh.ambient_sky = vec4(
            (self.sky_horizon.x + self.sky_zenith.x) * sky_amb,
            (self.sky_horizon.y + self.sky_zenith.y) * sky_amb,
            (self.sky_horizon.z + self.sky_zenith.z) * sky_amb,
            1.0,
        );
        self.draw_mesh.ambient_ground = vec4(
            self.ground_color.x * 0.40,
            self.ground_color.y * 0.40,
            self.ground_color.z * 0.40,
            1.0,
        );

        // The specular IBL mirrors the raw palette, not the pre-averaged
        // ambient: a reflection of the sky must be the sky.
        self.draw_mesh.env_horizon = self.sky_horizon;
        self.draw_mesh.env_zenith = self.sky_zenith;
        self.draw_mesh.env_ground = self.ground_color;
        self.draw_mesh.debug_mode = if std::env::var("URDF_PBR_DEBUG").is_ok() {
            1.0
        } else {
            0.0
        };

        // Terrain first: it is opaque world geometry the robot stands on, and
        // drawing it before the links keeps the depth order obvious. Matte:
        // soil reflects no sky.
        if let Some(terrain) = &self.terrain_geometry {
            self.draw_mesh.transform = m4(world);
            self.draw_mesh.color = vec4(0.34, 0.33, 0.30, 1.0);
            self.draw_mesh.scale = vec3(1.0, 1.0, 1.0);
            self.draw_mesh.depth_clip = 0.0;
            self.draw_mesh.roughness = 0.95;
            self.draw_mesh.metallic = 0.0;
            let gid = terrain.geometry_id();
            self.draw_mesh.draw(cx, gid);
        }
        self.draw_mesh.roughness = self.material_roughness;
        self.draw_mesh.metallic = self.material_metallic;

        // Externally-fed world (the mjvScene bridge): every item carries its
        // own material; the robot material is restored afterwards.
        if !self.external_items.is_empty() {
            for it in &self.external_items {
                let Some((geometry, _, _)) = self.external_meshes.get(&it.mesh_key) else {
                    continue;
                };
                self.draw_mesh.transform = m4(world * glam::Mat4::from_cols_array(&it.transform));
                self.draw_mesh.color = vec4(it.color[0], it.color[1], it.color[2], it.color[3]);
                self.draw_mesh.scale = vec3(it.scale[0], it.scale[1], it.scale[2]);
                self.draw_mesh.roughness = it.roughness;
                self.draw_mesh.metallic = it.metallic;
                self.draw_mesh.depth_clip = 0.0;
                let gid = geometry.geometry_id();
                self.draw_mesh.draw(cx, gid);
            }
            self.draw_mesh.roughness = self.material_roughness;
            self.draw_mesh.metallic = self.material_metallic;
        }

        // Passive replay/setup mirrors have no editable selected joint. Do not
        // turn their first joint amber and hide the authored material colour.
        let selected_link = if self.keyboard_controls { self.selected_link_index() } else { None };
        if let Some(robot) = &self.robot {
            for (i, link) in robot.links.iter().enumerate() {
                let Some(Some(slot)) = self.geometries.get(i) else {
                    continue;
                };
                let Some(geometry) = self.geometry_pool.get(*slot) else {
                    continue;
                };
                let Some(transform) = robot.get_link_transform(i) else {
                    continue;
                };
                let base = link.color.unwrap_or(DEFAULT_LINK_COLOR);
                let marker = self.external_items.iter().find_map(|item| {
                    let moving = item.color[0] > 0.9;
                    if !moving && !self.tint_selected_links { return None; }
                    let index = item.mesh_key.checked_sub(0xD0B00000)?;
                    let joint = robot.joints.get(index as usize)?;
                    (joint.child_link == link.name).then_some(moving)
                });
                let color = if marker == Some(true) {
                    [base[0] * 0.2 + 0.8, base[1] * 0.2 + 0.68, base[2] * 0.2 + 0.04, base[3]]
                } else if marker == Some(false) {
                    [0.04, 0.62, 1.0, base[3]]
                } else if Some(i) == selected_link {
                    [
                        base[0] * 0.45 + SELECTED_TINT[0] * 0.55,
                        base[1] * 0.45 + SELECTED_TINT[1] * 0.55,
                        base[2] * 0.45 + SELECTED_TINT[2] * 0.55,
                        base[3],
                    ]
                } else {
                    base
                };
                self.draw_mesh.transform = m4(world * transform);
                self.draw_mesh.color = vec4(color[0], color[1], color[2], color[3]);
                self.draw_mesh.scale = vec3(1.0, 1.0, 1.0);
                self.draw_mesh.depth_clip = 0.0;
                let geometry_id = geometry.geometry_id();
                if self.draw_mesh.draw_vars.can_instance() {
                    dbg_can += 1;
                }
                self.draw_mesh.draw(cx, geometry_id);
                dbg_drawn += 1;
            }
        }
        if self.dbg_frames < 3 {
            self.dbg_frames += 1;
            log!(
                "RVDBG dist={} target=({},{},{}) yaw={} pitch={} pan=({},{})",
                self.camera.distance,
                self.camera.desktop_target.x,
                self.camera.desktop_target.y,
                self.camera.desktop_target.z,
                self.camera.orbit_yaw,
                self.camera.orbit_pitch,
                self.pan_offset.x,
                self.pan_offset.y
            );
        }

        let grid_geom = self.ensure_grid_geometry(cx.cx);
        self.draw_grid.color = self.grid_color;
        self.draw_grid.soil_color = self.ground_color;
        self.draw_grid.soil2_color = self.ground2_color;
        // the plane must fade into the same colour the sky shows there
        self.draw_grid.haze_color = self.sky_horizon;
        self.draw_grid.extent = self.grid_extent;
        self.draw_grid.spacing = self.grid_spacing;
        self.draw_grid.plane_y = self.grid_y;
        self.draw_grid.px_scale = self.px_scale;
        self.draw_grid.light_vp = self.light_vp;
        let gtexel = 1.0 / SHADOW_MAP_SIZE as f32;
        self.draw_grid.shadow_texel = vec4(gtexel, gtexel, self.csm_bias[0], self.csm_bias[1]);
        self.draw_grid.csm_vp0 = self.csm_vp[0];
        self.draw_grid.csm_vp1 = self.csm_vp[1];
        self.draw_grid.shadow_flip = self.draw_mesh.shadow_flip;
        self.draw_grid
            .draw_vars
            .set_texture(0, &self.shadow_texture);
        self.draw_grid.debug_shadow = if std::env::var("URDF_SHADOW_DEBUG").is_ok() {
            1.0
        } else {
            0.0
        };
        self.draw_grid.depth_clip = 0.0;
        // An external scene brings its own ground; the viewer's grid floor
        // would z-fight it at y = 0.
        if self.show_grid && self.external_items.is_empty() {
            self.draw_grid.draw(cx, grid_geom);
            // Mirror floor: the robot reflected through the ground plane,
            // blended at the material reflectance — MuJoCo's reflectance look.
            // Flat scenes only; a heightfield has no mirror plane.
            if self.floor_reflectance > 0.001 && self.terrain_geometry.is_none() {
                let gy = self.grid_y;
                let mirror = glam::Mat4::from_translation(glam::Vec3::new(0.0, 2.0 * gy, 0.0))
                    * glam::Mat4::from_scale(glam::Vec3::new(1.0, -1.0, 1.0));
                self.draw_reflect.key_light = self.draw_mesh.key_light;
                self.draw_reflect.ambient_sky = self.draw_mesh.ambient_sky;
                self.draw_reflect.ambient_ground = self.draw_mesh.ambient_ground;
                self.draw_reflect.reflect_alpha = self.floor_reflectance;
                self.draw_reflect.scale = vec3(1.0, 1.0, 1.0);
                if let Some(robot) = &self.robot {
                    for (i, link) in robot.links.iter().enumerate() {
                        let Some(Some(slot)) = self.geometries.get(i) else {
                            continue;
                        };
                        let Some(geometry) = self.geometry_pool.get(*slot) else {
                            continue;
                        };
                        let Some(transform) = robot.get_link_transform(i) else {
                            continue;
                        };
                        let base = link.color.unwrap_or(DEFAULT_LINK_COLOR);
                        self.draw_reflect.color = vec4(base[0], base[1], base[2], 1.0);
                        self.draw_reflect.transform = m4(mirror * world * transform);
                        let gid = geometry.geometry_id();
                        self.draw_reflect.draw(cx, gid);
                    }
                }
            }
        }

        if let Some(previous_world) = previous_world {
            let _ = cx.set_scene_world_transform_3d(previous_world);
        }
        cx.end_scene_3d();
        self.draw_list.end(cx);
    }
}

/// Host-facing handle. Grab one with `ui.robot_view(cx, ids!(viewport))`
/// (or `WidgetRef::as_robot_view`) and drive the widget through it — these
/// wrap the borrow for you.
impl RobotViewRef {
    /// Load a model. `assets_dir` is a directory, or `"embedded"` to resolve
    /// mesh names through [`crate::robot::set_virtual_assets`].
    pub fn load_robot(&self, cx: &mut Cx, urdf: &str, assets_dir: &str) -> Result<(), String> {
        let r = match self.borrow_mut() {
            Some(mut inner) => inner.load_robot(urdf, assets_dir),
            None => Err("RobotView not found".to_string()),
        };
        self.redraw(cx);
        r
    }

    /// Open a `.urdf`, `.stl` or `.obj` by path — the "user picked a file"
    /// entry point. Assets resolve against the file's own folder.
    pub fn open_path(&self, cx: &mut Cx, path: &str) -> Result<(), String> {
        let r = match self.borrow_mut() {
            Some(mut inner) => inner.open_path(path),
            None => Err("RobotView not found".to_string()),
        };
        self.redraw(cx);
        r
    }

    /// Drop the current model.
    pub fn clear_robot(&self, cx: &mut Cx) {
        if let Some(mut inner) = self.borrow_mut() {
            inner.clear_robot(cx);
        }
    }

    /// `Some((links, movable_joints))` on the frame a model finished loading.
    pub fn loaded(&self, actions: &Actions) -> Option<(usize, usize)> {
        if let Some(item) = actions.find_widget_action(self.widget_uid()) {
            if let RobotViewAction::Loaded {
                links,
                movable_joints,
            } = item.cast()
            {
                return Some((links, movable_joints));
            }
        }
        None
    }

    /// `Some((path, error))` on the frame a load failed.
    pub fn load_failed(&self, actions: &Actions) -> Option<(String, String)> {
        if let Some(item) = actions.find_widget_action(self.widget_uid()) {
            if let RobotViewAction::LoadFailed { path, error } = item.cast() {
                return Some((path, error));
            }
        }
        None
    }

    /// Pose the movable joints, in URDF order. Values are applied unclamped
    /// so recorded data renders exactly as recorded.
    pub fn set_joint_angles(&self, cx: &mut Cx, angles: &[f32]) {
        if let Some(mut inner) = self.borrow_mut() {
            inner.set_joint_angles(cx, angles);
        }
    }

    /// Current movable-joint angles, matching `set_joint_angles` order.
    pub fn joint_angles(&self) -> Vec<f32> {
        self.borrow()
            .map(|inner| inner.joint_angles())
            .unwrap_or_default()
    }

    /// Number of movable joints in the loaded model.
    pub fn movable_joint_count(&self) -> usize {
        self.borrow()
            .map(|inner| inner.movable_joints().len())
            .unwrap_or(0)
    }

    /// Re-frame the camera on the model and reset the orbit.
    pub fn reset_view(&self, cx: &mut Cx) {
        if let Some(mut inner) = self.borrow_mut() {
            inner.reset_view(cx);
        }
    }

    pub fn is_light_on(&self) -> bool {
        self.borrow()
            .map(|inner| inner.is_light_on())
            .unwrap_or(false)
    }

    pub fn set_light_on(&self, cx: &mut Cx, on: bool) {
        if let Some(mut inner) = self.borrow_mut() {
            inner.set_light_on(cx, on);
        }
    }

    /// Aim the key light: azimuth and elevation in radians.
    pub fn set_light_angles(&self, cx: &mut Cx, yaw: f32, pitch: f32) {
        if let Some(mut inner) = self.borrow_mut() {
            inner.set_light_angles(cx, yaw, pitch);
        }
    }

    /// Point the camera without changing what it is framed on — for view
    /// presets (iso / front / side / top).
    pub fn set_view_angles(&self, cx: &mut Cx, yaw: f32, pitch: f32) {
        if let Some(mut inner) = self.borrow_mut() {
            inner.set_view_angles(cx, yaw, pitch);
        }
    }

    pub fn is_grid_visible(&self) -> bool {
        self.borrow().map(|i| i.show_grid).unwrap_or(false)
    }

    pub fn set_grid_visible(&self, cx: &mut Cx, on: bool) {
        if let Some(mut inner) = self.borrow_mut() {
            inner.show_grid = on;
            inner.area.redraw(cx);
        }
    }

    pub fn is_animating(&self) -> bool {
        self.borrow()
            .map(|inner| inner.is_animating())
            .unwrap_or(false)
    }

    pub fn set_animating(&self, cx: &mut Cx, on: bool) {
        if let Some(mut inner) = self.borrow_mut() {
            inner.set_animating(cx, on);
        }
    }
}

impl WidgetNode for RobotView {
    fn widget_uid(&self) -> WidgetUid {
        self.uid
    }

    fn walk(&mut self, _cx: &mut Cx) -> Walk {
        self.walk
    }

    fn area(&self) -> Area {
        self.area
    }

    fn redraw(&mut self, cx: &mut Cx) {
        self.area.redraw(cx);
    }

    fn visible(&self) -> bool {
        self.visible
    }

    fn set_visible(&mut self, cx: &mut Cx, visible: bool) {
        self.visible = visible;
        self.area.redraw(cx);
    }
}

impl Widget for RobotView {
    fn handle_event(&mut self, cx: &mut Cx, event: &Event, _scope: &mut Scope) {
        // a load can happen outside the event loop (DSL property, host call),
        // so publish its outcome on the next event the widget sees
        if self.last_action != RobotViewAction::None {
            let action = std::mem::take(&mut self.last_action);
            cx.widget_action(self.uid, action);
        }
        // pan: shift+drag, right-drag or middle-drag (XrCamera only orbits/zooms)
        // A late script re-apply (web: fires when resources finish loading)
        // resets #[rust] state — view_rect, camera viewport — after the last
        // draw. Self-heal: any event in that state forces a redraw, which
        // repopulates them; until then accept pointer input everywhere.
        if self.view_rect.size.x <= 1.0 {
            // state can be reset behind our back (web script re-apply);
            // self.area resets too, so redraw globally to repopulate
            cx.redraw_all();
        }
        let in_view = |abs: DVec2, rect: &Rect| rect.size.x <= 1.0 || rect.contains(abs);
        match event {
            // alt+drag moves the lamp — its own modifier, so plain drag keeps
            // orbiting and the joint keys keep working while the lamp is lit
            Event::MouseDown(fe)
                if in_view(fe.abs, &self.view_rect)
                    && fe.button.is_primary()
                    && fe.modifiers.alt =>
            {
                self.light_on = true;
                // put the sun under the cursor, then let the drag carry it
                self.aim_light_at(fe.abs);
                self.light_last_abs = Some(fe.abs);
                self.area.redraw(cx);
                return;
            }
            Event::MouseDown(fe)
                if in_view(fe.abs, &self.view_rect)
                    && ((fe.button.is_primary() && fe.modifiers.shift)
                        || fe.button.is_secondary()
                        || fe.button.is_middle()) =>
            {
                self.pan_last_abs = Some(fe.abs);
                return;
            }
            Event::MouseMove(fe) => {
                if let Some(last) = self.light_last_abs {
                    let delta = fe.abs - last;
                    self.light_last_abs = Some(fe.abs);
                    self.drag_light(delta);
                    self.area.redraw(cx);
                    return;
                }
                if let Some(last) = self.pan_last_abs {
                    let delta = fe.abs - last;
                    self.pan_last_abs = Some(fe.abs);
                    if self.view_rect.size.y <= 1.0 {
                        return; // rect not repopulated yet — no scale reference
                    }
                    let fov = (self.camera.fov_y as f32).to_radians() * 0.5;
                    let per_px =
                        2.0 * self.camera.distance * fov.tan() / (self.view_rect.size.y as f32);
                    self.pan_offset.x += delta.x as f32 * per_px;
                    self.pan_offset.y -= delta.y as f32 * per_px;
                    self.area.redraw(cx);
                    return;
                }
            }
            Event::MouseUp(_) => {
                self.pan_last_abs = None;
                self.light_last_abs = None;
            }
            Event::Scroll(fs)
                if self.view_rect.contains(fs.abs) && fs.scroll.x.abs() > fs.scroll.y.abs() =>
            {
                // trackpad horizontal two-finger drag orbits instead of zooming
                self.camera.orbit_yaw -= fs.scroll.x as f32 * 0.005;
                self.area.redraw(cx);
                return;
            }
            _ => (),
        }
        self.camera.handle_desktop_interaction(cx, event);

        if self.next_frame.is_event(event).is_some() {
            if self.animating {
                self.step_animation();
                self.next_frame = cx.new_next_frame();
                self.area.redraw(cx);
            }
        }

        if let Event::KeyDown(ke) = event {
            if !self.keyboard_controls
                || ke.modifiers.logo
                || ke.modifiers.control
                || ke.modifiers.alt
            {
                return;
            }
            match ke.key_code {
                KeyCode::ArrowLeft => {
                    if !self.movable.is_empty() {
                        self.selected =
                            (self.selected + self.movable.len() - 1) % self.movable.len();
                        self.area.redraw(cx);
                    }
                }
                KeyCode::ArrowRight => {
                    if !self.movable.is_empty() {
                        self.selected = (self.selected + 1) % self.movable.len();
                        self.area.redraw(cx);
                    }
                }
                KeyCode::ArrowUp => self.adjust_selected_joint(cx, 0.06),
                KeyCode::ArrowDown => self.adjust_selected_joint(cx, -0.06),
                KeyCode::KeyA => {
                    self.animating = !self.animating;
                    if self.animating {
                        self.next_frame = cx.new_next_frame();
                    }
                    self.area.redraw(cx);
                }
                KeyCode::KeyR => self.reset_pose(cx),
                _ => (),
            }
        }
    }

    fn draw_walk(&mut self, cx: &mut Cx2d, _scope: &mut Scope, walk: Walk) -> DrawStep {
        if !self.visible {
            return DrawStep::done();
        }
        let rect = cx.walk_turtle_with_area(&mut self.area, walk);
        if rect.size.x <= 1.0 || rect.size.y <= 1.0 {
            return DrawStep::done();
        }
        self.view_rect = rect;

        self.ensure_initialized(cx.cx);
        self.ensure_geometries(cx.cx);
        self.camera.set_desktop_viewport_rect(rect);
        // Supersample: makepad has no MSAA render targets (no sample count in
        // TextureFormat), so the offscreen 3D pass is rendered at SSAA_SCALE x
        // and the composite's bilinear fetch box-filters it back down. This is
        // the only antialiasing the robot's silhouette gets — without it the
        // STL edges crawl visibly while orbiting.
        self.pass.set_size(cx, rect.size * SSAA_SCALE);
        self.pass.set_color_texture(
            cx,
            &self.color_texture,
            DrawPassClearColor::ClearWith(vec4(0.0, 0.0, 0.0, 0.0)),
        );
        self.pass
            .set_depth_texture(cx, &self.depth_texture, DrawPassClearDepth::ClearWith(1.0));

        // Shadow map first: the lit pass samples it, so it has to be
        // rendered (and its own child pass closed) before we begin the main
        // one.
        if let Some(scene_state) = self.camera.desktop_scene_state(rect, cx.time()) {
            self.draw_shadow_pass(cx, scene_state);
        }

        cx.make_child_pass(&self.pass);
        cx.begin_pass(&self.pass, None);
        if let Some(scene_state) = self.camera.desktop_scene_state(rect, cx.time()) {
            set_pass_camera(cx.cx, &self.pass, &scene_state, self.pan_offset);
            let cx3d = &mut Cx3d::new(cx.cx);
            self.draw_scene(cx3d, scene_state);
        }
        cx.end_pass(&self.pass);

        self.draw_bg.set_scene_texture(&self.color_texture);
        self.draw_bg.draw_vars.set_texture(1, &self.depth_texture);
        // One texel of the SUPERSAMPLED target, which is what the depth
        // buffer is: sampling at composite resolution would step over a
        // whole SSAA block and read the wrong neighbour.
        let dw = (rect.size.x * SSAA_SCALE).max(1.0) as f32;
        let dh = (rect.size.y * SSAA_SCALE).max(1.0) as f32;
        let ao = std::env::var("URDF_AO")
            .ok()
            .and_then(|v| v.parse::<f32>().ok())
            .unwrap_or(0.35);
        let edge = std::env::var("URDF_EDGE")
            .ok()
            .and_then(|v| v.parse::<f32>().ok())
            .unwrap_or(0.30);
        self.draw_bg.edge_ao = vec4(1.0 / dw, 1.0 / dh, ao, edge);
        // camera basis for the directional sky dome in the composite shader
        if let Some(scene_state) = self.camera.desktop_scene_state(rect, cx.time()) {
            let inv = scene_state.view.invert();
            let tan_y = ((self.camera.fov_y as f32).to_radians() * 0.5).tan();
            let tan_x = tan_y * (rect.size.x / rect.size.y) as f32;
            self.draw_bg.cam_right = vec4(inv.v[0], inv.v[1], inv.v[2], tan_x);
            self.draw_bg.cam_up = vec4(inv.v[4], inv.v[5], inv.v[6], tan_y);
            self.draw_bg.cam_fwd = vec4(-inv.v[8], -inv.v[9], -inv.v[10], 0.0);
            // same basis for dragging the sun around in screen space
            self.cam_right = [inv.v[0], inv.v[1], inv.v[2]];
            self.cam_up = [inv.v[4], inv.v[5], inv.v[6]];
            self.cam_fwd = [-inv.v[8], -inv.v[9], -inv.v[10]];
            self.cam_tan_x = tan_x;
            self.cam_tan_y = tan_y;
            self.px_scale = 2.0 * tan_y / (rect.size.y as f32).max(1.0);
        }
        let l = self.light_vec();
        self.draw_bg.light_dir = vec4(l[0], l[1], l[2], if self.light_on { 1.0 } else { 0.0 });
        self.draw_bg.sky_horizon = self.sky_horizon;
        self.draw_bg.sky_zenith = self.sky_zenith;
        self.draw_bg.ground_color = self.ground_color;
        self.draw_bg.draw_abs(cx, rect);
        self.area = self.draw_bg.area();
        cx.set_pass_area(&self.pass, self.area);
        DrawStep::done()
    }
}
