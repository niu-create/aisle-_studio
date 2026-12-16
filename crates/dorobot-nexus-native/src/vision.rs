//! Pure-Rust onboard RGB computer vision, pinhole ray-plane 3D localization, dual-view table rim
//! triangulation, and 10-feature logistic wrist-carry estimation for Adora Nano.
//!
//! Replaces AISLE's Python OpenCV/SciPy perception modules (`nano_cameras.py`,
//! `nano_rgb_policy.py`, `nano_rgb_table.py`, `nano_grasp_estimator.py`, and
//! `nano_grasp_checkpoint.py`) with zero Python and zero OpenCV dependencies.

use std::collections::VecDeque;
use std::io;

use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

use crate::kinematics::{NanoKinematics, Transform3};

pub const DEFAULT_CAM_WIDTH: u32 = 480;
pub const DEFAULT_CAM_HEIGHT: u32 = 360;
pub const DEFAULT_FOV_Y_DEG: f64 = 70.0;
pub const BASE_FLOOR_Z_OFFSET_M: f64 = -0.036;

/// Canonical Adora Nano onboard RGB camera mounts matching `nano_cameras.py`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum OnboardCameraId {
    Head,
    LeftWrist,
    RightWrist,
}

impl OnboardCameraId {
    pub const ALL: [Self; 3] = [Self::Head, Self::LeftWrist, Self::RightWrist];

    pub fn name(self) -> &'static str {
        match self {
            Self::Head => "head",
            Self::LeftWrist => "left_wrist",
            Self::RightWrist => "right_wrist",
        }
    }

    pub fn parent_link(self) -> &'static str {
        match self {
            Self::Head => "head_tilt",
            Self::LeftWrist => "left_wrist_cam",
            Self::RightWrist => "right_wrist_cam",
        }
    }

    /// `(local_pos, local_forward, local_up)` in `parent_link` coordinates.
    pub fn nominal_mount(self) -> ([f64; 3], [f64; 3], [f64; 3]) {
        match self {
            Self::Head => ([0.03, 0.018, 0.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]),
            Self::LeftWrist => ([0.073, 0.0, 0.0], [1.0, 0.0, 1.0], [0.0, 0.0, -1.0]),
            Self::RightWrist => ([0.073, 0.0, 0.0], [1.0, 0.0, 1.0], [0.0, 0.0, -1.0]),
        }
    }

    /// OpenGL camera frame (`+X right`, `+Y up`, `-Z forward`) expressed in `parent_link`.
    pub fn link_from_camera_gl(self) -> Transform3 {
        let (pos, fwd_raw, up_hint) = self.nominal_mount();
        let fwd = norm3(fwd_raw);
        let right = norm3(cross3(fwd, up_hint));
        let up = cross3(right, fwd);
        // Columns of rotation matrix are `[right, up, -fwd]`.
        let rot = [
            [right[0], up[0], -fwd[0]],
            [right[1], up[1], -fwd[1]],
            [right[2], up[2], -fwd[2]],
        ];
        Transform3 { pos, rot }
    }

    /// Computes `base_from_camera_gl` strictly from measured joint encoders via URDF FK.
    pub fn base_from_camera_gl(self, kin: &NanoKinematics, encoders: &[f64]) -> io::Result<Transform3> {
        let link_tf = kin.fk(self.parent_link(), encoders)?;
        Ok(link_tf.mul(&self.link_from_camera_gl()))
    }

    pub fn intrinsics_json(width: u32, height: u32, fov_y_deg: f64) -> Value {
        let f = focal_px(height, fov_y_deg);
        let cx = width as f64 * 0.5;
        let cy = height as f64 * 0.5;
        json!([
            [f, 0.0, cx],
            [0.0, f, cy],
            [0.0, 0.0, 1.0]
        ])
    }

    pub fn spec_json(
        self,
        kin: &NanoKinematics,
        encoders: &[f64],
        width: u32,
        height: u32,
        fov_y_deg: f64,
    ) -> Value {
        let link_from_cam = self.link_from_camera_gl();
        let base_from_cam = self.base_from_camera_gl(kin, encoders).ok();
        json!({
            "name": self.name(),
            "parent_link": self.parent_link(),
            "resolution": [width, height],
            "vertical_fov_deg": fov_y_deg,
            "intrinsics": Self::intrinsics_json(width, height, fov_y_deg),
            "link_from_camera_gl": tf_to_mat4(&link_from_cam),
            "base_from_camera_gl": base_from_cam.as_ref().map(tf_to_mat4),
            "camera_convention": "OpenGL: +X right, +Y up, -Z forward",
        })
    }
}

pub fn focal_px(height: u32, fov_y_deg: f64) -> f64 {
    (height as f64 * 0.5) / (fov_y_deg.to_radians() * 0.5).tan()
}

pub fn tf_to_mat4(tf: &Transform3) -> [[f64; 4]; 4] {
    [
        [tf.rot[0][0], tf.rot[0][1], tf.rot[0][2], tf.pos[0]],
        [tf.rot[1][0], tf.rot[1][1], tf.rot[1][2], tf.pos[1]],
        [tf.rot[2][0], tf.rot[2][1], tf.rot[2][2], tf.pos[2]],
        [0.0, 0.0, 0.0, 1.0],
    ]
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum TargetColor {
    Red,
    Green,
    Blue,
    Yellow,
    Orange,
    Cyan,
    Purple,
}

impl TargetColor {
    pub fn parse(s: &str) -> Option<Self> {
        let lower = s.trim().to_ascii_lowercase();
        if lower.contains("red") || lower.contains("红") {
            Some(Self::Red)
        } else if lower.contains("green") || lower.contains("绿") {
            Some(Self::Green)
        } else if lower.contains("blue") || lower.contains("蓝") {
            Some(Self::Blue)
        } else if lower.contains("yellow") || lower.contains("黄") {
            Some(Self::Yellow)
        } else if lower.contains("orange") || lower.contains("橙") {
            Some(Self::Orange)
        } else if lower.contains("cyan") || lower.contains("teal") || lower.contains("青") {
            Some(Self::Cyan)
        } else if lower.contains("purple") || lower.contains("magenta") || lower.contains("紫") {
            Some(Self::Purple)
        } else {
            None
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Red => "red",
            Self::Green => "green",
            Self::Blue => "blue",
            Self::Yellow => "yellow",
            Self::Orange => "orange",
            Self::Cyan => "cyan",
            Self::Purple => "purple",
        }
    }

    /// Channel dominance test matching `nano_rgb_policy.py::detect` for RGB plus clean
    /// separation for extended target colors (Yellow/Orange/Cyan/Purple) against oak wood tables,
    /// slate floors, and Nano's orange covers.
    #[inline]
    pub fn matches_rgb(self, r: u8, g: u8, b: u8) -> bool {
        let (rf, gf, bf) = (r as f32, g as f32, b as f32);
        match self {
            Self::Red => rf > 75.0 && rf > gf * 1.4 + 15.0 && rf > bf * 1.4 + 15.0,
            Self::Green => gf > 75.0 && gf > rf * 1.4 + 15.0 && gf > bf * 1.4 + 15.0,
            Self::Blue => bf > 75.0 && bf > rf * 1.4 + 15.0 && bf > gf * 1.4 + 15.0,
            // Separates vivid yellow (#F5D818) from warm oak (#C89B6E where g/b ~ 1.41) and
            // Nano orange covers (r - g > 90).
            Self::Yellow => {
                rf > 115.0
                    && gf > 105.0
                    && (rf - gf).abs() < 55.0
                    && rf > bf * 1.80 + 30.0
                    && gf > bf * 1.65 + 25.0
            }
            Self::Orange => {
                rf > 140.0
                    && gf > 65.0
                    && gf < rf * 0.78
                    && rf > bf * 2.2 + 30.0
                    && gf > bf * 1.5 + 15.0
            }
            Self::Cyan => {
                gf > 95.0
                    && bf > 105.0
                    && gf > rf * 1.45 + 20.0
                    && bf > rf * 1.55 + 20.0
            }
            Self::Purple => {
                rf > 85.0
                    && bf > 95.0
                    && rf > gf * 1.35 + 15.0
                    && bf > gf * 1.45 + 15.0
            }
        }
    }
}

/// A connected color blob detected in an RGB image.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ColorBlob {
    pub centroid_px: [f64; 2],
    pub area_px: usize,
    pub bbox_px: [u32; 4], // [min_x, min_y, max_x, max_y]
}

/// 8-connected components detector over a binary mask (`w * h`).
pub fn connected_components(mask: &[bool], w: u32, h: u32, min_area: usize) -> Vec<ColorBlob> {
    let wu = w as usize;
    let hu = h as usize;
    if mask.len() != wu * hu {
        return Vec::new();
    }
    let mut visited = vec![false; wu * hu];
    let mut queue = VecDeque::new();
    let mut blobs = Vec::new();

    for y in 0..hu {
        for x in 0..wu {
            let start = y * wu + x;
            if !mask[start] || visited[start] {
                continue;
            }
            visited[start] = true;
            queue.clear();
            queue.push_back((x, y));

            let mut area = 0usize;
            let mut sum_x = 0.0f64;
            let mut sum_y = 0.0f64;
            let mut min_x = x;
            let mut min_y = y;
            let mut max_x = x;
            let mut max_y = y;

            while let Some((cx, cy)) = queue.pop_front() {
                area += 1;
                sum_x += cx as f64;
                sum_y += cy as f64;
                min_x = min_x.min(cx);
                min_y = min_y.min(cy);
                max_x = max_x.max(cx);
                max_y = max_y.max(cy);

                let x0 = cx.saturating_sub(1);
                let x1 = (cx + 1).min(wu - 1);
                let y0 = cy.saturating_sub(1);
                let y1 = (cy + 1).min(hu - 1);
                for ny in y0..=y1 {
                    let row = ny * wu;
                    for nx in x0..=x1 {
                        let ni = row + nx;
                        if mask[ni] && !visited[ni] {
                            visited[ni] = true;
                            queue.push_back((nx, ny));
                        }
                    }
                }
            }

            if area >= min_area {
                blobs.push(ColorBlob {
                    centroid_px: [sum_x / area as f64, sum_y / area as f64],
                    area_px: area,
                    bbox_px: [min_x as u32, min_y as u32, max_x as u32, max_y as u32],
                });
            }
        }
    }

    blobs.sort_by(|a, b| b.area_px.cmp(&a.area_px));
    blobs
}

/// Detects all color blobs matching `color` in an RGB24 buffer (`w * h * 3`).
pub fn detect_color_blobs(
    rgb: &[u8],
    w: u32,
    h: u32,
    color: TargetColor,
    min_area: usize,
) -> Vec<ColorBlob> {
    let n = (w as usize) * (h as usize);
    if rgb.len() < n * 3 {
        return Vec::new();
    }
    let mut mask = vec![false; n];
    for i in 0..n {
        let p = i * 3;
        mask[i] = color.matches_rgb(rgb[p], rgb[p + 1], rgb[p + 2]);
    }
    connected_components(&mask, w, h, min_area)
}

/// Back-projects pixel `(u, v)` through an OpenGL pinhole camera into a unit ray in `base_link`
/// and intersects it with horizontal plane `z = plane_z_in_base`.
pub fn intersect_pixel_with_z_plane(
    u: f64,
    v: f64,
    w: u32,
    h: u32,
    fov_y_deg: f64,
    base_from_cam_gl: &Transform3,
    plane_z_in_base: f64,
) -> Option<[f64; 2]> {
    let f = focal_px(h, fov_y_deg);
    let cx = w as f64 * 0.5;
    let cy = h as f64 * 0.5;
    // OpenGL camera convention: +X right, +Y up (so -dy), -Z forward into the scene.
    let ray_cam = norm3([(u - cx) / f, -(v - cy) / f, -1.0]);
    let ray_base = base_from_cam_gl.rotate_vec(ray_cam);
    if ray_base[2].abs() < 1e-6 {
        return None;
    }
    let t = (plane_z_in_base - base_from_cam_gl.pos[2]) / ray_base[2];
    if !t.is_finite() || t <= 0.02 || t > 6.0 {
        return None;
    }
    Some([
        base_from_cam_gl.pos[0] + ray_base[0] * t,
        base_from_cam_gl.pos[1] + ray_base[1] * t,
    ])
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct CubeObservation {
    pub camera: String,
    pub color: String,
    pub base_xy_m: [f64; 2],
    pub distance_m: f64,
    pub bearing_rad: f64,
    pub centroid_px: [f64; 2],
    pub area_px: usize,
}

/// Localizes a colored cube resting on a known horizontal plane (`plane_z_in_base`) from one
/// calibrated onboard camera frame using ONLY RGB pixels and joint encoders.
pub fn detect_cube_in_camera(
    cam: OnboardCameraId,
    rgb: &[u8],
    w: u32,
    h: u32,
    fov_y_deg: f64,
    kin: &NanoKinematics,
    encoders: &[f64],
    color: TargetColor,
    cube_center_z_base: f64,
    min_area_px: usize,
) -> Vec<CubeObservation> {
    let Ok(base_from_cam) = cam.base_from_camera_gl(kin, encoders) else {
        return Vec::new();
    };
    let blobs = detect_color_blobs(rgb, w, h, color, min_area_px);
    let mut out = Vec::new();
    for blob in blobs {
        if let Some(xy) = intersect_pixel_with_z_plane(
            blob.centroid_px[0],
            blob.centroid_px[1],
            w,
            h,
            fov_y_deg,
            &base_from_cam,
            cube_center_z_base,
        ) {
            let dist = (xy[0] * xy[0] + xy[1] * xy[1]).sqrt();
            if dist < 0.08 || dist > 4.5 {
                continue;
            }
            out.push(CubeObservation {
                camera: cam.name().to_owned(),
                color: color.name().to_owned(),
                base_xy_m: xy,
                distance_m: dist,
                bearing_rad: xy[1].atan2(xy[0]),
                centroid_px: blob.centroid_px,
                area_px: blob.area_px,
            });
        }
    }
    out
}

/// Multi-camera cube localization consensus matching AISLE's `all-views-unique-v1` and
/// `wrist-agreement-v1` association rules.
pub fn fuse_cube_observations(
    per_camera: &[(OnboardCameraId, Vec<CubeObservation>)],
    wrist_agreement: bool,
) -> Option<CubeObservation> {
    let wrist_unique = per_camera
        .iter()
        .find(|(c, obs)| *c == OnboardCameraId::LeftWrist && obs.len() == 1)
        .map(|(_, obs)| obs[0].clone());

    let mut accepted: Vec<CubeObservation> = Vec::new();
    for (_, obs) in per_camera {
        if obs.is_empty() {
            continue;
        }
        if obs.len() == 1 {
            accepted.push(obs[0].clone());
        } else if wrist_agreement {
            if let Some(ref wref) = wrist_unique {
                let matching: Vec<_> = obs
                    .iter()
                    .filter(|o| {
                        let dx = o.base_xy_m[0] - wref.base_xy_m[0];
                        let dy = o.base_xy_m[1] - wref.base_xy_m[1];
                        (dx * dx + dy * dy).sqrt() <= 0.045
                    })
                    .cloned()
                    .collect();
                if matching.len() == 1 {
                    accepted.push(matching[0].clone());
                } else {
                    return None;
                }
            } else {
                return None;
            }
        } else {
            return None;
        }
    }

    if accepted.is_empty() {
        return None;
    }
    // Median across agreeing cameras (prefer largest area metadata).
    let mut xs: Vec<f64> = accepted.iter().map(|o| o.base_xy_m[0]).collect();
    let mut ys: Vec<f64> = accepted.iter().map(|o| o.base_xy_m[1]).collect();
    xs.sort_by(|a, b| a.total_cmp(b));
    ys.sort_by(|a, b| a.total_cmp(b));
    let mid = xs.len() / 2;
    let mx = if xs.len() % 2 == 1 {
        xs[mid]
    } else {
        0.5 * (xs[mid - 1] + xs[mid])
    };
    let my = if ys.len() % 2 == 1 {
        ys[mid]
    } else {
        0.5 * (ys[mid - 1] + ys[mid])
    };
    let best = accepted
        .iter()
        .max_by_key(|o| o.area_px)
        .cloned()
        .unwrap();
    Some(CubeObservation {
        camera: if accepted.len() > 1 {
            "fused".to_owned()
        } else {
            best.camera
        },
        color: best.color,
        base_xy_m: [mx, my],
        distance_m: (mx * mx + my * my).sqrt(),
        bearing_rad: my.atan2(mx),
        centroid_px: best.centroid_px,
        area_px: best.area_px,
    })
}

/// Richer onboard RGB object observation including pixel bounding box and monocular pinhole
/// physical width estimate (enables distinguishing graspable 4 cm cubes from non-graspable 12 cm
/// crates purely from onboard RGB pixels + joint encoders).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ObjectObservation {
    pub camera: String,
    pub color: String,
    pub base_xy_m: [f64; 2],
    pub distance_m: f64,
    pub bearing_rad: f64,
    pub centroid_px: [f64; 2],
    pub bbox_px: [u32; 4],
    pub area_px: usize,
    pub estimated_width_m: f64,
}

/// Detects colored objects in one onboard camera, estimating both 3D floor-plane `(x, y)` in
/// `base_link` and apparent physical width `estimated_width_m` from pinhole geometry.
#[allow(clippy::too_many_arguments)]
pub fn detect_objects_in_camera(
    cam: OnboardCameraId,
    rgb: &[u8],
    w: u32,
    h: u32,
    fov_y_deg: f64,
    kin: &NanoKinematics,
    encoders: &[f64],
    color: TargetColor,
    center_z_base: f64,
    min_area_px: usize,
) -> Vec<ObjectObservation> {
    let Ok(base_from_cam) = cam.base_from_camera_gl(kin, encoders) else {
        return Vec::new();
    };
    let clean_buf: Vec<u8>;
    let src: &[u8] = if color == TargetColor::Red {
        // Mask Nano's own orange covers from red blob detection.
        let mut clean = rgb.to_vec();
        for p in clean.chunks_exact_mut(3) {
            if p[1] as f32 > 1.35 * p[2] as f32 + 4.0 {
                p.fill(0);
            }
        }
        clean_buf = clean;
        &clean_buf
    } else {
        rgb
    };
    let f = focal_px(h, fov_y_deg);
    let blobs = detect_color_blobs(src, w, h, color, min_area_px);
    let mut out = Vec::new();
    for blob in blobs {
        if let Some(xy) = intersect_pixel_with_z_plane(
            blob.centroid_px[0],
            blob.centroid_px[1],
            w,
            h,
            fov_y_deg,
            &base_from_cam,
            center_z_base,
        ) {
            let dist = (xy[0] * xy[0] + xy[1] * xy[1]).sqrt();
            if dist < 0.08 || dist > 4.5 {
                continue;
            }
            let obj_pt = [xy[0], xy[1], center_z_base];
            let cam_dist = norm3_len(sub3(obj_pt, base_from_cam.pos));
            let bbox_w_px = (blob.bbox_px[2].saturating_sub(blob.bbox_px[0]) + 1) as f64;
            let estimated_width_m = (bbox_w_px / f) * cam_dist;
            out.push(ObjectObservation {
                camera: cam.name().to_owned(),
                color: color.name().to_owned(),
                base_xy_m: xy,
                distance_m: dist,
                bearing_rad: xy[1].atan2(xy[0]),
                centroid_px: blob.centroid_px,
                bbox_px: blob.bbox_px,
                area_px: blob.area_px,
                estimated_width_m,
            });
        }
    }
    out
}

/// Fuses multi-camera `ObjectObservation`s with the same consensus rules as
/// `fuse_cube_observations`, preserving `bbox_px` and median `estimated_width_m`.
pub fn fuse_object_observations(
    per_camera: &[(OnboardCameraId, Vec<ObjectObservation>)],
    wrist_agreement: bool,
) -> Option<ObjectObservation> {
    let wrist_unique = per_camera
        .iter()
        .find(|(c, obs)| *c == OnboardCameraId::LeftWrist && obs.len() == 1)
        .map(|(_, obs)| obs[0].clone());

    let mut accepted: Vec<ObjectObservation> = Vec::new();
    for (_, obs) in per_camera {
        if obs.is_empty() {
            continue;
        }
        if obs.len() == 1 {
            accepted.push(obs[0].clone());
        } else if wrist_agreement {
            if let Some(ref wref) = wrist_unique {
                let matching: Vec<_> = obs
                    .iter()
                    .filter(|o| {
                        let dx = o.base_xy_m[0] - wref.base_xy_m[0];
                        let dy = o.base_xy_m[1] - wref.base_xy_m[1];
                        (dx * dx + dy * dy).sqrt() <= 0.055
                    })
                    .cloned()
                    .collect();
                if matching.len() == 1 {
                    accepted.push(matching[0].clone());
                } else {
                    return None;
                }
            } else {
                // Fall back to largest blob in head camera when multiple distinct fragments appear
                // (e.g., partial occlusion behind a wall edge) only if head has a clear dominant blob.
                continue;
            }
        } else {
            return None;
        }
    }

    if accepted.is_empty() {
        // If head saw a clear dominant blob while another camera saw noise, use head's largest blob.
        if let Some((_, head_obs)) = per_camera.iter().find(|(c, _)| *c == OnboardCameraId::Head) {
            if let Some(best) = head_obs.first() {
                return Some(best.clone());
            }
        }
        return None;
    }

    let mut xs: Vec<f64> = accepted.iter().map(|o| o.base_xy_m[0]).collect();
    let mut ys: Vec<f64> = accepted.iter().map(|o| o.base_xy_m[1]).collect();
    let mut ws: Vec<f64> = accepted.iter().map(|o| o.estimated_width_m).collect();
    xs.sort_by(|a, b| a.total_cmp(b));
    ys.sort_by(|a, b| a.total_cmp(b));
    ws.sort_by(|a, b| a.total_cmp(b));
    let mid = xs.len() / 2;
    let mx = if xs.len() % 2 == 1 {
        xs[mid]
    } else {
        0.5 * (xs[mid - 1] + xs[mid])
    };
    let my = if ys.len() % 2 == 1 {
        ys[mid]
    } else {
        0.5 * (ys[mid - 1] + ys[mid])
    };
    let mw = if ws.len() % 2 == 1 {
        ws[mid]
    } else {
        0.5 * (ws[mid - 1] + ws[mid])
    };
    let best = accepted
        .iter()
        .max_by_key(|o| o.area_px)
        .cloned()
        .unwrap();
    Some(ObjectObservation {
        camera: if accepted.len() > 1 {
            "fused".to_owned()
        } else {
            best.camera
        },
        color: best.color,
        base_xy_m: [mx, my],
        distance_m: (mx * mx + my * my).sqrt(),
        bearing_rad: my.atan2(mx),
        centroid_px: best.centroid_px,
        bbox_px: best.bbox_px,
        area_px: best.area_px,
        estimated_width_m: mw,
    })
}

/// Pure onboard RGB floor-boundary obstacle clearance in one angular sector of the head camera.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ObstacleSector {
    pub name: String,
    pub angle_deg: f64,
    pub min_dist_m: f64,
    pub nearest_xy_base: Option<[f64; 2]>,
    pub blocked_within_060m: bool,
}

#[inline]
fn is_studio_floor_pixel(r: u8, g: u8, b: u8) -> bool {
    let (ri, gi, bi) = (r as i32, g as i32, b as i32);
    // Studio floor in `render_onboard_camera_rgb` is neutral dark slate [56, 64, 78] modulated by
    // directional lighting/shadow, and light studio slabs have low saturation (max - min <= 28).
    let max_c = ri.max(gi).max(bi);
    let min_c = ri.min(gi).min(bi);
    let sat = max_c - min_c;
    (28..=98).contains(&ri)
        && (34..=108).contains(&gi)
        && (44..=122).contains(&bi)
        && bi >= gi - 2
        && gi >= ri - 2
        && sat <= 34
}

/// Scans 5 angular sectors across the onboard head camera RGB image, back-projecting vertical
/// columns from bottom upward onto the floor plane (`z = BASE_FLOOR_Z_OFFSET_M`) to estimate
/// floor-plane clearance to the nearest non-floor obstacle strictly from RGB pixels + encoders.
pub fn scan_floor_clearance_sectors(
    rgb: &[u8],
    w: u32,
    h: u32,
    fov_y_deg: f64,
    base_from_cam: &Transform3,
) -> Vec<ObstacleSector> {
    let wu = w as usize;
    let hu = h as usize;
    if rgb.len() < wu * hu * 3 || w < 20 || h < 20 {
        return Vec::new();
    }
    let sector_defs: [(&str, f64, f64, f64); 5] = [
        ("far_left", 28.0, 0.04, 0.22),
        ("left", 14.0, 0.22, 0.40),
        ("center", 0.0, 0.40, 0.60),
        ("right", -14.0, 0.60, 0.78),
        ("far_right", -28.0, 0.78, 0.96),
    ];
    let mut out = Vec::with_capacity(5);
    for (name, angle_deg, f0, f1) in sector_defs {
        let x0 = ((w as f64 * f0) as u32).min(w - 1);
        let x1 = ((w as f64 * f1) as u32).clamp(x0 + 1, w);
        let mut best_dist = 3.0f64;
        let mut best_xy: Option<[f64; 2]> = None;

        // Sample every 6th column in the sector.
        let mut x = x0;
        while x < x1 {
            let mut run = 0usize;
            let mut hit_v: Option<u32> = None;
            // Scan bottom-up, skipping the bottom 6% where chassis/arm edges can intrude.
            let y_start = (h as f64 * 0.92) as u32;
            let y_end = (h as f64 * 0.22) as u32;
            for y in (y_end..=y_start).rev() {
                let Some(xy) = intersect_pixel_with_z_plane(
                    x as f64 + 0.5,
                    y as f64 + 0.5,
                    w,
                    h,
                    fov_y_deg,
                    base_from_cam,
                    BASE_FLOOR_Z_OFFSET_M,
                ) else {
                    continue;
                };
                let d = (xy[0] * xy[0] + xy[1] * xy[1]).sqrt();
                if d < 0.38 || d > 3.0 {
                    continue;
                }
                let idx = (y as usize * wu + x as usize) * 3;
                let (r, g, b) = (rgb[idx], rgb[idx + 1], rgb[idx + 2]);
                if is_studio_floor_pixel(r, g, b) {
                    run = 0;
                } else {
                    run += 1;
                    if run == 5 {
                        hit_v = Some(y + 4);
                        break;
                    }
                }
            }
            if let Some(vy) = hit_v {
                if let Some(xy) = intersect_pixel_with_z_plane(
                    x as f64 + 0.5,
                    vy as f64 + 0.5,
                    w,
                    h,
                    fov_y_deg,
                    base_from_cam,
                    BASE_FLOOR_Z_OFFSET_M,
                ) {
                    let d = (xy[0] * xy[0] + xy[1] * xy[1]).sqrt();
                    if d >= 0.30 && d < best_dist {
                        best_dist = d;
                        best_xy = Some(xy);
                    }
                }
            }
            x += 6;
        }
        out.push(ObstacleSector {
            name: name.to_owned(),
            angle_deg,
            min_dist_m: (best_dist * 1000.0).round() / 1000.0,
            nearest_xy_base: best_xy,
            blocked_within_060m: best_dist < 0.60,
        });
    }
    out
}

/// OpenCV-compatible RGB24 -> HSV (`H in 0..=179`, `S in 0..=255`, `V in 0..=255`).
#[inline]
pub fn rgb_to_hsv_u8(r: u8, g: u8, b: u8) -> [u8; 3] {
    let rf = r as f32 / 255.0;
    let gf = g as f32 / 255.0;
    let bf = b as f32 / 255.0;
    let max_c = rf.max(gf).max(bf);
    let min_c = rf.min(gf).min(bf);
    let delta = max_c - min_c;

    let v = (max_c * 255.0).round().clamp(0.0, 255.0) as u8;
    let s = if max_c > 1e-6 {
        ((delta / max_c) * 255.0).round().clamp(0.0, 255.0) as u8
    } else {
        0
    };
    let h_deg = if delta <= 1e-6 {
        0.0
    } else if (max_c - rf).abs() <= 1e-6 {
        60.0 * (((gf - bf) / delta).rem_euclid(6.0))
    } else if (max_c - gf).abs() <= 1e-6 {
        60.0 * (((bf - rf) / delta) + 2.0)
    } else {
        60.0 * (((rf - gf) / delta) + 4.0)
    };
    let h = (h_deg * 0.5).round().rem_euclid(180.0) as u8;
    [h, s, v]
}

/// Fuse the three calibrated views of a cube resting on the floor.
pub fn detect_cubes_onboard(
    frames: &[Vec<u8>; 3],
    kin: &NanoKinematics,
    encoders: &[f64],
    color: TargetColor,
    width_m: f64,
    base_z: f64,
) -> Option<CubeObservation> {
    let observations: Vec<_> = OnboardCameraId::ALL
        .into_iter()
        .zip(frames)
        .map(|(cam, rgb)| {
            let mut clean = rgb.clone();
            if color == TargetColor::Red {
                // Nano's orange covers also pass a simple red-channel dominance test.
                for p in clean.chunks_exact_mut(3) {
                    if p[1] as f32 > 1.35 * p[2] as f32 + 4.0 {
                        p.fill(0);
                    }
                }
            }
            let obs = detect_cube_in_camera(
                cam,
                &clean,
                DEFAULT_CAM_WIDTH,
                DEFAULT_CAM_HEIGHT,
                DEFAULT_FOV_Y_DEG,
                kin,
                encoders,
                color,
                width_m / 2.0 - base_z,
                16,
            );
            (cam, obs)
        })
        .collect();
    fuse_cube_observations(&observations, true)
}

/// Fit the horizontal square visible on top of the target blob. The fitted edges give a
/// grasp yaw modulo a quarter turn. Reject partial faces that do not span the calibrated cube.
pub fn cube_top_pose(
    rgb: &[u8],
    cam: &Transform3,
    color: TargetColor,
    side: f64,
    expected: [f64; 3],
) -> Option<([f64; 3], f64)> {
    let f = focal_px(DEFAULT_CAM_HEIGHT, DEFAULT_FOV_Y_DEG);
    let center = cam.inverse_transform_point(expected);
    if center[2] >= -0.05 {
        return None;
    }
    let u = DEFAULT_CAM_WIDTH as f64 / 2.0 - center[0] * f / center[2];
    let v = DEFAULT_CAM_HEIGHT as f64 / 2.0 + center[1] * f / center[2];
    let radius = side * f / (-center[2]) * 1.3 + 4.0;
    let mut samples = Vec::new();
    for y in ((v - radius).max(0.0) as u32)..((v + radius).min(DEFAULT_CAM_HEIGHT as f64) as u32) {
        for x in ((u - radius).max(0.0) as u32)..((u + radius).min(DEFAULT_CAM_WIDTH as f64) as u32)
        {
            let i = ((y * DEFAULT_CAM_WIDTH + x) * 3) as usize;
            let &[r, g, b] = rgb.get(i..i + 3)? else {
                return None;
            };
            if color.matches_rgb(r, g, b)
                && (color != TargetColor::Red || g as f32 <= 1.35 * b as f32 + 4.0)
            {
                samples.push((x, y, r.max(g).max(b)));
            }
        }
    }
    let bright = samples.iter().map(|p| p.2).max()?;
    let points: Vec<_> = samples
        .iter()
        .filter(|p| p.2 as f64 >= bright as f64 * 0.93)
        .filter_map(|&(x, y, _)| {
            intersect_pixel_with_z_plane(
                x as f64 + 0.5,
                y as f64 + 0.5,
                DEFAULT_CAM_WIDTH,
                DEFAULT_CAM_HEIGHT,
                DEFAULT_FOV_Y_DEG,
                cam,
                side,
            )
        })
        .collect();
    if points.len() < 12 {
        return None;
    }
    let mut best_area = f64::INFINITY;
    let mut best = None;
    for degree in -45..45 {
        let yaw = (degree as f64).to_radians();
        let (sn, cs) = yaw.sin_cos();
        let mut lo = [f64::INFINITY; 2];
        let mut hi = [f64::NEG_INFINITY; 2];
        for [x, y] in &points {
            for (i, d) in [cs * x + sn * y, -sn * x + cs * y].into_iter().enumerate() {
                lo[i] = lo[i].min(d);
                hi[i] = hi[i].max(d);
            }
        }
        let width = hi[0] - lo[0];
        let depth = hi[1] - lo[1];
        if width * depth >= best_area {
            continue;
        }
        best_area = width * depth;
        let (a, b) = ((lo[0] + hi[0]) * 0.5, (lo[1] + hi[1]) * 0.5);
        best = ([width, depth]
            .iter()
            .all(|d| (0.72 * side..1.18 * side).contains(d)))
        .then_some(([cs * a - sn * b, sn * a + cs * b, side * 0.5], yaw));
    }
    best
}

/// Confirm the lifted cube in the left wrist aperture using the configured classifier.
pub fn check_wrist_carry(
    rgb: &[u8],
    color: TargetColor,
    grip: f64,
    roll: f64,
    checkpoint: Option<&GraspCheckpoint>,
) -> (bool, [f64; 10]) {
    let legacy = checkpoint.is_some_and(|ck| ck.features == LEGACY_GRASP_FEATURES);
    let features = carry_features(
        rgb,
        DEFAULT_CAM_WIDTH,
        DEFAULT_CAM_HEIGHT,
        color,
        grip,
        roll,
        legacy,
    );
    let held = checkpoint.map_or_else(
        || heuristic_held_in_jaws(&features),
        |ck| predict_grasp_checkpoint(ck, &features).0,
    );
    (held, features)
}

/// Recover the front rim of a floor-supported wooden plinth from its visible vertical face.
/// Back-project the lower silhouette to the floor. Intersect rays through the upper edge
/// of the same shaded face with the resulting vertical plane.
pub fn detect_table_edge(
    rgb: &[u8],
    w: u32,
    h: u32,
    fov: f64,
    cam: &Transform3,
) -> Option<([f64; 2], [f64; 2], f64)> {
    let pixel = |x: u32, y: u32| {
        let i = ((y * w + x) * 3) as usize;
        [rgb[i], rgb[i + 1], rgb[i + 2]]
    };
    let wood = |[r, g, b]: [u8; 3]| {
        let [h, s, v] = rgb_to_hsv_u8(r, g, b);
        (8..=34).contains(&h) && s >= 45 && v >= 55
    };
    if w < 5 || h < 5 || rgb.len() != w as usize * h as usize * 3 {
        return None;
    }
    let mut samples = Vec::new();
    for x in (2..w - 2).step_by(3) {
        let Some(y) = (2..h - 2).rev().find(|&y| wood(pixel(x, y))) else {
            continue;
        };
        if y >= h - 4 {
            continue;
        }
        let Some(bottom) = intersect_pixel_with_z_plane(x as f64, y as f64, w, h, fov, cam, 0.0)
        else {
            continue;
        };
        let shade = pixel(x, y.saturating_sub(2));
        let mut top = y.saturating_sub(2);
        while top > 1
            && pixel(x, top)
                .iter()
                .zip(shade)
                .all(|(&a, b)| a.abs_diff(b) < 12)
        {
            top -= 1
        }
        if y - top < 10 || top < 2 {
            continue;
        }
        let ray = cam.rotate_vec([
            (x as f64 - w as f64 / 2.0) / focal_px(h, fov),
            -(top as f64 - h as f64 / 2.0) / focal_px(h, fov),
            -1.,
        ]);
        samples.push((bottom, ray));
    }
    // Fit the longest contiguous visible face, excluding clipped floor silhouettes.
    let mut best = None;
    let mut best_count = 0;
    for (i, (a, _)) in samples.iter().enumerate().step_by(3) {
        for (b, _) in samples.iter().skip(i + 10).step_by(5) {
            let len = (a[0] - b[0]).hypot(a[1] - b[1]);
            if len < 0.22 {
                continue;
            }
            let mut n = [(a[1] - b[1]) / len, (b[0] - a[0]) / len];
            let mut d = (a[0] - cam.pos[0]) * n[0] + (a[1] - cam.pos[1]) * n[1];
            if d < 0. {
                n = n.map(|v| -v);
                d = -d;
            }
            if !(0.32..3.5).contains(&d) {
                continue;
            }
            let mut points = Vec::new();
            for (q, ray) in &samples {
                if ((q[0] - a[0]) * n[0] + (q[1] - a[1]) * n[1]).abs() > 0.007 {
                    continue;
                }
                let t = d / (ray[0] * n[0] + ray[1] * n[1]);
                let z = cam.pos[2] + t * ray[2];
                if t > 0. && (0.15..0.75).contains(&z) {
                    points.push((*q, z))
                }
            }
            if points.len() > best_count.max(19) {
                let mid = points[points.len() / 2].0;
                points.sort_by(|a, b| a.1.total_cmp(&b.1));
                best_count = points.len();
                best = Some((mid, n, points[points.len() / 2].1));
            }
        }
    }
    best
}

/// Table edge estimate triangulated from two onboard RGB cameras (`head` + `right_wrist`).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct TableEdgeObservation {
    pub distance_m: f64,
    pub height_m: f64,
    pub normal: [f64; 2],
    pub along: [f64; 2],
    pub span_m: [f64; 2],
}

/// Detects warm wood/tabletop pixels in HSV (`H in 8..=34, S >= 45, V >= 55`), extracts the
/// upper rim edge in two views, and triangulates the 3D rim line by intersecting the two viewing
/// planes in `base_link` coordinates.
pub fn triangulate_table_edge(
    view1: (&[u8], u32, u32, f64, &Transform3),
    view2: (&[u8], u32, u32, f64, &Transform3),
) -> Option<TableEdgeObservation> {
    let plane_of = |rgb: &[u8], w: u32, h: u32, fov: f64, tf: &Transform3| -> Option<([f64; 3], Vec<[f64; 3]>)> {
        let wu = w as usize;
        let hu = h as usize;
        if rgb.len() < wu * hu * 3 {
            return None;
        }
        let mut mask = vec![false; wu * hu];
        for i in 0..(wu * hu) {
            let p = i * 3;
            let [hh, ss, vv] = rgb_to_hsv_u8(rgb[p], rgb[p + 1], rgb[p + 2]);
            // Warm wood / oak / tan tabletop hue band
            mask[i] = (8..=34).contains(&hh) && ss >= 45 && vv >= 55;
        }
        let blobs = connected_components(&mask, w, h, 350);
        let main = blobs.first()?;
        let [x0, y0, x1, y1] = main.bbox_px;
        let f = focal_px(h, fov);
        let cx = w as f64 * 0.5;
        let cy = h as f64 * 0.5;

        let mut rim_rays = Vec::new();
        for x in (x0 as usize)..=(x1 as usize) {
            for y in (y0 as usize)..=(y1 as usize) {
                if mask[y * wu + x] {
                    let ray_cam = norm3([(x as f64 - cx) / f, -(y as f64 - cy) / f, -1.0]);
                    rim_rays.push(tf.rotate_vec(ray_cam));
                    break;
                }
            }
        }
        if rim_rays.len() < 16 {
            return None;
        }
        // Fit viewing plane through camera origin and rim rays via first/last decile rays.
        let r_a = rim_rays[rim_rays.len() / 6];
        let r_b = rim_rays[(rim_rays.len() * 5) / 6];
        let n = norm3(cross3(r_a, r_b));
        if norm3_len(n) < 0.5 {
            return None;
        }
        Some((n, rim_rays))
    };

    let (n1, rays1) = plane_of(view1.0, view1.1, view1.2, view1.3, view1.4)?;
    let (n2, _rays2) = plane_of(view2.0, view2.1, view2.2, view2.3, view2.4)?;
    let dir = norm3(cross3(n1, n2));
    if norm3_len(dir) < 0.5 {
        return None;
    }
    let o1 = view1.4.pos;
    let o2 = view2.4.pos;
    let d1 = dot3(n1, o1);
    let d2 = dot3(n2, o2);

    // Intersect the two planes with plane `dot(dir, p) = 0` to find a point on the 3D rim line.
    let p0 = solve_3x3([n1, n2, dir], [d1, d2, 0.0])?;
    if !p0.iter().all(|v| v.is_finite()) {
        return None;
    }
    // Project view1 rim rays onto the 3D line to recover height and span.
    let mut ts = Vec::new();
    let mut zs = Vec::new();
    for r in &rays1 {
        // Closest point on line `p0 + t*dir` to ray `o1 + s*r`
        let w0 = sub3(p0, o1);
        let a = dot3(dir, dir);
        let b = dot3(dir, *r);
        let c = dot3(*r, *r);
        let d = dot3(dir, w0);
        let e = dot3(*r, w0);
        let denom = a * c - b * b;
        if denom.abs() < 1e-6 {
            continue;
        }
        let t = (b * e - c * d) / denom;
        let s = (a * e - b * d) / denom;
        if s > 0.1 && s < 4.0 && t.is_finite() {
            let pt = add3(p0, scale3(dir, t));
            ts.push(t);
            zs.push(pt[2]);
        }
    }
    if ts.len() < 8 {
        return None;
    }
    ts.sort_by(|a, b| a.total_cmp(b));
    zs.sort_by(|a, b| a.total_cmp(b));
    let height_base = zs[zs.len() / 2];
    let along_len = (dir[0] * dir[0] + dir[1] * dir[1]).sqrt();
    if along_len < 0.2 {
        return None;
    }
    let along = [dir[0] / along_len, dir[1] / along_len];
    let mut normal = [-along[1], along[0]];
    let dist_signed = p0[0] * normal[0] + p0[1] * normal[1];
    let distance_m = if dist_signed < 0.0 {
        normal = [-normal[0], -normal[1]];
        -dist_signed
    } else {
        dist_signed
    };
    if !(0.12..=3.5).contains(&distance_m) || !(0.15..=0.85).contains(&(height_base - BASE_FLOOR_Z_OFFSET_M)) {
        return None;
    }
    Some(TableEdgeObservation {
        distance_m,
        height_m: height_base - BASE_FLOOR_Z_OFFSET_M,
        normal,
        along,
        span_m: [ts[0], ts[ts.len() - 1]],
    })
}

/// Canonical 10-feature names matching `nano_grasp_estimator.py::FEATURES`.
pub const LEGACY_GRASP_FEATURES: [&str; 10] = [
    "color_fraction",
    "aperture_fraction",
    "grid_0_0",
    "grid_0_1",
    "grid_0_2",
    "grid_1_0",
    "grid_1_1",
    "grid_1_2",
    "gripper_rad",
    "wrist_roll_rad",
];

pub const GRASP_FEATURES: [&str; 10] = [
    "color_fraction",
    "aperture_fraction",
    "upper_left",
    "upper_right",
    "middle_left",
    "middle_right",
    "lower_left",
    "lower_right",
    "gripper_rad",
    "wrist_roll_rad",
];

pub const GRASP_METHOD: &str = "nano-wrist-carry-logistic-v1";

/// Trained 10-feature logistic regression checkpoint for Nano wrist-image carry verification.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct GraspCheckpoint {
    pub method: String,
    pub model_hash: String,
    pub teacher_controller_sha256: String,
    pub dataset_sha256: String,
    pub features: Vec<String>,
    pub mean: [f64; 10],
    pub scale: [f64; 10],
    pub weights: [f64; 10],
    pub bias: f64,
    #[serde(default)]
    pub training_sha256: String,
}

/// Extracts the exact 10 wrist-carry features matching `nano_grasp_estimator.py::features`
/// from a `left_wrist` RGB24 frame and measured `(gripper_rad, wrist_roll_rad)`.
pub fn wrist_carry_features(
    rgb: &[u8],
    w: u32,
    h: u32,
    color: TargetColor,
    gripper_rad: f64,
    wrist_roll_rad: f64,
) -> [f64; 10] {
    carry_features(rgb, w, h, color, gripper_rad, wrist_roll_rad, false)
}

fn carry_features(
    rgb: &[u8],
    w: u32,
    h: u32,
    color: TargetColor,
    gripper_rad: f64,
    wrist_roll_rad: f64,
    legacy: bool,
) -> [f64; 10] {
    let wu = w as usize;
    let hu = h as usize;
    if wu == 0 || hu == 0 || rgb.len() < wu * hu * 3 {
        return [
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            gripper_rad,
            wrist_roll_rad,
        ];
    }
    let mut total_hits = 0usize;
    let total_px = wu * hu;

    // Python's calibrated aperture is split into three horizontal strips with two columns.
    // Older native checkpoints use a wider aperture split into two strips with three columns.
    let (x0, x1, y0, y1, rows, cols) = if legacy {
        (
            (wu as f64 * 0.22).floor() as usize,
            (wu as f64 * 0.78).ceil() as usize,
            (hu as f64 * 0.42).floor() as usize,
            (hu as f64 * 0.95).ceil() as usize,
            2,
            3,
        )
    } else {
        (
            (wu as f64 * 0.17).round_ties_even() as usize,
            (wu as f64 * 0.48).round_ties_even() as usize,
            (hu as f64 * 0.61).round_ties_even() as usize,
            (hu as f64 * 0.89).round_ties_even() as usize,
            3,
            2,
        )
    };
    let mut roi_hits = 0usize;
    let mut roi_total = 0usize;
    let mut grid_hits = [0usize; 6];
    let mut grid_total = [0usize; 6];

    let roi_h = (y1.saturating_sub(y0)).max(1);
    let roi_w = (x1.saturating_sub(x0)).max(1);

    for y in 0..hu {
        let row = y * wu;
        for x in 0..wu {
            let p = (row + x) * 3;
            let hit = if legacy {
                color.matches_rgb(rgb[p], rgb[p + 1], rgb[p + 2])
            } else {
                let [hue, sat, value] = rgb_to_hsv_u8(rgb[p], rgb[p + 1], rgb[p + 2]);
                sat > 125
                    && value > 55
                    && match color {
                        TargetColor::Red => hue <= 7 || hue >= 173,
                        TargetColor::Green => (45..=82).contains(&hue),
                        TargetColor::Blue => (106..=132).contains(&hue),
                        TargetColor::Yellow => (20..=38).contains(&hue),
                        TargetColor::Orange => (8..=19).contains(&hue),
                        TargetColor::Cyan => (83..=105).contains(&hue),
                        TargetColor::Purple => (133..=172).contains(&hue),
                    }
            };
            if hit {
                total_hits += 1;
            }
            if y >= y0 && y < y1 && x >= x0 && x < x1 {
                roi_total += 1;
                if hit {
                    roi_hits += 1;
                }
                let split = |i: usize, n: usize, parts: usize| {
                    if legacy {
                        return (i * parts / n).min(parts - 1);
                    }
                    // numpy.array_split assigns each remainder element to an earlier group.
                    let width = n / parts;
                    let extra = n % parts;
                    let cutoff = (width + 1) * extra;
                    if i < cutoff {
                        i / (width + 1)
                    } else {
                        extra + (i - cutoff) / width.max(1)
                    }
                };
                let gi = split(y - y0, roi_h, rows) * cols + split(x - x0, roi_w, cols);
                grid_total[gi] += 1;
                if hit {
                    grid_hits[gi] += 1;
                }
            }
        }
    }

    let mut feat = [0.0f64; 10];
    feat[0] = total_hits as f64 / total_px as f64;
    feat[1] = if roi_total > 0 {
        roi_hits as f64 / roi_total as f64
    } else {
        0.0
    };
    for i in 0..6 {
        feat[2 + i] = if grid_total[i] > 0 {
            grid_hits[i] as f64 / grid_total[i] as f64
        } else {
            0.0
        };
    }
    feat[8] = gripper_rad;
    feat[9] = wrist_roll_rad;
    feat
}

/// The default carry gate requires the target both in the frame and between the jaws.
pub fn heuristic_held_in_jaws(features: &[f64; 10]) -> bool {
    features[1] >= 0.14 && features[0] >= 0.04
}

/// Evaluates a trained 10-feature logistic carry checkpoint, returning `(held, probability)`.
pub fn predict_grasp_checkpoint(ck: &GraspCheckpoint, features: &[f64; 10]) -> (bool, f64) {
    let mut logit = ck.bias;
    for i in 0..10 {
        let z = (features[i] - ck.mean[i]) / ck.scale[i].max(0.01);
        logit += z * ck.weights[i];
    }
    let prob = sigmoid(logit);
    (logit >= 0.0, prob)
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct LogisticFit {
    pub mean: [f64; 10],
    pub scale: [f64; 10],
    pub weights: [f64; 10],
    pub bias: f64,
    pub tp: usize,
    pub fp: usize,
    pub tn: usize,
    pub fn_count: usize,
}

/// Fits a class-balanced L2-regularized 10-feature logistic regression model using damped
/// Newton-Raphson (IRLS), matching `nano_grasp_checkpoint.py::train` (`ridge = 0.01`) with zero
/// SciPy/NumPy dependencies.
pub fn train_grasp_logistic(samples: &[[f64; 10]], labels: &[bool], ridge: f64) -> io::Result<LogisticFit> {
    if samples.len() != labels.len() || samples.is_empty() {
        return Err(io::Error::other("Empty or mismatched grasp training samples"));
    }
    let positives = labels.iter().filter(|&&y| y).count();
    let negatives = labels.len() - positives;
    if positives.min(negatives) < 10 {
        return Err(io::Error::other(
            "Nano carry training needs at least ten physically held and ten unheld examples",
        ));
    }

    let n = samples.len();
    let mut mean = [0.0f64; 10];
    for s in samples {
        for j in 0..10 {
            mean[j] += s[j];
        }
    }
    for m in &mut mean {
        *m /= n as f64;
    }
    let mut scale = [0.0f64; 10];
    for s in samples {
        for j in 0..10 {
            let d = s[j] - mean[j];
            scale[j] += d * d;
        }
    }
    for s in &mut scale {
        *s = (*s / n as f64).sqrt().max(0.01);
    }

    let xn: Vec<[f64; 10]> = samples
        .iter()
        .map(|s| {
            let mut z = [0.0f64; 10];
            for j in 0..10 {
                z[j] = (s[j] - mean[j]) / scale[j];
            }
            z
        })
        .collect();
    let ys: Vec<f64> = labels.iter().map(|&y| if y { 1.0 } else { 0.0 }).collect();
    let sw: Vec<f64> = labels
        .iter()
        .map(|&y| {
            if y {
                0.5 / positives as f64
            } else {
                0.5 / negatives as f64
            }
        })
        .collect();

    let loss_fn = |theta: &[f64; 11]| -> f64 {
        let mut loss = 0.0;
        for i in 0..n {
            let mut sc = theta[10];
            for j in 0..10 {
                sc += xn[i][j] * theta[j];
            }
            let log1pexp = if sc > 0.0 {
                sc + (-sc).exp().ln_1p()
            } else {
                sc.exp().ln_1p()
            };
            loss += sw[i] * (log1pexp - ys[i] * sc);
        }
        let mut reg = 0.0;
        for j in 0..10 {
            reg += theta[j] * theta[j];
        }
        loss + 0.5 * ridge * reg
    };

    let mut theta = [0.0f64; 11];
    for _iter in 0..40 {
        let mut grad = [0.0f64; 11];
        let mut hess = [[0.0f64; 11]; 11];
        for i in 0..n {
            let mut sc = theta[10];
            for j in 0..10 {
                sc += xn[i][j] * theta[j];
            }
            let p = sigmoid(sc);
            let r = sw[i] * (p - ys[i]);
            let w_ii = (sw[i] * p * (1.0 - p)).max(1e-12);
            let mut row = [0.0f64; 11];
            row[..10].copy_from_slice(&xn[i]);
            row[10] = 1.0;
            for a in 0..11 {
                grad[a] += row[a] * r;
                for b in a..11 {
                    hess[a][b] += w_ii * row[a] * row[b];
                }
            }
        }
        for a in 0..11 {
            for b in 0..a {
                hess[a][b] = hess[b][a];
            }
        }
        for j in 0..10 {
            grad[j] += ridge * theta[j];
            hess[j][j] += ridge;
        }
        hess[10][10] += 1e-9;

        let g_norm = grad.iter().map(|v| v * v).sum::<f64>().sqrt();
        if g_norm < 1e-9 {
            break;
        }
        let Some(step) = solve_11x11(hess, grad) else {
            break;
        };

        let cur_loss = loss_fn(&theta);
        let mut alpha = 1.0;
        let mut accepted = false;
        for _ in 0..20 {
            let mut cand = theta;
            for k in 0..11 {
                cand[k] -= alpha * step[k];
            }
            if loss_fn(&cand) <= cur_loss + 1e-12 {
                theta = cand;
                accepted = true;
                break;
            }
            alpha *= 0.5;
        }
        if !accepted {
            break;
        }
    }

    if !theta.iter().all(|v| v.is_finite()) {
        return Err(io::Error::other("Nano grasp checkpoint training produced non-finite weights"));
    }

    let mut tp = 0;
    let mut fp = 0;
    let mut tn = 0;
    let mut fn_count = 0;
    for i in 0..n {
        let mut sc = theta[10];
        for j in 0..10 {
            sc += xn[i][j] * theta[j];
        }
        let pred = sc >= 0.0;
        match (pred, labels[i]) {
            (true, true) => tp += 1,
            (true, false) => fp += 1,
            (false, false) => tn += 1,
            (false, true) => fn_count += 1,
        }
    }

    let mut weights = [0.0f64; 10];
    weights.copy_from_slice(&theta[..10]);
    Ok(LogisticFit {
        mean,
        scale,
        weights,
        bias: theta[10],
        tp,
        fp,
        tn,
        fn_count,
    })
}

#[inline]
fn sigmoid(x: f64) -> f64 {
    if x >= 0.0 {
        1.0 / (1.0 + (-x).exp())
    } else {
        let e = x.exp();
        e / (1.0 + e)
    }
}

fn solve_3x3(mut a: [[f64; 3]; 3], mut b: [f64; 3]) -> Option<[f64; 3]> {
    for col in 0..3 {
        let mut pivot = col;
        for r in (col + 1)..3 {
            if a[r][col].abs() > a[pivot][col].abs() {
                pivot = r;
            }
        }
        if a[pivot][col].abs() < 1e-10 {
            return None;
        }
        a.swap(col, pivot);
        b.swap(col, pivot);
        let diag = a[col][col];
        for r in (col + 1)..3 {
            let f = a[r][col] / diag;
            for c in col..3 {
                a[r][c] -= f * a[col][c];
            }
            b[r] -= f * b[col];
        }
    }
    let mut x = [0.0f64; 3];
    for r in (0..3).rev() {
        let mut s = b[r];
        for c in (r + 1)..3 {
            s -= a[r][c] * x[c];
        }
        x[r] = s / a[r][r];
    }
    Some(x)
}

fn solve_11x11(mut a: [[f64; 11]; 11], mut b: [f64; 11]) -> Option<[f64; 11]> {
    for col in 0..11 {
        let mut pivot = col;
        for r in (col + 1)..11 {
            if a[r][col].abs() > a[pivot][col].abs() {
                pivot = r;
            }
        }
        if a[pivot][col].abs() < 1e-14 {
            return None;
        }
        a.swap(col, pivot);
        b.swap(col, pivot);
        let diag = a[col][col];
        for r in (col + 1)..11 {
            let f = a[r][col] / diag;
            for c in col..11 {
                a[r][c] -= f * a[col][c];
            }
            b[r] -= f * b[col];
        }
    }
    let mut x = [0.0f64; 11];
    for r in (0..11).rev() {
        let mut s = b[r];
        for c in (r + 1)..11 {
            s -= a[r][c] * x[c];
        }
        x[r] = s / a[r][r];
    }
    Some(x)
}

#[inline]
fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
#[inline]
fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
#[inline]
fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
#[inline]
fn add3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
#[inline]
fn scale3(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}
#[inline]
fn norm3_len(v: [f64; 3]) -> f64 {
    dot3(v, v).sqrt()
}
#[inline]
fn norm3(v: [f64; 3]) -> [f64; 3] {
    let l = norm3_len(v);
    if l < 1e-12 {
        [0.0, 0.0, 0.0]
    } else {
        [v[0] / l, v[1] / l, v[2] / l]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::Path;

    #[test]
    fn wrist_gate_separates_the_red_cube_from_orange_actuators_and_floor_pixels() {
        let w = DEFAULT_CAM_WIDTH as usize;
        let h = DEFAULT_CAM_HEIGHT as usize;
        let mut rgb = [215, 90, 12].repeat(w * h);
        assert!(!check_wrist_carry(&rgb, TargetColor::Red, 0.4, 0., None).0);
        for pixel in rgb[..w * 45 * 3].chunks_exact_mut(3) {
            pixel.copy_from_slice(&[190, 25, 28]);
        }
        assert!(!check_wrist_carry(&rgb, TargetColor::Red, 0.4, 0., None).0);
        for y in 220..320 {
            for x in 82..230 {
                rgb[(y * w + x) * 3..(y * w + x) * 3 + 3].copy_from_slice(&[190, 25, 28]);
            }
        }
        let (held, features) = check_wrist_carry(&rgb, TargetColor::Red, 0.4, 0., None);
        assert!(held && features[1] > 0.95 && features[2..8].iter().all(|v| *v > 0.9));
        assert_eq!(features[8], 0.4);
    }

    #[test]
    fn blob_detector_and_ray_plane_localize_red_cube() {
        let (w, h) = (160u32, 120u32);
        let mut rgb = vec![40u8; (w * h * 3) as usize];
        // Draw a 12x12 red patch centered at (80, 60)
        for y in 54..66 {
            for x in 74..86 {
                let p = (y * w as usize + x) * 3;
                rgb[p] = 225;
                rgb[p + 1] = 25;
                rgb[p + 2] = 20;
            }
        }
        let blobs = detect_color_blobs(&rgb, w, h, TargetColor::Red, 20);
        assert_eq!(blobs.len(), 1);
        assert!((blobs[0].centroid_px[0] - 79.5).abs() < 1.0);
        assert!((blobs[0].centroid_px[1] - 59.5).abs() < 1.0);

        // Camera at (0, 0, 0.5) pitched 45 deg down along +X
        let fwd = norm3([1.0, 0.0, -1.0]);
        let up = norm3([1.0, 0.0, 1.0]);
        let right = norm3(cross3(fwd, up));
        let cam_tf = Transform3 {
            pos: [0.0, 0.0, 0.5],
            rot: [
                [right[0], up[0], -fwd[0]],
                [right[1], up[1], -fwd[1]],
                [right[2], up[2], -fwd[2]],
            ],
        };
        let xy = intersect_pixel_with_z_plane(80.0, 60.0, w, h, 70.0, &cam_tf, 0.0)
            .expect("center ray hits floor at x=0.5, y=0");
        assert!((xy[0] - 0.5).abs() < 0.01, "xy={xy:?}");
        assert!(xy[1].abs() < 0.01, "xy={xy:?}");
    }

    #[test]
    fn nano_head_camera_looks_forward_and_down_at_nav_posture() {
        let urdf = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data/adora_nano/adora_nano.urdf");
        if !urdf.is_file() {
            return;
        }
        let kin = NanoKinematics::from_urdf_path(&urdf).expect("urdf");
        let q = kin.nav_posture();
        let cam_tf = OnboardCameraId::Head
            .base_from_camera_gl(&kin, &q)
            .expect("head camera fk");
        // OpenGL forward is -Z column
        let fwd = [-cam_tf.rot[0][2], -cam_tf.rot[1][2], -cam_tf.rot[2][2]];
        let up = [cam_tf.rot[0][1], cam_tf.rot[1][1], cam_tf.rot[2][1]];
        assert!(fwd[0] > 0.5, "head should look forward (+X): fwd={fwd:?}");
        assert!(fwd[2] < 0.0, "head should look slightly downward (-Z): fwd={fwd:?}");
        assert!(up[2] > 0.4, "head camera should be upright (+Z up): up={up:?}");
    }

    #[test]
    fn logistic_grasp_trainer_converges_perfectly_on_separable_data() {
        let mut samples = Vec::new();
        let mut labels = Vec::new();
        for i in 0..20 {
            let f = i as f64 * 0.002;
            samples.push([0.12 + f, 0.30 + f, 0.25, 0.35, 0.25, 0.28, 0.40, 0.22, 0.45, 1.3]);
            labels.push(true);
            samples.push([0.005 + f * 0.1, 0.01, 0.0, 0.01, 0.0, 0.0, 0.01, 0.0, -0.25, 0.0]);
            labels.push(false);
        }
        let fit = train_grasp_logistic(&samples, &labels, 0.01).expect("logistic fit");
        assert_eq!(fit.tp, 20);
        assert_eq!(fit.tn, 20);
        assert_eq!(fit.fp, 0);
        assert_eq!(fit.fn_count, 0);
    }

    #[test]
    fn extended_colors_separate_yellow_from_wood_and_orange_and_scan_obstacles() {
        assert!(TargetColor::Yellow.matches_rgb(235, 210, 28));
        assert!(!TargetColor::Yellow.matches_rgb(200, 155, 110)); // oak table
        assert!(!TargetColor::Yellow.matches_rgb(215, 90, 12)); // Nano orange cover
        assert!(TargetColor::Cyan.matches_rgb(20, 200, 215));
        assert!(!TargetColor::Cyan.matches_rgb(56, 64, 78)); // slate floor

        // Synthetic head camera image: slate floor at bottom, concrete obstacle across center
        let (w, h) = (160u32, 120u32);
        let mut rgb = vec![0u8; (w * h * 3) as usize];
        for y in 0..h as usize {
            for x in 0..w as usize {
                let p = (y * w as usize + x) * 3;
                if y < 65 && x > 55 && x < 105 {
                    // Bright concrete barrier in center sector
                    rgb[p] = 170;
                    rgb[p + 1] = 175;
                    rgb[p + 2] = 180;
                } else {
                    rgb[p] = 56;
                    rgb[p + 1] = 64;
                    rgb[p + 2] = 78;
                }
            }
        }
        let fwd = norm3([1.0, 0.0, -1.0]);
        let up = norm3([0.0, 0.0, 1.0]);
        let right = norm3(cross3(fwd, up));
        let true_up = cross3(right, fwd);
        let cam_tf = Transform3 {
            pos: [0.0, 0.0, 0.50],
            rot: [
                [right[0], true_up[0], -fwd[0]],
                [right[1], true_up[1], -fwd[1]],
                [right[2], true_up[2], -fwd[2]],
            ],
        };
        let sectors = scan_floor_clearance_sectors(&rgb, w, h, 70.0, &cam_tf);
        assert_eq!(sectors.len(), 5);
        let center = sectors.iter().find(|s| s.name == "center").unwrap();
        let far_left = sectors.iter().find(|s| s.name == "far_left").unwrap();
        assert!(
            center.min_dist_m < 0.70,
            "center should see obstacle: {center:?}"
        );
        assert!(
            far_left.min_dist_m > 2.5,
            "far_left should be clear: {far_left:?}"
        );
    }
}
