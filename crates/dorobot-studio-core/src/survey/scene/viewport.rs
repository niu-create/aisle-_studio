//! Metric floor grid and depth-tested cuboids shared by the editor's two projections.
use super::{Revision, Scene};
use crate::survey::asset::Asset;
use crate::survey::mesh::{Element, Mesh, Mode, Selection, Tessellation};
use image::{Rgb, RgbImage};
use std::collections::HashMap;

pub const WIDTH: u32 = 800;
pub const HEIGHT: u32 = 448;
// Focal length in the camera's 800 × 448 logical viewport.
const FOCAL_PX: f64 = 950.;
pub const NEAR_W: f64 = 0.015;

#[derive(Clone, Copy)]
pub struct Camera {
    perspective: bool,
    azimuth: f64,
    elevation: f64,
    scale: f64,
    origin: [f64; 2],
    z_center: f64,
    screen: [f64; 2],
}

impl Camera {
    pub fn new(room: [f64; 2], top: bool) -> Self {
        let azimuth: f64 = if top { 0. } else { 0.55 };
        let elevation: f64 = if top {
            std::f64::consts::FRAC_PI_2
        } else {
            0.84
        };
        let (s, c) = azimuth.sin_cos();
        let projected_w = room[0] * c.abs() + room[1] * s.abs();
        let projected_h = (room[0] * s.abs() + room[1] * c.abs()) * elevation.sin();
        let scale = (720. / projected_w).min(320. / projected_h);
        Self {
            perspective: false,
            azimuth,
            elevation,
            scale,
            origin: [0.; 2],
            z_center: 0.,
            screen: [0.; 2],
        }
    }

    /// Fit a complete architectural room to the modeling viewport.
    pub fn architectural(room: [f64; 2], height: f64) -> Self {
        let mut cam = Self::new(room, false);
        // Present the long room wall across the screen so that work surfaces stay visible.
        cam.azimuth = if room[1] > room[0] { 1.06 } else { 0.46 };
        cam.elevation = 0.45;
        cam.perspective = true;
        cam.fit_perspective_bounds(
            [-room[0] * 0.5, -room[1] * 0.5, 0.],
            [room[0] * 0.5, room[1] * 0.5, height],
            [379., 211.],
        );
        cam
    }
    /// Frame the two bound objects, accounting for their measured extent and the tabletop height.
    pub fn task_view(
        scene: &Scene,
        assets: &HashMap<Revision, Asset>,
        pickup: Option<&str>,
        support: Option<&str>,
    ) -> Self {
        let mut low = [f64::INFINITY; 2];
        let mut high = [f64::NEG_INFINITY; 2];
        let mut height: f64 = 0.;
        for i in scene
            .instances
            .iter()
            .filter(|i| Some(i.id.as_str()) == pickup || Some(i.id.as_str()) == support)
        {
            let Some(asset) = assets.get(&i.asset) else {
                continue;
            };
            let (sin, cos) = i.yaw_deg.to_radians().sin_cos();
            for b in &asset.geometry.colliders {
                let x = i.position_m[0] + cos * b.center_m[0] - sin * b.center_m[1];
                let y = i.position_m[1] + sin * b.center_m[0] + cos * b.center_m[1];
                let ext = [
                    (cos.abs() * b.size_m[0] + sin.abs() * b.size_m[1]) / 2.,
                    (sin.abs() * b.size_m[0] + cos.abs() * b.size_m[1]) / 2.,
                ];
                for (k, n) in [x, y].into_iter().enumerate() {
                    low[k] = low[k].min(n - ext[k]);
                    high[k] = high[k].max(n + ext[k]);
                }
                height = height.max(i.position_m[2] + b.center_m[2] + b.size_m[2] / 2.);
            }
        }
        if !low[0].is_finite() {
            return Self::new(scene.room_m, false);
        }
        let size = [
            (high[0] - low[0] + 0.65).max(1.5),
            (high[1] - low[1] + 0.65 + height).max(1.5),
        ];
        let mut cam = Self::new(size, false);
        cam.origin = [
            (low[0] + high[0]) / 2.,
            (low[1] + high[1]) / 2. + height * 0.33,
        ];
        cam
    }
    pub fn for_mesh(mesh: &Mesh) -> Self {
        let mut camera = Self::new([2.; 2], false);
        // Open a long asset broadside so its doors, joints and other side details are visible.
        let (low, high) = mesh.bounds();
        let length_x = high[0] - low[0];
        let length_y = high[1] - low[1];
        if length_x > length_y * 1.5 || length_y > length_x * 1.5 {
            camera.azimuth = if length_y > length_x { 1.20 } else { 0.37 };
            camera.elevation = 0.40;
        }
        camera.frame_points(mesh.vertices.iter().copied());
        camera
    }
    fn fit_perspective_bounds(&mut self, low: [f64; 3], high: [f64; 3], half_frame: [f64; 2]) {
        let centre: [f64; 3] = std::array::from_fn(|k| (low[k] + high[k]) * 0.5);
        self.origin = [centre[0], centre[1]];
        self.z_center = centre[2];
        self.screen = [0., -23.];
        let corners: [[f64; 3]; 8] = std::array::from_fn(|bits| {
            self.view_vector(std::array::from_fn(|k| {
                (if bits & (1 << k) == 0 {
                    low[k]
                } else {
                    high[k]
                }) - centre[k]
            }))
        });
        // Search for the closest dolly position that fits the projected rectangle.
        // Its centre generally differs from the projected world-space box centre.
        let extents = |distance: f64| {
            let mut lo = [f64::INFINITY; 2];
            let mut hi = [f64::NEG_INFINITY; 2];
            for [u, v, toward] in corners {
                let scale = FOCAL_PX / (distance - toward);
                for (k, s) in [scale * u, -scale * v].into_iter().enumerate() {
                    hi[k] = hi[k].max(s);
                    lo[k] = lo[k].min(s);
                }
            }
            (lo, hi)
        };
        let mut near = corners.iter().map(|p| p[2]).fold(0., f64::max) / (1. - NEAR_W);
        let mut far = corners
            .iter()
            .map(|p| p[2] + FOCAL_PX * (p[0].abs() / half_frame[0]).max(p[1].abs() / half_frame[1]))
            .fold(near, f64::max);
        if far < 1e-8 {
            return;
        }
        for _ in 0..30 {
            let distance = (near + far) * 0.5;
            let (lo, hi) = extents(distance);
            if (0..2).any(|k| hi[k] - lo[k] > 2. * half_frame[k]) {
                near = distance;
            } else {
                far = distance;
            }
        }
        let (lo, hi) = extents(far);
        self.scale = (FOCAL_PX / far).clamp(0.01, 1e7);
        self.screen = [-(lo[0] + hi[0]) * 0.5, -23. - (lo[1] + hi[1]) * 0.5];
    }

    pub fn is_perspective(&self) -> bool {
        self.perspective
    }

    pub fn with_perspective(mut self, perspective: bool) -> Self {
        self.perspective = perspective;
        self
    }

    /// Fit projected extents while preserving the orbit direction and model proportions.
    pub fn frame_points(&mut self, points: impl IntoIterator<Item = [f64; 3]>) {
        let mut low = [f64::INFINITY; 2];
        let mut high = [f64::NEG_INFINITY; 2];
        let mut world_low = [f64::INFINITY; 3];
        let mut world_high = [f64::NEG_INFINITY; 3];
        let old = *self;
        self.perspective = false;
        self.scale = 1.;
        self.screen = [0.; 2];
        for point in points {
            let p = self.project(point);
            for k in 0..2 {
                low[k] = low[k].min(p[k]);
                high[k] = high[k].max(p[k]);
            }
            for k in 0..3 {
                world_low[k] = world_low[k].min(point[k]);
                world_high[k] = world_high[k].max(point[k]);
            }
        }
        if !low[0].is_finite() {
            *self = old;
            return;
        }
        if old.perspective {
            *self = old;
            self.fit_perspective_bounds(world_low, world_high, [332.5, 170.]);
            return;
        }
        let centre: [f64; 3] = std::array::from_fn(|k| (world_low[k] + world_high[k]) * 0.5);
        let previous = self.project(centre);
        self.origin = [centre[0], centre[1]];
        self.z_center = centre[2];
        for (k, baseline) in [400., 247.].into_iter().enumerate() {
            let shift = baseline - previous[k];
            low[k] += shift;
            high[k] += shift;
        }
        let old_scale = old.scale;
        let w = high[0] - low[0];
        let h = high[1] - low[1];
        self.scale = if w.max(h) < 1e-8 {
            old_scale
        } else {
            (665. / w.max(1e-8))
                .min(340. / h.max(1e-8))
                .clamp(0.01, 1e7)
        };
        self.screen = [
            (400. - (low[0] + high[0]) * 0.5) * self.scale,
            (247. - (low[1] + high[1]) * 0.5) * self.scale - 23.,
        ];
    }
    pub fn orbit(&mut self, dx: f64, dy: f64) {
        self.azimuth += dx * 0.009;
        self.elevation = (self.elevation + dy * 0.009).clamp(-1.56, 1.56);
        if self.elevation.abs() < 0.001 {
            self.elevation = 0.001;
        }
    }
    pub fn zoom(&mut self, steps: f64) {
        self.scale = (self.scale * (steps * 0.12).exp()).clamp(0.01, 1e7);
    }
    pub fn pan(&mut self, dx: f64, dy: f64) {
        self.screen[0] += dx;
        self.screen[1] += dy;
    }
    /// Look toward the pivot from the given signed world axis without changing zoom or pan.
    pub fn align_axis(&mut self, axis: usize, positive: bool) {
        use std::f64::consts::{FRAC_PI_2, PI};
        self.perspective = false;
        (self.azimuth, self.elevation) = match (axis, positive) {
            (0, true) => (-FRAC_PI_2, 0.),
            (0, false) => (FRAC_PI_2, 0.),
            (1, true) => (PI, 0.),
            (1, false) => (0., 0.),
            (2, true) => (0., FRAC_PI_2),
            (2, false) => (0., -FRAC_PI_2),
            _ => return,
        };
    }

    pub fn orientation_name(&self) -> &'static str {
        let names = [("Left", "Right"), ("Front", "Back"), ("Bottom", "Top")];
        for (v, (negative, positive)) in self.view_direction().into_iter().zip(names) {
            if v.abs() > 1. - 1e-8 {
                return if v > 0. { positive } else { negative };
            }
        }
        "User"
    }

    pub fn planar(&mut self) {
        self.align_axis(2, true);
    }

    /// Camera right, up and toward-viewer components of a world vector.
    pub fn view_vector(&self, [x, y, z]: [f64; 3]) -> [f64; 3] {
        let (s, c) = self.azimuth.sin_cos();
        let (v, w) = self.elevation.sin_cos();
        let away = x * s + y * c;
        [x * c - y * s, away * v + z * w, -away * w + z * v]
    }

    /// Linear homogeneous transform shared by triangle picking and the GPU.
    /// The third coordinate is world depth. The fourth is eye distance in orbit-distance units.
    pub fn homogeneous(&self, [x, y, z]: [f64; 3]) -> [f64; 4] {
        let [right, up, toward] =
            self.view_vector([x - self.origin[0], y - self.origin[1], z - self.z_center]);
        let w = if self.perspective {
            1. - toward * self.scale / FOCAL_PX
        } else {
            1.
        };
        [
            (400. + self.screen[0]) * w + self.scale * right,
            (247. + self.screen[1]) * w - self.scale * up,
            toward + self.z_center * self.elevation.sin(),
            w,
        ]
    }

    pub fn project(&self, point: [f64; 3]) -> [f64; 3] {
        let [x, y, z, w] = self.homogeneous(point);
        [x / w.max(NEAR_W), y / w.max(NEAR_W), z]
    }

    /// World-space direction from the scene toward the orthographic viewer.
    pub fn view_direction(&self) -> [f64; 3] {
        let (s, c) = self.azimuth.sin_cos();
        let (v, w) = self.elevation.sin_cos();
        [-s * w, -c * w, v]
    }

    pub fn pixels_per_metre(&self) -> f64 {
        self.scale
    }

    pub fn handle(&self, pivot: [f64; 3], axis: usize) -> ([f64; 2], [f64; 2]) {
        let mut direction = [0.; 3];
        direction[axis] = 1.;
        self.project_handle(pivot, direction, 60.)
    }

    pub fn direction_handle(&self, pivot: [f64; 3], direction: [f64; 3]) -> ([f64; 2], [f64; 2]) {
        self.project_handle(pivot, direction, 38.)
    }

    /// A transform arrow along any unit direction, the same length as the X, Y and Z arrows.
    pub fn vector_handle(&self, pivot: [f64; 3], direction: [f64; 3]) -> ([f64; 2], [f64; 2]) {
        self.project_handle(pivot, direction, 60.)
    }

    fn project_handle(&self, pivot: [f64; 3], direction: [f64; 3], pixels: f64) -> ([f64; 2], [f64; 2]) {
        let p = self.project(pivot);
        let h = self.homogeneous(pivot);
        let tip = std::array::from_fn(|k| pivot[k] + direction[k]);
        let q = self.homogeneous(tip);
        // The derivative of homogeneous division points along the projected axis,
        // including when the unit endpoint falls behind the eye.
        let dx = (q[0] - h[0]) - p[0] * (q[3] - h[3]);
        let dy = (q[1] - h[1]) - p[1] * (q[3] - h[3]);
        let length = dx.hypot(dy);
        if length < 1e-6 {
            return ([p[0], p[1]], [p[0], p[1]]);
        }
        (
            [p[0], p[1]],
            [p[0] + pixels * dx / length, p[1] + pixels * dy / length],
        )
    }
    pub fn handle_at(&self, pivot: [f64; 3], px: f64, py: f64) -> Option<usize> {
        (0..3).filter_map(|axis| {
            let (origin, tip) = self.handle(pivot, axis);
            let (dx, dy) = (tip[0] - origin[0], tip[1] - origin[1]);
            let length_sq = dx * dx + dy * dy;
            if length_sq < 100. { return None; }
            let t = ((px - origin[0]) * dx + (py - origin[1]) * dy) / length_sq;
            // Keep the common pivot clear for selecting the underlying component.
            if t < 0.27 { return None; }
            let u = t.min(1.);
            let distance = (px - origin[0] - u * dx).hypot(py - origin[1] - u * dy);
            let radius = if t >= 0.83 { 8. } else { 4.5 };
            (distance < radius).then_some((axis, distance))
        }).min_by(|a, b| a.1.total_cmp(&b.1)).map(|(axis, _)| axis)
    }
    /// Clip a screen-space edge against the same near plane that clips GPU triangles.
    pub fn segment(&self, a: [f64; 3], b: [f64; 3]) -> Option<[[f64; 2]; 2]> {
        let mut a = self.homogeneous(a);
        let mut b = self.homogeneous(b);
        if a[3] < NEAR_W && b[3] < NEAR_W {
            return None;
        }
        if a[3] < NEAR_W || b[3] < NEAR_W {
            let t = (NEAR_W - a[3]) / (b[3] - a[3]);
            let clipped = std::array::from_fn(|k| a[k] + t * (b[k] - a[k]));
            if a[3] < NEAR_W {
                a = clipped;
            } else {
                b = clipped;
            }
        }
        Some([a, b].map(|h| [h[0] / h[3], h[1] / h[3]]))
    }

    /// World displacement of a drag in the plane through the pivot. The excluded
    /// axis stays fixed. Solve before perspective division to match the rendered ray.
    pub fn plane_delta(&self, pivot: [f64; 3], normal: usize, start: [f64; 2], end: [f64; 2]) -> Option<[f64; 3]> {
        let [i, j] = [(normal + 1) % 3, (normal + 2) % 3];
        let h = self.homogeneous(pivot);
        let direction = |k: usize| {
            let mut q = pivot;
            q[k] += 1.;
            let tip = self.homogeneous(q);
            std::array::from_fn::<_, 4, _>(|n| tip[n] - h[n])
        };
        let (u, v) = (direction(i), direction(j));
        let intersect = |[x, y]: [f64; 2]| {
            let (a, b) = (u[0] - x*u[3], v[0] - x*v[3]);
            let (c, d) = (u[1] - y*u[3], v[1] - y*v[3]);
            let det = a*d - b*c;
            if det.abs() < 1e-8 * (a.hypot(c) * b.hypot(d)).max(1.) {
                return None;
            }
            let (x, y) = (x*h[3] - h[0], y*h[3] - h[1]);
            let p = [(d*x - b*y)/det, (a*y - c*x)/det];
            (h[3] + p[0]*u[3] + p[1]*v[3] >= NEAR_W).then_some(p)
        };
        let (a, b) = (intersect(start)?, intersect(end)?);
        let mut delta = [0.; 3];
        delta[i] = b[0] - a[0];
        delta[j] = b[1] - a[1];
        Some(delta)
    }

    pub fn grid_normal(&self) -> usize {
        let [a, b] = self.grid_axes();
        3 - a - b
    }

    pub fn axis_distance_at(
        &self,
        pivot: [f64; 3],
        axis: usize,
        start: [f64; 2],
        end: [f64; 2],
    ) -> f64 {
        let mut direction = [0.; 3];
        direction[axis] = 1.;
        self.direction_distance_at(pivot, direction, start, end)
    }

    /// Metres moved along a unit direction through `pivot` between two pointer positions.
    pub fn direction_distance_at(
        &self,
        pivot: [f64; 3],
        direction: [f64; 3],
        start: [f64; 2],
        end: [f64; 2],
    ) -> f64 {
        let origin = self.homogeneous(pivot);
        let tip = self.homogeneous(std::array::from_fn(|k| pivot[k] + direction[k]));
        let along = |[x, y]: [f64; 2]| {
            let a = [origin[0] - x * origin[3], origin[1] - y * origin[3]];
            let dx = tip[0] - x * tip[3] - a[0];
            let dy = tip[1] - y * tip[3] - a[1];
            let len = dx * dx + dy * dy;
            if len < 1e-8 {
                0.
            } else {
                -(a[0] * dx + a[1] * dy) / len
            }
        };
        along(end) - along(start)
    }

    /// Homogeneous intersection with a horizontal plane. This is affine in screen
    /// position, so the floor shader can interpolate it before the perspective divide.
    pub fn plane_coordinates(&self, px: f64, py: f64, height: f64) -> [f64; 3] {
        let (s, c) = self.azimuth.sin_cos();
        let (v, w) = self.elevation.sin_cos();
        let x = px - 400. - self.screen[0];
        let y = 247. + self.screen[1] - py;
        if self.perspective {
            let distance = FOCAL_PX / self.scale;
            let eye = [
                self.origin[0] - distance * s * w,
                self.origin[1] - distance * c * w,
                self.z_center + distance * v,
            ];
            let dz = height - eye[2];
            if dz.abs() < 1e-9 {
                return [0.; 3];
            }
            let ray_z = -v + y * w / FOCAL_PX;
            // Positive denominator means that the plane is in front of the eye.
            let sign = dz.signum();
            let den = ray_z * sign;
            let along = w + y * v / FOCAL_PX;
            return [
                eye[0] * den + dz.abs() * (s * along + c * x / FOCAL_PX),
                eye[1] * den + dz.abs() * (c * along - s * x / FOCAL_PX),
                den,
            ];
        }
        if v.abs() < 1e-6 {
            return [0.; 3];
        }
        let right = x / self.scale;
        let away = (y / self.scale - (height - self.z_center) * w) / v;
        [
            self.origin[0] + right * c + away * s,
            self.origin[1] - right * s + away * c,
            1.,
        ]
    }

    /// World axes displayed by the drafting grid in this projection.
    pub fn grid_axes(&self) -> [usize; 2] {
        if !self.perspective && self.elevation.abs() < 1e-6 {
            if self.azimuth.cos().abs() >= self.azimuth.sin().abs() {
                [0, 2]
            } else {
                [1, 2]
            }
        } else {
            [0, 1]
        }
    }

    pub fn grid_coordinates(&self, px: f64, py: f64) -> [f64; 3] {
        let [horizontal, vertical] = self.grid_axes();
        if vertical == 1 {
            return self.plane_coordinates(px, py, 0.);
        }
        let right = (px - 400. - self.screen[0]) / self.scale;
        let along = if horizontal == 0 {
            self.azimuth.cos()
        } else {
            -self.azimuth.sin()
        };
        let z = self.z_center + (247. + self.screen[1] - py) / self.scale;
        [self.origin[horizontal] + right * along, z, 1.]
    }

    pub fn plane_hit(&self, px: f64, py: f64, height: f64) -> Option<[f64; 2]> {
        let [x, y, w] = self.plane_coordinates(px, py, height);
        (w > 1e-6).then(|| [x / w, y / w])
    }

    pub fn floor(&self, px: f64, py: f64, height: f64) -> [f64; 2] {
        self.plane_hit(px, py, height).unwrap_or(self.origin)
    }
}

fn clip_triangle(
    points: [[f64; 3]; 3],
    heights: [f64; 3],
    limit: Option<f64>,
    mut draw: impl FnMut([[f64; 3]; 3]),
) {
    let Some(z) = limit else {
        draw(points);
        return;
    };
    if heights.iter().all(|&v| v <= z) {
        draw(points);
        return;
    }
    let mut out = [[0.; 3]; 4];
    let mut count = 0;
    for b in 0..3 {
        let a = (b + 2) % 3;
        let (za, zb) = (heights[a], heights[b]);
        if (za <= z) != (zb <= z) {
            let t = (z - za) / (zb - za);
            out[count] = std::array::from_fn(|k| points[a][k] + t * (points[b][k] - points[a][k]));
            count += 1;
        }
        if zb <= z {
            out[count] = points[b];
            count += 1;
        }
    }
    for i in 2..count {
        draw([out[0], out[i - 1], out[i]]);
    }
}

fn raster(
    image: &mut RgbImage,
    ids: &mut [Option<usize>],
    depths: &mut [f64],
    [a, b, c]: [[f64; 3]; 3],
    index: usize,
    color: Rgb<u8>,
) {
    let cross = |p: [f64; 3], q: [f64; 3], x: f64, y: f64| {
        (q[0] - p[0]) * (y - p[1]) - (q[1] - p[1]) * (x - p[0])
    };
    let area = cross(a, b, c[0], c[1]);
    if area.abs() < 1e-9 {
        return;
    }
    let lo = |k: usize| a[k].min(b[k]).min(c[k]).floor().max(0.) as u32;
    let hi = |k: usize, cap: u32| (a[k].max(b[k]).max(c[k]).ceil().max(0.) as u32).min(cap);
    for y in lo(1)..hi(1, HEIGHT) {
        for x in lo(0)..hi(0, WIDTH) {
            let (u, v) = (x as f64 + 0.5, y as f64 + 0.5);
            let p = cross(b, c, u, v) / area;
            let q = cross(c, a, u, v) / area;
            let r = 1. - p - q;
            if p.min(q).min(r) < -1e-9 {
                continue;
            }
            let z = p * a[2] + q * b[2] + r * c[2];
            let n = y as usize * WIDTH as usize + x as usize;
            if z >= depths[n] {
                depths[n] = z;
                ids[n] = Some(index);
                image.put_pixel(x, y, color);
            }
        }
    }
}

/// Solve the two homogeneous screen equations for world-space barycentric weights.
fn triangle_hit(p: [[f64; 4]; 3], x: f64, y: f64) -> Option<([f64; 3], f64)> {
    let q = p.map(|h| [h[0] - x * h[3], h[1] - y * h[3]]);
    if (0..2).any(|k| q.iter().all(|v| v[k] < 0.) || q.iter().all(|v| v[k] > 0.)) {
        return None;
    }
    let cross = |a: [f64; 2], b: [f64; 2]| a[0] * b[1] - a[1] * b[0];
    let weights = [cross(q[1], q[2]), cross(q[2], q[0]), cross(q[0], q[1])];
    let det = weights.iter().sum::<f64>();
    if det.abs() < 1e-10 {
        return None;
    }
    let [u, v, w] = weights.map(|b| b / det);
    if u < -1e-9 || v < -1e-9 || w < -1e-9 || u * p[0][3] + v * p[1][3] + w * p[2][3] < NEAR_W {
        return None;
    }
    Some(([u, v, w], u * p[0][2] + v * p[1][2] + w * p[2][2]))
}

pub fn pick_component(
    mesh: &Mesh,
    tess: &Tessellation,
    cam: Camera,
    mode: Mode,
    x: f64,
    y: f64,
) -> Option<Element> {
    let points: Vec<_> = mesh.vertices.iter().map(|&p| cam.homogeneous(p)).collect();
    let offset = if mode == Mode::Face {
        &[0.][..]
    } else {
        &[-5., 0., 5.][..]
    };
    let mut candidates = std::collections::BTreeSet::new();
    for &dx in offset {
        for &dy in offset {
            let mut depth = f64::NEG_INFINITY;
            let mut front = None;
            for (&tri, &face) in tess.triangles.iter().zip(&tess.faces) {
                if let Some((_, z)) = triangle_hit(tri.map(|k| points[k]), x + dx, y + dy) {
                    if z >= depth {
                        depth = z;
                        front = Some(face);
                    }
                }
            }
            if let Some(f) = front {
                if mode == Mode::Face {
                    return Some(Element::Face(f));
                }
                candidates.insert(f);
            }
        }
    }
    nearest_component(mesh, cam, mode, x, y, candidates)
}
/// Box-select visible vertices, edge midpoints, or the centres of tessellated faces.
/// Test occlusion in homogeneous coordinates, as for a click in perspective view.
pub fn box_select_components(
    mesh: &Mesh,
    tess: &Tessellation,
    camera: Camera,
    mode: Mode,
    [a, b]: [[f64; 2]; 2],
) -> Selection {
    let points: Vec<_> = mesh.vertices.iter().map(|&p| camera.homogeneous(p)).collect();
    let mut candidates = Vec::new();
    let mut candidate = |element: Element, [x, y, z, w]: [f64; 4]| {
        if w >= NEAR_W {
            let (x, y) = (x / w, y / w);
            if (a[0].min(b[0])..=a[0].max(b[0])).contains(&x)
                && (a[1].min(b[1])..=a[1].max(b[1])).contains(&y)
            {
                candidates.push((x, y, z, element, true));
            }
        }
    };
    match mode {
        Mode::Vertex => {
            for (i, &p) in points.iter().enumerate() {
                candidate(Element::Vertex(i), p);
            }
        }
        Mode::Edge => {
            for element in mesh.all(Mode::Edge) {
                if let Element::Edge(i, j) = element {
                    candidate(element, std::array::from_fn(|k| (points[i][k] + points[j][k]) / 2.));
                }
            }
        }
        Mode::Face => {
            for (&[i, j, l], &face) in tess.triangles.iter().zip(&tess.faces) {
                candidate(Element::Face(face), std::array::from_fn(|k| {
                    (points[i][k] + points[j][k] + points[l][k]) / 3.
                }));
            }
        }
    }
    candidates.sort_unstable_by(|p, q| p.0.total_cmp(&q.0));
    for indices in &tess.triangles {
        let tri = indices.map(|i| points[i]);
        if tri.iter().all(|p| p[3] < NEAR_W) {
            continue;
        }
        let (mut start, mut end) = (0, candidates.len());
        if tri.iter().all(|p| p[3] >= NEAR_W) {
            let xs = tri.map(|p| p[0] / p[3]);
            let lo = xs.into_iter().fold(f64::INFINITY, f64::min);
            let hi = xs.into_iter().fold(f64::NEG_INFINITY, f64::max);
            start = candidates.partition_point(|p| p.0 < lo);
            end = candidates.partition_point(|p| p.0 <= hi);
        }
        for (x, y, z, _, visible) in &mut candidates[start..end] {
            if *visible && triangle_hit(tri, *x, *y)
                .is_some_and(|(_, front)| front - *z > 1e-8 * (1. + front.abs() + z.abs()))
            {
                *visible = false;
            }
        }
    }
    candidates.into_iter().filter(|p| p.4).map(|p| p.3).collect()
}

fn nearest_component(
    mesh: &Mesh,
    cam: Camera,
    mode: Mode,
    x: f64,
    y: f64,
    candidates: std::collections::BTreeSet<usize>,
) -> Option<Element> {
    let mut best = 11.;
    let mut hit = None;
    for i in candidates {
        for (a, b) in mesh.faces[i].edges() {
            if mode == Mode::Vertex && cam.homogeneous(mesh.vertices[a])[3] < NEAR_W {
                continue;
            }
            let Some([p, q]) = cam.segment(mesh.vertices[a], mesh.vertices[b]) else {
                continue;
            };
            let (dx, dy) = (q[0] - p[0], q[1] - p[1]);
            let t = if mode == Mode::Edge {
                (((x - p[0]) * dx + (y - p[1]) * dy) / (dx * dx + dy * dy).max(1e-10)).clamp(0., 1.)
            } else {
                0.
            };
            let d = (p[0] + dx * t - x).hypot(p[1] + dy * t - y);
            if d < best {
                best = d;
                hit = Some(if mode == Mode::Edge {
                    Element::Edge(a.min(b), a.max(b))
                } else {
                    Element::Vertex(a)
                });
            }
        }
    }
    hit
}

/// Both equations for a screen-space ray are affine in homogeneous coordinates.
/// A box on one side of either plane cannot contain a hit, even across the near plane.
fn bounds_may_hit(corners: &[[f64; 4]; 8], x: f64, y: f64) -> bool {
    if corners.iter().all(|p| p[3] < NEAR_W - 1e-9) {
        return false;
    }
    for (axis, cursor) in [(0, x), (1, y)] {
        let side = |p: &[f64; 4]| p[axis] - cursor * p[3];
        if corners.iter().all(|p| side(p) > 1e-7) || corners.iter().all(|p| side(p) < -1e-7) {
            return false;
        }
    }
    true
}

/// Pick an authored instance without creating color, depth or ID images.
pub fn pick_object(
    scene: &Scene,
    assets: &HashMap<Revision, Asset>,
    cam: Camera,
    hidden: &std::collections::HashSet<String>,
    section: Option<f64>,
    x: f64,
    y: f64,
) -> Option<usize> {
    pick_object_depth(scene, assets, cam, hidden, section, x, y).map(|(index, _)| index)
}

/// The visible instance and the camera-space depth of its frontmost fragment.
pub fn pick_object_depth(
    scene: &Scene,
    assets: &HashMap<Revision, Asset>,
    cam: Camera,
    hidden: &std::collections::HashSet<String>,
    section: Option<f64>,
    x: f64,
    y: f64,
) -> Option<(usize, f64)> {
    let mut depth = f64::NEG_INFINITY;
    let mut hit = None;
    for (index, o) in scene.instances.iter().enumerate() {
        if o.viewport_click_through || hidden.contains(&o.id) {
            continue;
        }
        let asset = assets
            .get(&o.asset)
            .filter(|a| !a.geometry.colliders.is_empty());
        let Some(asset) = asset else {
            let [u, v, z, w] = cam.homogeneous(o.position_m);
            if w < NEAR_W {
                continue;
            }
            let (px, py) = (u / w, v / w);
            let (dx, dy) = ((px - x).abs(), (py - y).abs());
            if z > depth && ((dx <= 1.5 && dy < 8.) || (dy <= 1.5 && dx < 8.)) {
                depth = z;
                hit = Some(index);
            }
            continue;
        };
        let (s, c) = o.yaw_deg.to_radians().sin_cos();
        let [tx, ty, tz] = o.position_m;
        let project =
            |[u, v, w]: [f64; 3]| cam.homogeneous([tx + c * u - s * v, ty + s * u + c * v, tz + w]);
        let mut probe = |triangle: [[f64; 4]; 3], heights: [f64; 3]| {
            if let Some(([u, v, w], z)) = triangle_hit(triangle, x, y) {
                if z >= depth
                    && section
                        .is_none_or(|cut| u * heights[0] + v * heights[1] + w * heights[2] <= cut)
                {
                    depth = z;
                    hit = Some(index);
                }
            }
        };
        if let (Some(mesh), Some(tess)) = (&asset.mesh, &asset.geometry.tessellation) {
            if tess.triangles.len() > 24 {
                let (lo, hi) = mesh.bounds();
                let corners = std::array::from_fn(|i| {
                    project(std::array::from_fn(|k| if i & (1 << k) == 0 { lo[k] } else { hi[k] }))
                });
                if !bounds_may_hit(&corners, x, y) {
                    continue;
                }
            }
            let points: Vec<_> = mesh.vertices.iter().copied().map(project).collect();
            for tri in &tess.triangles {
                probe(
                    tri.map(|k| points[k]),
                    tri.map(|k| tz + mesh.vertices[k][2]),
                );
            }
        } else {
            for b in &asset.geometry.colliders {
                let corners: [[f64; 3]; 8] = std::array::from_fn(|i| {
                    std::array::from_fn(|k| {
                        b.center_m[k] + b.size_m[k] * if i & (1 << k) == 0 { -0.5 } else { 0.5 }
                    })
                });
                let points = corners.map(project);
                for [a, b, c, d] in [
                    [0, 1, 3, 2],
                    [4, 5, 7, 6],
                    [0, 1, 5, 4],
                    [2, 3, 7, 6],
                    [0, 2, 6, 4],
                    [1, 3, 7, 5],
                ] {
                    for tri in [[a, b, c], [a, c, d]] {
                        probe(tri.map(|k| points[k]), tri.map(|k| tz + corners[k][2]));
                    }
                }
            }
        }
    }
    hit.map(|index| (index, depth))
}

pub struct Viewport {
    pub image: RgbImage,
    ids: Vec<Option<usize>>,
}

impl Viewport {
    pub fn modeling(
        mesh: &Mesh,
        tess: &Tessellation,
        camera: Camera,
        mode: Mode,
        selection: &Selection,
    ) -> Self {
        let mut image = RgbImage::from_pixel(WIDTH, HEIGHT, Rgb([231, 237, 241]));
        let mut ids = vec![None; (WIDTH * HEIGHT) as usize];
        let mut depths = vec![f64::NEG_INFINITY; ids.len()];
        let points: Vec<_> = mesh.vertices.iter().map(|&p| camera.project(p)).collect();
        let colors: Vec<_> = mesh
            .faces
            .iter()
            .enumerate()
            .map(|(i, f)| {
                if selection.contains(&Element::Face(i)) {
                    [246, 168, 85]
                } else {
                    let n = mesh.normal(f);
                    let light = 0.65 + 0.35 * (n.x * 0.35 - n.y * 0.4 + n.z * 0.85).abs();
                    f.color.map(|c| (c as f64 * light).min(255.) as u8)
                }
            })
            .collect();
        for (t, &i) in tess.triangles.iter().zip(&tess.faces) {
            raster(
                &mut image,
                &mut ids,
                &mut depths,
                t.map(|v| points[v]),
                i,
                Rgb(colors[i]),
            );
        }
        let mut mark = |x: i32, y: i32, z: f64, r: i32, color: [u8; 3]| {
            for dy in -r..=r {
                for dx in -r..=r {
                    let (x, y) = (x + dx, y + dy);
                    if (0..WIDTH as i32).contains(&x)
                        && (0..HEIGHT as i32).contains(&y)
                        && z + 2. / camera.scale >= depths[y as usize * WIDTH as usize + x as usize]
                    {
                        image.put_pixel(x as u32, y as u32, Rgb(color));
                    }
                }
            }
        };
        for (i, f) in mesh.faces.iter().enumerate() {
            for (a, b) in f.edges() {
                let p = points[a];
                let q = points[b];
                let selected = selection.contains(&Element::Edge(a.min(b), a.max(b)))
                    || selection.contains(&Element::Face(i));
                let steps = (p[0] - q[0])
                    .abs()
                    .max((p[1] - q[1]).abs())
                    .ceil()
                    .clamp(1., 1600.) as usize;
                for k in 0..=steps {
                    let t = k as f64 / steps as f64;
                    let v: [f64; 3] = std::array::from_fn(|j| p[j] + (q[j] - p[j]) * t);
                    mark(
                        v[0].round() as i32,
                        v[1].round() as i32,
                        v[2],
                        if selected { 1 } else { 0 },
                        if selected {
                            [189, 82, 20]
                        } else {
                            [74, 93, 108]
                        },
                    );
                }
            }
        }
        if mode == Mode::Vertex {
            for (i, p) in points.iter().enumerate() {
                let hot = selection.contains(&Element::Vertex(i));
                mark(
                    p[0].round() as i32,
                    p[1].round() as i32,
                    p[2],
                    if hot { 4 } else { 2 },
                    if hot { [213, 90, 15] } else { [35, 57, 70] },
                );
            }
        }
        Self { image, ids }
    }

    /// Limit picking to the visible polygon and its immediate pixel neighbourhood.
    pub fn pick_mesh(
        &self,
        mesh: &Mesh,
        cam: Camera,
        mode: Mode,
        x: f64,
        y: f64,
    ) -> Option<Element> {
        if mode == Mode::Face {
            return self.at(x, y).map(Element::Face);
        }
        let mut candidates = std::collections::BTreeSet::new();
        for dy in [-5., 0., 5.] {
            for dx in [-5., 0., 5.] {
                if let Some(i) = self.at(x + dx, y + dy) {
                    candidates.insert(i);
                }
            }
        }
        nearest_component(mesh, cam, mode, x, y, candidates)
    }

    pub fn sketch(&mut self, cam: Camera, points: impl Iterator<Item = [f64; 3]>) {
        let mut prev = None;
        for v in points {
            let p = cam.project(v);
            let q = prev.unwrap_or(p);
            let steps = (p[0] - q[0])
                .abs()
                .max((p[1] - q[1]).abs())
                .ceil()
                .clamp(1., 1600.) as usize;
            for k in 0..=steps {
                let t = k as f64 / steps as f64;
                let x = (q[0] + t * (p[0] - q[0])).round() as i32;
                let y = (q[1] + t * (p[1] - q[1])).round() as i32;
                let r = if k == steps { 3 } else { 1 };
                for dy in -r..=r {
                    for dx in -r..=r {
                        if let Some(pixel) = self
                            .image
                            .get_pixel_mut_checked((x + dx) as u32, (y + dy) as u32)
                        {
                            *pixel = Rgb([177, 74, 20]);
                        }
                    }
                }
            }
            prev = Some(p);
        }
    }
    pub fn gizmo(&mut self, cam: Camera, pivot: [f64; 3]) {
        for (axis, color) in [[198, 68, 61], [40, 133, 93], [54, 112, 212]]
            .into_iter()
            .enumerate()
        {
            let (p, q) = cam.handle(pivot, axis);
            if (q[0] - p[0]).hypot(q[1] - p[1]) < 10. {
                continue;
            }
            let steps = (q[0] - p[0]).hypot(q[1] - p[1]).ceil() as usize;
            for step in 0..=steps {
                let t = step as f64 / steps as f64;
                let (x, y) = (
                    (p[0] + (q[0] - p[0]) * t).round() as i32,
                    (p[1] + (q[1] - p[1]) * t).round() as i32,
                );
                let r = if step == 38 { 4 } else { 1 };
                for dy in -r..=r {
                    for dx in -r..=r {
                        if let Some(px) = self
                            .image
                            .get_pixel_mut_checked((x + dx) as u32, (y + dy) as u32)
                        {
                            *px = Rgb(color);
                        }
                    }
                }
            }
        }
    }
    pub fn outline(&mut self, camera: Camera, corners: [[f64; 3]; 4]) {
        let p = corners.map(|point| camera.project(point));
        for i in 0..4 {
            let (a, b) = (p[i], p[(i + 1) % 4]);
            let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
            let steps = dx.abs().max(dy.abs()).ceil().clamp(1., (2 * WIDTH) as f64) as u32;
            for step in 0..=steps {
                let t = f64::from(step) / f64::from(steps);
                let x = (a[0] + t * dx).round() as i64;
                let y = (a[1] + t * dy).round() as i64;
                if x < -1 || x >= i64::from(WIDTH) || y < -1 || y >= i64::from(HEIGHT) {
                    continue;
                }
                for (u, v) in [(x, y), (x + 1, y), (x, y + 1)] {
                    if (0..i64::from(WIDTH)).contains(&u) && (0..i64::from(HEIGHT)).contains(&v) {
                        self.image
                            .put_pixel(u as u32, v as u32, Rgb([14, 129, 105]));
                    }
                }
            }
        }
    }
    pub fn at(&self, x: f64, y: f64) -> Option<usize> {
        if !(0.0..WIDTH as f64).contains(&x) || !(0.0..HEIGHT as f64).contains(&y) {
            return None;
        }
        self.ids[y as usize * WIDTH as usize + x as usize]
    }

    pub fn render(
        scene: &Scene,
        assets: &HashMap<Revision, Asset>,
        camera: Camera,
        selected: Option<&str>,
    ) -> Self {
        Self::render_visible(scene, assets, camera, selected, &Default::default(), None)
    }
    pub fn render_visible(
        scene: &Scene,
        assets: &HashMap<Revision, Asset>,
        camera: Camera,
        selected: Option<&str>,
        hidden: &std::collections::HashSet<String>,
        section: Option<f64>,
    ) -> Self {
        let mut view = Self::draw_scene(scene, assets, camera, selected, None, hidden, section);
        let [x, y, yaw] = scene.registration.robot_xy_yaw;
        let (sin, cos) = yaw.to_radians().sin_cos();
        let tip = [x + 0.32 * cos, y + 0.32 * sin, 0.01];
        let left = [
            x - 0.13 * cos - 0.16 * sin,
            y - 0.13 * sin + 0.16 * cos,
            0.01,
        ];
        let right = [
            x - 0.13 * cos + 0.16 * sin,
            y - 0.13 * sin - 0.16 * cos,
            0.01,
        ];
        view.outline(camera, [tip, left, right, tip]);
        for pose in scene.registration.fixed_cameras.values() {
            let [x, y, z, ..] = *pose;
            view.outline(
                camera,
                [
                    [x - 0.08, y - 0.08, z],
                    [x + 0.08, y - 0.08, z],
                    [x + 0.08, y + 0.08, z],
                    [x - 0.08, y + 0.08, z],
                ],
            );
        }
        view
    }

    pub fn render_bindings(
        scene: &Scene,
        assets: &HashMap<Revision, Asset>,
        camera: Camera,
        selected: Option<&str>,
        support: Option<&super::validation::Support>,
    ) -> Self {
        Self::draw_scene(
            scene,
            assets,
            camera,
            selected,
            support,
            &Default::default(),
            None,
        )
    }
    fn draw_scene(
        scene: &Scene,
        assets: &HashMap<Revision, Asset>,
        camera: Camera,
        selected: Option<&str>,
        support: Option<&super::validation::Support>,
        hidden: &std::collections::HashSet<String>,
        section: Option<f64>,
    ) -> Self {
        let mut image = RgbImage::from_pixel(WIDTH, HEIGHT, Rgb([238, 241, 244]));
        let mut ids = vec![None; (WIDTH * HEIGHT) as usize];
        let mut depths = vec![f64::NEG_INFINITY; ids.len()];
        let [hx, hy] = scene.room_m.map(|m| m / 2.);
        for y in 0..HEIGHT {
            for x in 0..WIDTH {
                let [u, v] = camera.floor(x as f64 + 0.5, y as f64 + 0.5, 0.);
                if u.abs() > hx || v.abs() > hy {
                    continue;
                }
                let line = 0.65 / camera.scale;
                let distance = |d: f64| (d - (d * 2.).round() / 2.).abs();
                let color = if hx - u.abs() < line * 2. || hy - v.abs() < line * 2. {
                    [115, 132, 143]
                } else if v.abs() < line {
                    [185, 102, 101]
                } else if u.abs() < line {
                    [69, 143, 135]
                } else if distance(u) < line || distance(v) < line {
                    [200, 210, 215]
                } else {
                    [250, 251, 252]
                };
                image.put_pixel(x, y, Rgb(color));
            }
        }
        for (index, item) in scene.instances.iter().enumerate() {
            if hidden.contains(&item.id) {
                continue;
            }
            let active = Some(item.id.as_str()) == selected;
            let base: [u8; 3] = if active {
                if support.is_some() {
                    [212, 105, 45]
                } else {
                    [50, 148, 195]
                }
            } else {
                [136, 158, 170]
            };
            let (sa, ca) = item.yaw_deg.to_radians().sin_cos();
            let [tx, ty, tz] = item.position_m;
            let Some(asset) = assets
                .get(&item.asset)
                .filter(|a| !a.geometry.colliders.is_empty())
            else {
                // A cross locates unmeasured assets without inventing a physical extent.
                let [u, v, z] = camera.project(item.position_m);
                for d in -7_i32..=7 {
                    for (i, j) in [(u as i32 + d, v as i32), (u as i32, v as i32 + d)] {
                        if i >= 0 && j >= 0 && i < WIDTH as i32 && j < HEIGHT as i32 {
                            let n = j as usize * WIDTH as usize + i as usize;
                            if z >= depths[n] {
                                ids[n] = Some(index);
                                depths[n] = z;
                                image.put_pixel(
                                    i as u32,
                                    j as u32,
                                    Rgb(if active {
                                        [20, 115, 190]
                                    } else {
                                        [192, 122, 58]
                                    }),
                                );
                            }
                        }
                    }
                }
                continue;
            };
            if let (Some(mesh), Some(tess)) = (&asset.mesh, &asset.geometry.tessellation) {
                let points: Vec<_> = mesh
                    .vertices
                    .iter()
                    .map(|&[x, y, z]| {
                        camera.project([tx + ca * x - sa * y, ty + sa * x + ca * y, tz + z])
                    })
                    .collect();
                for (t, &face) in tess.triangles.iter().zip(&tess.faces) {
                    let f = &mesh.faces[face];
                    let n = mesh.normal(f);
                    let color = f
                        .color
                        .map(|v| ((v as f64) * (0.67 + 0.33 * n.z.abs())).round() as u8);
                    let color = if active {
                        [color[0] / 2, (color[1] / 2) + 86, (color[2] / 2) + 110]
                    } else {
                        color
                    };
                    clip_triangle(
                        t.map(|i| points[i]),
                        t.map(|i| tz + mesh.vertices[i][2]),
                        section,
                        |triangle| {
                            raster(
                                &mut image,
                                &mut ids,
                                &mut depths,
                                triangle,
                                index,
                                Rgb(color),
                            )
                        },
                    );
                }
                continue;
            }
            let base = asset.photo_srgb().unwrap_or(base);
            for body in &asset.geometry.colliders {
                let bound_surface =
                    support
                        .filter(|link| link.instance == item.id)
                        .and_then(|link| {
                            asset.geometry.surfaces.iter().find(|surface| {
                                surface.name == link.surface
                                    && (surface.center_m[2]
                                        - body.center_m[2]
                                        - body.size_m[2] / 2.)
                                        .abs()
                                        < 1e-7
                            })
                        });

                let points: [[f64; 3]; 8] = std::array::from_fn(|i| {
                    let [x, y, z]: [f64; 3] = std::array::from_fn(|k| {
                        body.center_m[k]
                            + body.size_m[k] * if i & (1 << k) == 0 { -0.5 } else { 0.5 }
                    });
                    camera.project([tx + ca * x - sa * y, ty + sa * x + ca * y, tz + z])
                });
                for (face, shade) in [
                    ([0, 1, 3, 2], 0.65),
                    ([4, 5, 7, 6], 1.18),
                    ([0, 1, 5, 4], 0.88),
                    ([2, 3, 7, 6], 0.86),
                    ([0, 2, 6, 4], 0.72),
                    ([1, 3, 7, 5], 0.81),
                ] {
                    let face_color = if bound_surface.is_some() && face == [4, 5, 7, 6] {
                        [36u8, 155, 128]
                    } else {
                        base
                    };
                    let color = Rgb(face_color.map(|v| (v as f64 * shade).min(255.) as u8));
                    for tri in [[face[0], face[1], face[2]], [face[0], face[2], face[3]]] {
                        let [a, b, c] = tri.map(|i| points[i]);
                        let heights = tri.map(|i| {
                            tz + body.center_m[2]
                                + body.size_m[2] * if i & 4 == 0 { -0.5 } else { 0.5 }
                        });
                        clip_triangle([a, b, c], heights, section, |triangle| {
                            raster(&mut image, &mut ids, &mut depths, triangle, index, color)
                        });
                    }
                }
            }
        }
        if support.is_some() {
            if let Some(obj) = scene
                .instances
                .iter()
                .find(|i| Some(i.id.as_str()) == selected)
            {
                let [x, y, _] = camera.project(obj.position_m);
                for (sx, sy) in [(-1, -1), (-1, 1), (1, -1), (1, 1)] {
                    for d in 4..=10 {
                        for (dx, dy) in [(sx * 10, sy * d), (sx * d, sy * 10)] {
                            let (cx, cy) = (x as i32 + dx, y as i32 + dy);
                            if cx >= 0 && cy >= 0 && cx < WIDTH as i32 && cy < HEIGHT as i32 {
                                image.put_pixel(cx as u32, cy as u32, Rgb([199, 88, 23]));
                            }
                        }
                    }
                }
            }
        }
        Self { image, ids }
    }
}

#[cfg(test)]
mod perspective_tests {
    use super::*;

    fn close(actual: f64, expected: f64) {
        assert!((actual - expected).abs() < 1e-8, "{actual} vs {expected}");
    }

    #[test]
    fn box_selection_respects_foreground_geometry_and_drag_direction() {
        let mesh = Mesh::primitive(0);
        let tess = mesh.tessellate().unwrap();
        let mut camera = Camera::for_mesh(&mesh);
        camera.planar();
        let rect = [[800., 448.], [0., 0.]];
        let pick = |mode, bounds| box_select_components(&mesh, &tess, camera, mode, bounds);
        assert_eq!(pick(Mode::Face, rect), Selection::from([Element::Face(1)]));
        assert_eq!(pick(Mode::Vertex, rect), (4..8).map(Element::Vertex).collect());
        assert_eq!(pick(Mode::Edge, rect).len(), 4);
        let [x, y, _] = camera.project(mesh.vertices[5]);
        assert_eq!(pick(Mode::Vertex, [[x-1.,y-1.],[x+1.,y+1.]]), Selection::from([Element::Vertex(5)]));
        assert!(pick(Mode::Face, [[0.,0.],[1.,1.]]).is_empty());
        let oblique = Camera::for_mesh(&mesh).with_perspective(true);
        let faces = box_select_components(&mesh, &tess, oblique, Mode::Face, rect);
        assert_eq!(faces.len(), 3);
        assert!(!faces.contains(&Element::Face(0)));
    }

    #[test]
    fn projected_floor_and_constrained_drag_agree_with_world_geometry() {
        let camera = Camera::architectural([10., 14.], 3.);
        for point in [[-3., -5., 0.], [3., 4., 0.8], [-1., 2., 2.3]] {
            let [x, y, _] = camera.project(point);
            let [u, v] = camera.plane_hit(x, y, point[2]).unwrap();
            close(u, point[0]);
            close(v, point[1]);
            for axis in 0..3 {
                let mut end = point;
                end[axis] += 0.37;
                let [a, b, _] = camera.project(end);
                close(camera.axis_distance_at(point, axis, [x, y], [a, b]), 0.37);
            }
        }
        assert!(camera.plane_hit(400., -10000., 0.).is_none());
    }

    #[test]
    fn constrained_plane_motion_tracks_the_pointer_in_perspective_and_axis_views() {
        let pivot = [1.3, -2.1, 0.9];
        let camera = Camera::architectural([10., 14.], 3.);
        for normal in 0..3 {
            let mut axis_view = camera;
            axis_view.align_axis(normal, true);
            for cam in [camera, axis_view] {
                let mut a = [0.2, 0.11, -0.36];
                let mut delta = [-0.27, 0.43, 0.16];
                a[normal] = 0.;
                delta[normal] = 0.;
                let project = |offset: [f64; 3]| {
                    let [x, y, _] = cam.project(std::array::from_fn(|k| pivot[k] + offset[k]));
                    [x, y]
                };
                let start = project(a);
                let end = project(std::array::from_fn(|k| a[k] + delta[k]));
                let measured = cam.plane_delta(pivot, normal, start, end).unwrap();
                for k in 0..3 { close(measured[k], delta[k]); }
            }
            assert!(axis_view.plane_delta(pivot, (normal+1)%3, [420., 170.], [409., 230.]).is_none());
        }
    }

    #[test]
    fn cardinal_grids_measure_world_coordinates_and_reject_parallel_floor_drops() {
        let mut camera = Camera::architectural([8., 10.], 2.5);
        camera.pan(45., -32.);
        for normal in 0..3 {
            for positive in [true, false] {
                camera.align_axis(normal, positive);
                let mut point = [0.74, -0.52, 1.26];
                point[normal] = 0.;
                let [x, y, _] = camera.project(point);
                let [a, b] = camera.grid_axes();
                let [u, v, w] = camera.grid_coordinates(x, y);
                close(u / w, point[a]);
                close(v / w, point[b]);
                assert_eq!(camera.plane_hit(x, y, 0.).is_some(), normal == 2);
            }
        }
    }

    #[test]
    fn mesh_bounds_allow_grazing_hits_and_near_plane_crossings() {
        let box_corners = |depths: [f64; 2]| {
            std::array::from_fn(|i| {
                let w = depths[i >> 2];
                let x = [-1., 1.][i & 1];
                let y = [-1., 1.][(i >> 1) & 1];
                [400. * w + x, 200. * w + y, 0., w]
            })
        };
        let in_front = box_corners([1., 2.]);
        assert!(bounds_may_hit(&in_front, 401., 201.));
        assert!(!bounds_may_hit(&in_front, 403., 200.));
        assert!(bounds_may_hit(&box_corners([-1., 1.]), 400., 200.));
        assert!(!bounds_may_hit(&box_corners([-2., -1.]), 400., 200.));
    }

    #[test]
    fn perspective_picking_returns_world_weights_and_rejects_hidden_depths() {
        let camera = Camera::architectural([5., 5.], 3.);
        let vertices = [[-1.5, -2., 0.], [1.5, 1., 0.], [0., 0., 3.]];
        let expected = [0.2, 0.3, 0.5];
        let point = std::array::from_fn(|k| (0..3).map(|i| vertices[i][k] * expected[i]).sum());
        let [x, y, z] = camera.project(point);
        let (bary, depth) = triangle_hit(vertices.map(|p| camera.homogeneous(p)), x, y).unwrap();
        close(depth, z);
        for k in 0..3 {
            close(bary[k], expected[k]);
        }
        let look = camera.view_direction();
        let eye_distance = FOCAL_PX / camera.scale;
        let beyond = vertices.map(|p| std::array::from_fn(|k| p[k] + look[k] * eye_distance * 3.));
        assert!(triangle_hit(beyond.map(|p| camera.homogeneous(p)), x, y).is_none());
        assert!(camera.segment(beyond[0], beyond[1]).is_none());
        assert!(camera.segment(vertices[0], beyond[0]).is_some());
    }
}
