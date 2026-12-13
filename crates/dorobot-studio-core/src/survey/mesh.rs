//! Indexed polygon authoring in metres, Z up. Identical vertex indices express shared topology.
use super::asset::Collider;
use anyhow::{bail, ensure, Context, Result};
use glam::{DQuat, DVec3};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

mod interchange;
mod quads;
pub use interchange::{export_mesh, import_mesh};
type Ids = BTreeSet<usize>;
pub const CLAY: [u8; 3] = [155, 178, 187];
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Mesh {
    pub vertices: Vec<[f64; 3]>,
    pub faces: Vec<Face>,
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Face {
    pub indices: Vec<usize>,
    pub color: [u8; 3],
    #[serde(default, skip_serializing_if = "SurfaceFinish::is_default")]
    pub finish: SurfaceFinish,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct SurfaceFinish {
    pub roughness: f32,
    pub metallic: f32,
}

impl Default for SurfaceFinish {
    fn default() -> Self {
        Self { roughness: 0.65, metallic: 0.0 }
    }
}

impl SurfaceFinish {
    fn is_default(&self) -> bool {
        *self == Self::default()
    }

    fn valid(self) -> bool {
        (0.0..=1.0).contains(&self.roughness) && (0.0..=1.0).contains(&self.metallic)
    }
}
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Tessellation {
    pub triangles: Vec<[usize; 3]>,
    pub faces: Vec<usize>,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    Vertex,
    Edge,
    Face,
}
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Element {
    Vertex(usize),
    Edge(usize, usize),
    Face(usize),
}
pub type Selection = BTreeSet<Element>;
pub enum Tool {
    Move,
    Rotate,
    Scale,
    Extrude,
    Inset,
    Subdivide,
    Duplicate,
    Delete,
    Merge,
    Fill,
    Reverse,
    Paint([u8; 3]),
    SetFinish(SurfaceFinish),
    Dissolve,
    LoopCut,
    Split,
    Bevel,
    Mirror,
    Bridge,
    TrisToQuads,
}
fn edge(a: usize, b: usize) -> (usize, usize) {
    (a.min(b), a.max(b))
}
impl Face {
    fn new(indices: Vec<usize>) -> Self {
        Self {
            indices,
            color: CLAY,
            finish: SurfaceFinish::default(),
        }
    }
    pub fn edges(&self) -> impl Iterator<Item = (usize, usize)> + '_ {
        self.indices
            .iter()
            .copied()
            .zip(self.indices.iter().copied().cycle().skip(1))
            .take(self.indices.len())
    }
}
impl Mesh {
    pub fn from_boxes(bodies: &[Collider]) -> Self {
        let mut m = Self::default();
        for b in bodies {
            let start = m.vertices.len();
            for i in 0..8 {
                m.vertices.push(std::array::from_fn(|k| {
                    b.center_m[k] + b.size_m[k] * if i & (1 << k) == 0 { -0.5 } else { 0.5 }
                }));
            }
            for f in [
                [0, 2, 3, 1],
                [4, 5, 7, 6],
                [0, 1, 5, 4],
                [1, 3, 7, 5],
                [3, 2, 6, 7],
                [2, 0, 4, 6],
            ] {
                m.faces.push(Face::new(f.map(|v| v + start).to_vec()));
            }
        }
        m
    }
    pub fn primitive(kind: usize) -> Self {
        if kind == 0 {
            return Self::from_boxes(&[Collider {
                name: "Cube".into(),
                center_m: [0., 0., 0.25],
                size_m: [0.5; 3],
            }]);
        }
        if kind == 1 {
            return Self {
                vertices: vec![
                    [-0.25, -0.25, 0.],
                    [0.25, -0.25, 0.],
                    [0.25, 0.25, 0.],
                    [-0.25, 0.25, 0.],
                ],
                faces: vec![Face::new(vec![0, 1, 2, 3])],
            };
        }
        let n = 24;
        let mut m = Self::default();
        let rings = if kind == 3 { 11 } else { 2 };
        for j in 0..rings {
            let (r, z) = if kind == 3 {
                let phi = std::f64::consts::PI * (j + 1) as f64 / 12.;
                (0.25 * phi.sin(), 0.25 * (1. - phi.cos()))
            } else {
                (0.25, 0.5 * j as f64)
            };
            for i in 0..n {
                let (s, c) = (std::f64::consts::TAU * i as f64 / n as f64).sin_cos();
                m.vertices.push([r * c, r * s, z]);
            }
        }
        for j in 0..rings - 1 {
            for i in 0..n {
                let a = j * n + i;
                let b = j * n + (i + 1) % n;
                m.faces.push(Face::new(vec![a, b, b + n, a + n]));
            }
        }
        let end = (rings - 1) * n;
        if kind == 3 {
            let p = m.vertices.len();
            m.vertices.extend([[0., 0., 0.], [0., 0., 0.5]]);
            for i in 0..n {
                let b = (i + 1) % n;
                m.faces.push(Face::new(vec![p, b, i]));
                m.faces.push(Face::new(vec![end + i, end + b, p + 1]));
            }
        } else {
            m.faces.push(Face::new((0..n).rev().collect()));
            m.faces.push(Face::new((end..end + n).collect()));
        }
        m
    }
    fn point(&self, i: usize) -> DVec3 {
        self.vertices[i].into()
    }
    fn mean(&self, indices: impl Iterator<Item = usize>) -> DVec3 {
        let mut sum = DVec3::ZERO;
        let mut n = 0;
        for i in indices {
            sum += self.point(i);
            n += 1;
        }
        sum / n as f64
    }
    pub fn bounds(&self) -> ([f64; 3], [f64; 3]) {
        let (mut lo, mut hi) = (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY));
        for &p in &self.vertices {
            lo = lo.min(p.into());
            hi = hi.max(p.into());
        }
        (lo.into(), hi.into())
    }
    pub fn selected_area_m2(&self, tess: &Tessellation, selection: &Selection) -> f64 {
        tess.triangles
            .iter()
            .zip(&tess.faces)
            .filter(|(_, face)| selection.contains(&Element::Face(**face)))
            .map(|(&[a, b, c], _)| {
                let origin = self.point(a);
                (self.point(b) - origin).cross(self.point(c) - origin).length() * 0.5
            })
            .sum()
    }
    pub fn selected_length_m(&self, selection: &Selection) -> f64 {
        selection.iter().filter_map(|element| match element {
            Element::Edge(a, b) => Some(self.point(*a).distance(self.point(*b))),
            _ => None,
        }).sum()
    }
    pub fn normal(&self, f: &Face) -> DVec3 {
        let base = self.point(f.indices[0]);
        f.edges()
            .map(|(a, b)| (self.point(a) - base).cross(self.point(b) - base))
            .sum::<DVec3>()
            .normalize_or_zero()
    }
    pub fn tessellate(&self) -> Result<Tessellation> {
        ensure!(
            !self.faces.is_empty() && self.faces.len() <= 500_000 && self.vertices.len() <= 500_000,
            "Use a mesh with 1 to 500,000 faces and up to 500,000 vertices"
        );
        ensure!(
            self.vertices
                .iter()
                .flatten()
                .all(|x| x.is_finite() && x.abs() < 1e6),
            "Invalid vertex coordinate"
        );
        let mut out = Tessellation::default();
        for (i, f) in self.faces.iter().enumerate() {
            ensure!(f.finish.valid(), "Invalid surface finish on face {}", i + 1);
            let ids = &f.indices;
            ensure!(
                (3..=4096).contains(&ids.len()) && ids.iter().all(|v| *v < self.vertices.len()),
                "Invalid indices on face {}",
                i + 1
            );
            let n = self.normal(f);
            ensure!(n.length_squared() > 0.5, "Collapsed face {}", i + 1);
            if ids.len() == 3 {
                out.triangles.push([ids[0], ids[1], ids[2]]);
                out.faces.push(i);
                continue;
            }
            ensure!(
                ids.iter().collect::<BTreeSet<_>>().len() == ids.len(),
                "Repeated vertex on face {}",
                i + 1
            );
            let drop = n.abs().max_element();
            let (u, v) = if drop == n.x.abs() {
                (1, 2)
            } else if drop == n.y.abs() {
                (2, 0)
            } else {
                (0, 1)
            };
            let xy: Vec<_> = ids
                .iter()
                .flat_map(|&j| [self.vertices[j][u], self.vertices[j][v]])
                .collect();
            let tris = earcutr::earcut(&xy, &[], 2)
                .map_err(|_| anyhow::anyhow!("Cannot triangulate face {}", i + 1))?;
            ensure!(!tris.is_empty(), "Cannot triangulate empty face");
            for t in tris.chunks_exact(3) {
                let mut a = [ids[t[0]], ids[t[1]], ids[t[2]]];
                if (self.point(a[1]) - self.point(a[0]))
                    .cross(self.point(a[2]) - self.point(a[0]))
                    .dot(n)
                    < 0.
                {
                    a.swap(1, 2);
                }
                out.triangles.push(a);
                out.faces.push(i);
            }
        }
        Ok(out)
    }
    pub fn all(&self, mode: Mode) -> Selection {
        match mode {
            Mode::Vertex => (0..self.vertices.len()).map(Element::Vertex).collect(),
            Mode::Face => (0..self.faces.len()).map(Element::Face).collect(),
            Mode::Edge => self
                .faces
                .iter()
                .flat_map(Face::edges)
                .map(|(a, b)| {
                    let (a, b) = edge(a, b);
                    Element::Edge(a, b)
                })
                .collect(),
        }
    }
    pub fn selected_vertices(&self, s: &Selection) -> Ids {
        let mut out = Ids::new();
        for e in s {
            match *e {
                Element::Vertex(i) => {
                    out.insert(i);
                }
                Element::Edge(a, b) => {
                    out.extend([a, b]);
                }
                Element::Face(i) => out.extend(self.faces[i].indices.iter().copied()),
            }
        }
        out
    }
    /// Expand the selection across polygon edges. Coincident, unwelded vertices stay separate.
    pub fn select_linked(&self, mode: Mode, selection: &Selection) -> Selection {
        if selection.is_empty() {
            return Selection::new();
        }
        let mut neighbors = vec![Vec::new(); self.vertices.len()];
        for (a, b) in self.faces.iter().flat_map(Face::edges) {
            neighbors[a].push(b);
            neighbors[b].push(a);
        }
        let mut pending: Vec<_> = self.selected_vertices(selection).into_iter().collect();
        let mut linked = vec![false; self.vertices.len()];
        while let Some(vertex) = pending.pop() {
            if !std::mem::replace(&mut linked[vertex], true) {
                pending.extend_from_slice(&neighbors[vertex]);
            }
        }
        self.all(mode)
            .into_iter()
            .filter(|element| match *element {
                Element::Vertex(a) | Element::Edge(a, _) => linked[a],
                Element::Face(i) => linked[self.faces[i].indices[0]],
            })
            .collect()
    }
    fn push_point(&mut self, p: DVec3) -> usize {
        self.vertices.push(p.into());
        self.vertices.len() - 1
    }
    fn compact(&mut self) {
        let used: Ids = self
            .faces
            .iter()
            .flat_map(|f| f.indices.iter().copied())
            .collect();
        let map: BTreeMap<_, _> = used
            .iter()
            .copied()
            .enumerate()
            .map(|(new, old)| (old, new))
            .collect();
        self.vertices = used.iter().map(|&i| self.vertices[i]).collect();
        for f in &mut self.faces {
            for v in &mut f.indices {
                *v = map[v];
            }
        }
    }
    pub fn add_polygon(&mut self, points: &[(Option<usize>, [f64; 3])]) -> Result<usize> {
        ensure!(
            (3..=4096).contains(&points.len()),
            "Mark at least three distinct corners"
        );
        let mut face = vec![];
        for &(existing, position) in points {
            let i = match existing {
                Some(i) => {
                    ensure!(i < self.vertices.len(), "Missing vertex");
                    i
                }
                None => self.push_point(position.into()),
            };
            face.push(i);
        }
        self.faces.push(Face::new(face));
        Ok(self.faces.len() - 1)
    }
    /// The mean normal of the selected faces, or of the faces touching the selected vertices
    /// and edges. `None` when the normals cancel, as for opposite faces of a box.
    pub fn selection_normal(&self, s: &Selection) -> Option<DVec3> {
        let verts = self.selected_vertices(s);
        let faces: Ids = s
            .iter()
            .filter_map(|e| if let Element::Face(i) = e { Some(*i) } else { None })
            .collect();
        let dir = self
            .faces
            .iter()
            .enumerate()
            .filter(|(i, f)| {
                faces.contains(i) || (faces.is_empty() && f.indices.iter().any(|v| verts.contains(v)))
            })
            .map(|(_, f)| self.normal(f))
            .sum::<DVec3>()
            .normalize_or_zero();
        (dir.length_squared() > 0.5).then_some(dir)
    }

    /// The caller edits a draft and validates before adding one undo checkpoint.
    pub fn edit(&mut self, s: &mut Selection, tool: Tool, axis: usize, amount: f64) -> Result<()> {
        ensure!(axis <= 3 && amount.is_finite(), "Enter a finite amount");
        ensure!(
            !s.is_empty(),
            "Select a vertex, edge or face in the viewport"
        );
        let verts = self.selected_vertices(s);
        let faces: Ids = s
            .iter()
            .filter_map(|e| {
                if let Element::Face(i) = e {
                    Some(*i)
                } else {
                    None
                }
            })
            .collect();
        let mut dir = [DVec3::X, DVec3::Y, DVec3::Z][axis.min(2)];
        if axis == 3
            && matches!(
                tool,
                Tool::Move | Tool::Rotate | Tool::Extrude | Tool::Duplicate
            )
        {
            let selected = self.faces.iter().enumerate().filter(|(i, f)| {
                faces.contains(i)
                    || (faces.is_empty() && f.indices.iter().any(|v| verts.contains(v)))
            });
            dir = selected
                .map(|(_, f)| self.normal(f))
                .sum::<DVec3>()
                .normalize_or_zero();
            ensure!(
                dir.length_squared() > 0.5,
                "The selected normals cancel. Choose X, Y or Z"
            );
        }
        match tool {
            Tool::Move | Tool::Rotate | Tool::Scale => {
                let center = self.mean(verts.iter().copied());
                let rot = DQuat::from_axis_angle(dir, amount.to_radians());
                if matches!(tool, Tool::Scale) {
                    ensure!(amount.abs() > 1e-9, "Scale must be nonzero");
                }
                for i in verts {
                    let p = self.point(i);
                    let mut d = p - center;
                    self.vertices[i] = match tool {
                        Tool::Move => p + dir * amount,
                        Tool::Rotate => center + rot * d,
                        _ => {
                            if axis == 3 {
                                d *= amount;
                            } else {
                                d[axis] *= amount;
                            }
                            center + d
                        }
                    }
                    .into();
                }
            }
            Tool::Extrude | Tool::Duplicate => {
                ensure!(!faces.is_empty(), "Select faces to extrude or duplicate");
                ensure!(
                    amount != 0. || matches!(tool, Tool::Duplicate),
                    "Extrusion distance must be nonzero"
                );
                let map: BTreeMap<_, _> = verts
                    .iter()
                    .map(|&i| (i, self.push_point(self.point(i) + dir * amount)))
                    .collect();
                let mut borders = BTreeMap::new();
                let mut caps = Selection::new();
                for &i in &faces {
                    let f = self.faces[i].clone();
                    for (a, b) in f.edges() {
                        let e = borders.entry(edge(a, b)).or_insert((0, a, b, f.color, f.finish));
                        e.0 += 1;
                    }
                    let cap = Face {
                        indices: f.indices.iter().map(|v| map[v]).collect(),
                        color: f.color,
                        finish: f.finish,
                    };
                    if matches!(tool, Tool::Duplicate) {
                        caps.insert(Element::Face(self.faces.len()));
                        self.faces.push(cap);
                    } else {
                        self.faces[i] = cap;
                        caps.insert(Element::Face(i));
                    }
                }
                if matches!(tool, Tool::Extrude) {
                    ensure!(
                        borders.values().any(|e| e.0 == 1),
                        "Select a region with an open perimeter"
                    );
                    if axis < 3 {
                        // A perimeter edge parallel to the extrusion would sweep a zero-area side.
                        for &(count, a, b, ..) in borders.values() {
                            let along = (self.point(b) - self.point(a)).normalize_or_zero();
                            ensure!(
                                count != 1 || along.cross(dir).length_squared() > 1e-6,
                                "Extruding along {} would flatten a side of this selection. Choose Normal or another axis",
                                ["X", "Y", "Z"][axis]
                            );
                        }
                    }
                    for (_, (count, a, b, color, finish)) in borders {
                        if count == 1 {
                            self.faces.push(Face {
                                indices: vec![a, b, map[&b], map[&a]],
                                color,
                                finish,
                            });
                        }
                    }
                    self.compact();
                }
                *s = caps;
            }
            Tool::Inset => {
                ensure!(
                    !faces.is_empty() && (0.0..1.0).contains(&amount) && amount > 0.,
                    "Select faces and enter an inset fraction between 0 and 1"
                );
                for i in faces {
                    let f = self.faces[i].clone();
                    let c = self.mean(f.indices.iter().copied());
                    let ring: Vec<_> = f
                        .indices
                        .iter()
                        .map(|&v| self.push_point(self.point(v).lerp(c, amount)))
                        .collect();
                    for (k, (a, b)) in f.edges().enumerate() {
                        self.faces.push(Face {
                            indices: vec![a, b, ring[(k + 1) % ring.len()], ring[k]],
                            color: f.color,
                            finish: f.finish,
                        });
                    }
                    self.faces[i].indices = ring;
                }
            }
            Tool::Subdivide => {
                let mut splits = BTreeMap::new();
                for e in s.iter() {
                    let edges: Vec<_> = match e {
                        Element::Face(i) => self.faces[*i].edges().collect(),
                        Element::Edge(a, b) => vec![(*a, *b)],
                        _ => bail!("Select edges or faces to subdivide"),
                    };
                    for (a, b) in edges {
                        splits.entry(edge(a, b)).or_insert_with(|| {
                            self.push_point((self.point(a) + self.point(b)) * 0.5)
                        });
                    }
                }
                s.clear();
                let original = self.faces.len();
                for i in 0..original {
                    let f = self.faces[i].clone();
                    if faces.contains(&i) {
                        let c = self.push_point(self.mean(f.indices.iter().copied()));
                        let n = f.indices.len();
                        for k in 0..n {
                            let a = f.indices[k];
                            let quad = Face {
                                indices: vec![
                                    a,
                                    splits[&edge(a, f.indices[(k + 1) % n])],
                                    c,
                                    splits[&edge(a, f.indices[(k + n - 1) % n])],
                                ],
                                color: f.color,
                                finish: f.finish,
                            };
                            let id = if k == 0 {
                                self.faces[i] = quad;
                                i
                            } else {
                                self.faces.push(quad);
                                self.faces.len() - 1
                            };
                            s.insert(Element::Face(id));
                        }
                    } else {
                        self.faces[i].indices = f
                            .edges()
                            .flat_map(|(a, b)| {
                                std::iter::once(a).chain(splits.get(&edge(a, b)).copied())
                            })
                            .collect();
                    }
                }
                if faces.is_empty() {
                    for ((a, b), m) in splits {
                        for v in [a, b] {
                            let (x, y) = edge(v, m);
                            s.insert(Element::Edge(x, y));
                        }
                    }
                }
            }
            Tool::Delete => {
                self.faces = std::mem::take(&mut self.faces)
                    .into_iter()
                    .enumerate()
                    .filter(|(i, f)| {
                        !faces.contains(i)
                            && !f.indices.iter().any(|&v| s.contains(&Element::Vertex(v)))
                            && !f.edges().any(|(a, b)| {
                                let (x, y) = edge(a, b);
                                s.contains(&Element::Edge(x, y))
                            })
                    })
                    .map(|(_, f)| f)
                    .collect();
                self.compact();
                s.clear();
            }
            Tool::Merge => {
                ensure!(verts.len() >= 2, "Select at least two vertices");
                let keep = *verts.first().unwrap();
                self.vertices[keep] = self.mean(verts.iter().copied()).into();
                for f in &mut self.faces {
                    for i in &mut f.indices {
                        if verts.contains(i) {
                            *i = keep;
                        }
                    }
                    f.indices.dedup();
                    if f.indices.len() > 1 && f.indices.first() == f.indices.last() {
                        f.indices.pop();
                    }
                }
                self.faces.retain(|f| f.indices.len() >= 3);
                self.compact();
                s.clear();
            }
            Tool::Fill => {
                ensure!(verts.len() >= 3, "Select at least three boundary vertices");
                let mut adjacent: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
                let mut uses = BTreeMap::new();
                for f in &self.faces {
                    for (a, b) in f.edges() {
                        let e = uses.entry(edge(a, b)).or_insert((0, a, b));
                        e.0 += 1;
                    }
                }
                for (_, (count, a, b)) in uses {
                    if count == 1 && verts.contains(&a) && verts.contains(&b) {
                        adjacent.entry(b).or_default().push(a);
                    }
                }
                let start = *verts.first().unwrap();
                let mut ring = vec![start];
                let mut seen = Ids::from([start]);
                loop {
                    let next = adjacent
                        .get(ring.last().unwrap())
                        .filter(|x| x.len() == 1)
                        .context("Select one complete open boundary")?[0];
                    if next == start {
                        break;
                    }
                    ensure!(seen.insert(next), "Boundary intersects itself");
                    ring.push(next);
                }
                ensure!(
                    ring.len() == verts.len(),
                    "Select one complete open boundary"
                );
                s.clear();
                s.insert(Element::Face(self.faces.len()));
                self.faces.push(Face::new(ring));
            }
            Tool::Bridge => {
                let picked: Vec<_> = s
                    .iter()
                    .filter_map(|e| {
                        if let Element::Edge(a, b) = e {
                            Some((*a, *b))
                        } else {
                            None
                        }
                    })
                    .collect();
                ensure!(
                    picked.len() == 2 && verts.len() == 4,
                    "Select two disjoint boundary edges"
                );
                let oriented = |key| -> Result<(usize, usize)> {
                    let owners: Vec<_> = self
                        .faces
                        .iter()
                        .flat_map(Face::edges)
                        .filter(|&(a, b)| edge(a, b) == key)
                        .collect();
                    ensure!(owners.len() == 1, "Bridge requires two open edges");
                    Ok(owners[0])
                };
                let (a, b) = oriented(picked[0])?;
                let (c, d) = oriented(picked[1])?;
                s.clear();
                s.insert(Element::Face(self.faces.len()));
                self.faces.push(Face::new(vec![b, a, d, c]));
            }
            Tool::Mirror => {
                ensure!(axis < 3, "Choose a mirror axis");
                let center = self.mean(verts.iter().copied());
                for &v in &verts {
                    self.vertices[v][axis] = 2. * center[axis] - self.vertices[v][axis];
                }
                for f in &mut self.faces {
                    if f.indices.iter().all(|v| verts.contains(v)) {
                        f.indices.reverse();
                    }
                }
            }
            Tool::Split => {
                ensure!(
                    verts.len() == 2 && s.iter().all(|e| matches!(e, Element::Vertex(_))),
                    "Select two vertices on one face"
                );
                let mut it = verts.iter();
                let (a, b) = (*it.next().unwrap(), *it.next().unwrap());
                let i = self
                    .faces
                    .iter()
                    .position(|f| {
                        f.indices.contains(&a)
                            && f.indices.contains(&b)
                            && !f.edges().any(|(x, y)| edge(x, y) == edge(a, b))
                    })
                    .context("Vertices must share a face and cannot be neighbours")?;
                let mut ring = self.faces[i].indices.clone();
                let start = ring.iter().position(|&v| v == a).unwrap();
                ring.rotate_left(start);
                let end = ring.iter().position(|&v| v == b).unwrap();
                let mut other = ring[end..].to_vec();
                other.push(a);
                self.faces[i].indices = ring[..=end].to_vec();
                self.faces.push(Face {
                    indices: other,
                    color: self.faces[i].color,
                    finish: self.faces[i].finish,
                });
                s.clear();
                s.insert(Element::Edge(a, b));
            }
            Tool::Bevel => {
                ensure!(
                    amount > 0. && amount < 0.5,
                    "Enter a bevel fraction between 0 and 0.5"
                );
                let mut cuts = BTreeMap::new();
                let mut caps = BTreeMap::<usize, BTreeMap<usize, usize>>::new();
                for i in 0..self.faces.len() {
                    let ring = self.faces[i].indices.clone();
                    let n = ring.len();
                    let mut next = vec![];
                    for (k, &v) in ring.iter().enumerate() {
                        if !verts.contains(&v) {
                            next.push(v);
                            continue;
                        }
                        let mut pair = [0; 2];
                        for (j, w) in [ring[(k + n - 1) % n], ring[(k + 1) % n]]
                            .into_iter()
                            .enumerate()
                        {
                            pair[j] = *cuts.entry((v, w)).or_insert_with(|| {
                                self.push_point(self.point(v).lerp(self.point(w), amount))
                            });
                        }
                        next.extend(pair);
                        ensure!(
                            caps.entry(v)
                                .or_default()
                                .insert(pair[1], pair[0])
                                .is_none(),
                            "Bevel requires consistently wound manifold corners"
                        );
                    }
                    self.faces[i].indices = next;
                }
                s.clear();
                for (_, mut links) in caps {
                    let start = *links.keys().next().unwrap();
                    let mut v = start;
                    let mut ring = vec![];
                    loop {
                        ring.push(v);
                        v = links.remove(&v).context("Bevel requires a closed corner")?;
                        if v == start {
                            break;
                        }
                    }
                    ensure!(
                        links.is_empty() && ring.len() >= 3,
                        "Cannot bevel this corner"
                    );
                    s.insert(Element::Face(self.faces.len()));
                    self.faces.push(Face::new(ring));
                }
                self.compact();
            }
            Tool::LoopCut => {
                ensure!(
                    s.len() == 1 && amount > 0. && amount < 1.,
                    "Select one quad edge and enter a fraction between 0 and 1"
                );
                let Some(Element::Edge(a, b)) = s.first().cloned() else {
                    bail!("Select one quad edge");
                };
                let mut owners = BTreeMap::<_, Vec<usize>>::new();
                for (i, f) in self.faces.iter().enumerate() {
                    for (a, b) in f.edges() {
                        owners.entry(edge(a, b)).or_default().push(i);
                    }
                }
                let mut queue = vec![(a, b)];
                let mut cuts = BTreeMap::new();
                let mut strips = BTreeMap::new();
                while let Some((a, b)) = queue.pop() {
                    let e = edge(a, b);
                    if cuts.contains_key(&e) {
                        continue;
                    }
                    cuts.insert(
                        e,
                        self.push_point(self.point(a).lerp(self.point(b), amount)),
                    );
                    for &i in &owners[&e] {
                        let f = &self.faces[i];
                        if f.indices.len() != 4 || strips.contains_key(&i) {
                            continue;
                        }
                        let k = f.edges().position(|(x, y)| edge(x, y) == e).unwrap();
                        let r: [usize; 4] = std::array::from_fn(|j| f.indices[(j + k) % 4]);
                        strips.insert(i, r);
                        queue.push(if r[0] == a {
                            (r[3], r[2])
                        } else {
                            (r[2], r[3])
                        });
                    }
                }
                ensure!(!strips.is_empty(), "Loop cut requires a quad strip");
                s.clear();
                for i in 0..self.faces.len() {
                    if let Some(&[a, b, c, d]) = strips.get(&i) {
                        let m = cuts[&edge(a, b)];
                        let n = cuts[&edge(c, d)];
                        self.faces[i].indices = vec![a, m, n, d];
                        self.faces.push(Face {
                            indices: vec![m, b, c, n],
                            color: self.faces[i].color,
                            finish: self.faces[i].finish,
                        });
                        let (x, y) = edge(m, n);
                        s.insert(Element::Edge(x, y));
                    } else {
                        self.faces[i].indices = self.faces[i]
                            .edges()
                            .flat_map(|(a, b)| {
                                std::iter::once(a).chain(cuts.get(&edge(a, b)).copied())
                            })
                            .collect();
                    }
                }
            }
            Tool::TrisToQuads => self.join_triangles(&faces, s)?,
            Tool::Dissolve => {
                ensure!(s.len() == 1, "Select one interior edge");
                let Some(Element::Edge(a, b)) = s.first().cloned() else {
                    bail!("Select one interior edge")
                };
                let owners: Vec<_> = self
                    .faces
                    .iter()
                    .enumerate()
                    .filter(|(_, f)| f.edges().any(|(x, y)| edge(x, y) == (a, b)))
                    .map(|(i, _)| i)
                    .collect();
                ensure!(owners.len() == 2, "Dissolve needs two adjacent faces");
                let (i, j) = (owners[0], owners[1]);
                let mut next = BTreeMap::new();
                for f in [&self.faces[i], &self.faces[j]] {
                    for (x, y) in f.edges().filter(|(x, y)| edge(*x, *y) != (a, b)) {
                        ensure!(next.insert(x, y).is_none(), "Faces need consistent winding");
                    }
                }
                let mut ring = vec![a];
                let mut v = a;
                while let Some(w) = next.remove(&v) {
                    v = w;
                    if v == a {
                        break;
                    }
                    ring.push(v);
                }
                ensure!(next.is_empty() && v == a, "Cannot dissolve this edge");
                self.faces[i].indices = ring;
                self.faces.remove(j);
                s.clear();
                s.insert(Element::Face(i));
            }
            Tool::SetFinish(finish) => {
                ensure!(!faces.is_empty(), "Select faces");
                ensure!(finish.valid(), "Enter metallic and roughness values from 0 to 1");
                for i in faces {
                    self.faces[i].finish = finish;
                }
            }
            Tool::Reverse | Tool::Paint(_) => {
                ensure!(!faces.is_empty(), "Select faces");
                for i in faces {
                    if let Tool::Paint(rgb) = tool {
                        self.faces[i].color = rgb;
                    } else {
                        self.faces[i].indices.reverse();
                    }
                }
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests;
