use super::{Dimension, Origin, Unit};
use crate::survey::mesh::{Face, Mesh};
use anyhow::{ensure, Result};
use glam::{DQuat, DVec3};
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Part {
    pub kind: Kind,
    pub center_mm: [f64; 3],
    pub size_mm: [f64; 3],
    pub rotation_deg: [f64; 3],
    pub srgb: [u8; 3],
    pub hole_ratio: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Kind {
    Box,
    Cylinder,
    Ring,
}

pub(super) fn validate(parts: &[Part]) -> Result<()> {
    ensure!(
        (1..=16).contains(&parts.len()),
        "A compound needs 1 to 16 parts"
    );
    for part in parts {
        ensure!(
            part.center_mm.iter().all(|v| (-5000.0..=5000.).contains(v))
                && part.size_mm.iter().all(|v| (1.0..=5000.).contains(v))
                && part
                    .rotation_deg
                    .iter()
                    .all(|v| (-360.0..=360.).contains(v))
                && match part.kind {
                    Kind::Ring => (0.05..=0.95).contains(&part.hole_ratio),
                    _ => part.hole_ratio == 0.,
                },
            "Invalid compound part size, position, rotation or opening"
        );
    }
    Ok(())
}

// The cylinder's lower and upper perimeter rings share the same segment order.
// Replace its solid caps with annular faces and a reversed inner wall.
fn ring(hole_ratio: f64) -> Mesh {
    let mut mesh = Mesh::primitive(2);
    let outer_count = mesh.vertices.len();
    let segments = outer_count / 2;
    mesh.faces.truncate(segments);
    mesh.vertices.extend_from_within(..);
    for v in &mut mesh.vertices[outer_count..] {
        v[0] *= hole_ratio;
        v[1] *= hole_ratio;
    }
    for a in 0..segments {
        let b = (a + 1) % segments;
        let (c, d) = (a + segments, b + segments);
        let (ia, ib, ic, id) = (
            a + outer_count,
            b + outer_count,
            c + outer_count,
            d + outer_count,
        );
        for vertices in [[b, a, ia, ib], [c, d, id, ic], [ib, ia, ic, id]] {
            mesh.faces.push(Face {
                indices: vertices.to_vec(),
                color: crate::survey::mesh::CLAY,
                finish: Default::default(),
            });
        }
    }
    mesh
}

pub(super) fn build(
    parts: &[Part],
    dimensions: &mut [Option<Dimension>; 3],
    origin: &Origin,
) -> Result<Mesh> {
    validate(parts)?;
    let mut mesh = Mesh::default();
    for part in parts {
        let piece = match part.kind {
            Kind::Box => Mesh::primitive(0),
            Kind::Cylinder => Mesh::primitive(2),
            Kind::Ring => ring(part.hole_ratio),
        };
        let [x, y, z] = part.rotation_deg.map(f64::to_radians);
        let rotation =
            DQuat::from_rotation_z(z) * DQuat::from_rotation_y(y) * DQuat::from_rotation_x(x);
        let center = DVec3::from_array(part.center_mm) * 0.001;
        let scale = DVec3::from_array(part.size_mm) * 0.002; // primitives span 0.5 metres
        let offset = mesh.vertices.len();
        mesh.vertices.extend(piece.vertices.into_iter().map(|v| {
            let local = DVec3::from_array(v) - DVec3::new(0., 0., 0.25);
            (center + rotation * (local * scale)).to_array()
        }));
        mesh.faces.extend(piece.faces.into_iter().map(|mut f| {
            f.color = part.srgb;
            for i in &mut f.indices {
                *i += offset;
            }
            f
        }));
    }
    let (lo, hi) = mesh.bounds();
    for axis in 0..3 {
        let extent = hi[axis] - lo[axis];
        let dimension = dimensions[axis].get_or_insert_with(|| Dimension {
            value: extent,
            unit: Unit::M,
            provenance: origin.clone(),
        });
        let scale = dimension.metres() / extent;
        ensure!(
            scale.is_finite() && scale > 0.,
            "Invalid size for compound geometry"
        );
        let anchor = if axis == 2 {
            lo[axis]
        } else {
            (lo[axis] + hi[axis]) * 0.5
        };
        for vertex in &mut mesh.vertices {
            vertex[axis] = (vertex[axis] - anchor) * scale;
        }
    }
    mesh.tessellate()?;
    Ok(mesh)
}
