//! A metric room shell from one manually identified plane in a photograph.
use super::asset::Collider;
use super::mesh::{Face, Mesh};
use anyhow::{Result, ensure};
use image::{Rgb, RgbImage};

/// Maps the unit square to a marked wall in normalized, top-left image coordinates.
pub struct WallProjection {
    x: [f64; 3],
    y: [f64; 3],
    perspective: [f64; 2],
}

impl WallProjection {
    pub fn new(corners: [[f64; 2]; 4]) -> Result<Self> {
        for (i, &[x, y]) in corners.iter().enumerate() {
            ensure!(
                (0.0..=1.0).contains(&x) && (0.0..=1.0).contains(&y),
                "Mark the wall inside the photograph"
            );
            let [u, v] = corners[(i + 1) % 4];
            let [a, b] = corners[(i + 2) % 4];
            ensure!(
                (u - x) * (b - v) - (v - y) * (a - u) > 1e-8,
                "Mark four distinct corners clockwise from the upper left"
            );
        }
        let [[x0, y0], [x1, y1], [x2, y2], [x3, y3]] = corners;
        let (a, b, c, d) = (x1 - x2, x3 - x2, y1 - y2, y3 - y2);
        let (sx, sy) = (x0 - x1 + x2 - x3, y0 - y1 + y2 - y3);
        let det = a * d - b * c;
        let g = (sx * d - b * sy) / det;
        let h = (a * sy - sx * c) / det;
        Ok(Self {
            x: [x1 - x0 + g * x1, x3 - x0 + h * x3, x0],
            y: [y1 - y0 + g * y1, y3 - y0 + h * y3, y0],
            perspective: [g, h],
        })
    }

    fn at(&self, u: f64, v: f64) -> [f64; 2] {
        let w = 1. + self.perspective[0] * u + self.perspective[1] * v;
        [self.x, self.y].map(|[a, b, c]| (a * u + b * v + c) / w)
    }

    fn color(&self, photo: &RgbImage, u: f64, v: f64) -> [u8; 3] {
        let [x, y] = self.at(u, v);
        let x = x.clamp(0., 1.) * f64::from(photo.width() - 1);
        let y = y.clamp(0., 1.) * f64::from(photo.height() - 1);
        let (x0, y0) = (x as u32, y as u32);
        let (x1, y1) = (
            (x0 + 1).min(photo.width() - 1),
            (y0 + 1).min(photo.height() - 1),
        );
        let mix = |a: u8, b: u8| f64::from(a) * (1. - x.fract()) + f64::from(b) * x.fract();
        std::array::from_fn(|i| {
            let top = mix(photo[(x0, y0)][i], photo[(x1, y0)][i]);
            let bottom = mix(photo[(x0, y1)][i], photo[(x1, y1)][i]);
            (top * (1. - y.fract()) + bottom * y.fract()).round() as u8
        })
    }

    pub fn preview(&self, photo: &RgbImage, aspect: f64) -> RgbImage {
        let width = 256;
        let height = (width as f64 / aspect).round().clamp(24., 256.) as u32;
        RgbImage::from_fn(width, height, |x, y| {
            Rgb(self.color(
                photo,
                f64::from(x) / f64::from(width - 1),
                f64::from(y) / f64::from(height - 1),
            ))
        })
    }

    pub fn shell(
        &self,
        photo: &RgbImage,
        [width, depth, height]: [f64; 3],
    ) -> Result<Vec<(String, Mesh)>> {
        ensure!(
            photo.width() > 0 && photo.height() > 0,
            "Load a reference photograph"
        );
        ensure!(
            [width, depth, height]
                .iter()
                .all(|n| n.is_finite() && *n > 0.),
            "Enter a positive width, depth and height in metres"
        );
        let t = 0.08_f64.min(width / 20.).min(depth / 20.);
        let (x, y) = (width / 2., depth / 2.);
        let slab = |name: &str, center_m, size_m, color| {
            let mut mesh = Mesh::from_boxes(&[Collider {
                name: name.into(),
                center_m,
                size_m,
            }]);
            for face in &mut mesh.faces {
                face.color = color;
            }
            (name.to_owned(), mesh)
        };
        let mut parts = vec![
            slab(
                "Floor",
                [0., 0., -t / 2.],
                [width, depth, t],
                [184, 190, 194],
            ),
            slab(
                "Left wall",
                [-x + t / 2., -t / 2., height / 2.],
                [t, depth - t, height],
                [207, 212, 214],
            ),
            slab(
                "Right wall",
                [x - t / 2., -t / 2., height / 2.],
                [t, depth - t, height],
                [207, 212, 214],
            ),
        ];
        let nx = 72_usize;
        let nz = (nx as f64 * height / width).round().clamp(8., 96.) as usize;
        let layer = (nx + 1) * (nz + 1);
        let mut wall = Mesh::default();
        for side in [y - t, y] {
            for j in 0..=nz {
                for i in 0..=nx {
                    wall.vertices.push([
                        -x + width * i as f64 / nx as f64,
                        side,
                        height * j as f64 / nz as f64,
                    ]);
                }
            }
        }
        let neutral = [208, 213, 216];
        let mut face = |indices: [usize; 4], color| {
            wall.faces.push(Face {
                indices: indices.to_vec(),
                color,
                finish: Default::default(),
            })
        };
        for j in 0..nz {
            for i in 0..nx {
                let a = j * (nx + 1) + i;
                let b = a + 1;
                let d = a + nx + 1;
                let c = d + 1;
                let rgb = self.color(
                    photo,
                    (i as f64 + 0.5) / nx as f64,
                    1. - (j as f64 + 0.5) / nz as f64,
                );
                face([a, b, c, d], rgb);
                face([d + layer, c + layer, b + layer, a + layer], neutral);
                if i == 0 {
                    face([a, d, d + layer, a + layer], neutral);
                }
                if i + 1 == nx {
                    face([c, b, b + layer, c + layer], neutral);
                }
                if j == 0 {
                    face([b, a, a + layer, b + layer], neutral);
                }
                if j + 1 == nz {
                    face([d, c, c + layer, d + layer], neutral);
                }
            }
        }
        parts.push(("Rear wall".to_owned(), wall));
        Ok(parts)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeMap;

    #[test]
    fn projected_wall_is_closed_metric_and_oriented_like_the_source() -> Result<()> {
        let corners = [[0.1, 0.1], [0.8, 0.2], [0.94, 0.85], [0.08, 0.94]];
        let projection = WallProjection::new(corners)?;
        for (uv, expected) in [[0., 0.], [1., 0.], [1., 1.], [0., 1.]]
            .into_iter()
            .zip(corners)
        {
            for (a, b) in projection.at(uv[0], uv[1]).into_iter().zip(expected) {
                assert!((a - b).abs() < 1e-12);
            }
        }
        assert!(WallProjection::new([corners[0], corners[2], corners[1], corners[3]]).is_err());
        let source = RgbImage::from_fn(64, 48, |x, y| Rgb([x as u8 * 4, y as u8 * 5, 0]));
        let parts = projection.shell(&source, [10., 12., 3.])?;
        assert_eq!(parts.len(), 4);
        let wall = &parts[3].1;
        assert_eq!(wall.bounds(), ([-5., 5.92, 0.], [5., 6., 3.]));
        let mut edges = BTreeMap::new();
        for face in &wall.faces {
            for (a, b) in face
                .indices
                .iter()
                .copied()
                .zip(face.indices.iter().copied().cycle().skip(1))
            {
                let (incidence, balance) = edges.entry((a.min(b), a.max(b))).or_insert((0, 0));
                *incidence += 1;
                *balance += if a < b { 1 } else { -1 };
            }
        }
        assert!(edges.values().all(|&v| v == (2, 0)));
        assert!(wall.faces[0].color[1] > 190);
        assert!(
            wall.faces
                .iter()
                .any(|f| f.color[0] > 190 && f.color[1] < 70)
        );
        Ok(())
    }
}
