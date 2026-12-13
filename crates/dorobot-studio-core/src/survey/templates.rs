use super::asset::{Asset, Dimension, Origin, Shape, Unit};
use super::mesh::Mesh;
use anyhow::{ensure, Result};
use serde::{Deserialize, Serialize};

/// Reviewed capture in the robot's ground frame: L/W/H and bottom-centre XYZ in mm, yaw in degrees.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PhotoFit {
    pub kind: String,
    pub values: [f64; 7],
    pub sources: [String; 7],
    pub capture_sha256: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ai_origin: Option<Origin>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub parts: Vec<super::suggestion::Part>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub appearance: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub srgb: Option<[u8; 3]>,
}

impl PhotoFit {
    pub fn rests_on(&self, table: &Self) -> bool {
        if !matches!(self.kind.as_str(), "box" | "fixture") || table.kind != "table" { return false }
        let [l, w, _, x, y, z, yaw] = self.values;
        let [tl, tw, th, tx, ty, tz, tyaw] = table.values;
        let (s,c) = tyaw.to_radians().sin_cos();
        let (rs,rc) = (yaw-tyaw).to_radians().sin_cos();
        (z-tz-th).abs() < 0.1
            && ((x-tx)*c + (y-ty)*s).abs() + (rc.abs()*l + rs.abs()*w)/2. <= tl/2. + 0.01
            && (-(x-tx)*s + (y-ty)*c).abs() + (rs.abs()*l + rc.abs()*w)/2. <= tw/2. + 0.01
    }

    pub fn asset(&self) -> Result<Asset> {
        let [l, w, h, _, _, _, _] = self.values;
        ensure!(self.values.iter().all(|v| v.is_finite()), "Invalid capture values");
        ensure!(self.sources.iter().enumerate().all(|(i,s)| matches!(s.as_str(), "manual" | "depth" | "default") || (i == 5 && s == "support") || (s == "ai" && matches!(self.ai_origin, Some(Origin::Suggested { .. })))), "Invalid measurement source");
        ensure!(self.capture_sha256.len() == 64 && self.capture_sha256.bytes().all(|c| c.is_ascii_hexdigit()), "Invalid capture digest");
        let template = match self.kind.as_str() {
            "table" => AssetTemplate::Table { size_mm: [l,w,h], thickness_mm: None, leg_mm: None },
            "box" => AssetTemplate::Box { size_mm: [l,w,h], mass_g: Some(20.) },
            "floor" | "wall" | "inferred_wall" | "inferred_door" | "fixture" if self.ai_origin.is_some() =>
                AssetTemplate::Box { size_mm: [l,w,h], mass_g: None },
            _ => anyhow::bail!("Unsupported photo model"),
        };
        let mut asset = template.build(if self.kind == "table" { "Photo table" } else { "Photo box" })?;
        if matches!(self.kind.as_str(), "floor" | "wall" | "inferred_wall" | "inferred_door" | "fixture") {
            asset.category = self.kind.clone();
        }
        for (dimension, source) in asset.dimensions.iter_mut().flatten().zip(&self.sources) {
            dimension.provenance = match source.as_str() {
                "manual" => Origin::Operator,
                "ai" => self.ai_origin.clone().expect("validated AI source"),
                "depth" => Origin::Suggested { photo: self.capture_sha256.clone(), provider: "rgbd".into(),
                    model: "tabletop-fit-v1".into(), request_sha256: self.capture_sha256.clone() },
                _ => Origin::Default,
            };
        }
        if let Some(color) = &self.appearance {
            ensure!((self.kind == "box" || self.ai_origin.is_some()) && (matches!(color.as_str(), "red" | "green" | "blue") || (color == "neutral" && self.srgb.is_some())), "Invalid photo box colour");
            asset.physics.appearance.value = color.clone();
            asset.physics.appearance.provenance = self.ai_origin.clone().unwrap_or_else(|| Origin::Suggested {
                photo: self.capture_sha256.clone(), provider: "rgb".into(),
                model: "tabletop-colour-v1".into(), request_sha256: self.capture_sha256.clone(),
            });
        }
        if !self.parts.is_empty() {
            let origin = self.ai_origin.as_ref().ok_or_else(|| anyhow::anyhow!("Missing photo model source"))?;
            ensure!(matches!(self.kind.as_str(), "box" | "fixture"), "Only objects can contain model parts");
            asset.mesh = Some(super::suggestion::build_photo_mesh(&self.parts, &mut asset.dimensions, origin)?);
            asset.physics.shape = Shape::Compound;
            asset.geometry = asset.calculate_geometry()?;
        }
        asset.photo_fit = Some(self.clone());
        Ok(asset)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum AssetTemplate {
    Table {
        size_mm: [f64; 3],
        thickness_mm: Option<f64>,
        leg_mm: Option<f64>,
    },
    Box {
        size_mm: [f64; 3],
        mass_g: Option<f64>,
    },
    Cap {
        diameter_mm: f64,
        height_mm: f64,
        mass_g: f64,
    },
}

impl AssetTemplate {
    pub fn build(self, name: &str) -> Result<Asset> {
        let mut asset = match self {
            Self::Table {
                size_mm,
                thickness_mm,
                leg_mm,
            } => {
                let mut asset = block(name, "table", size_mm)?;
                asset.physics.shape = Shape::FourLegTable;
                let [length, width, height] = size_mm;
                // Keep defaults usable for miniature workbenches too.
                let thickness = thickness_mm.unwrap_or(35_f64.min(height / 5.));
                let leg = leg_mm.unwrap_or(45_f64.min(length.min(width) / 5.));
                ensure!(
                    thickness.is_finite() && thickness >= 0.01 && thickness < height,
                    "Tabletop thickness must be positive and less than the table height"
                );
                ensure!(
                    leg.is_finite() && leg >= 0.01 && 2. * leg < length.min(width),
                    "Leg width must be positive and less than half the smaller tabletop side"
                );
                asset.physics.top_thickness_m.edit(thickness / 1000.);
                asset.physics.leg_width_m.edit(leg / 1000.);
                asset.physics.appearance.edit("oak".into());
                asset
            }
            Self::Box { size_mm, mass_g } => {
                let mut asset = block(name, "box", size_mm)?;
                if let Some(mass) = mass_g {
                    set_mass(&mut asset, mass)?;
                }
                asset
            }
            Self::Cap {
                diameter_mm,
                height_mm,
                mass_g,
            } => {
                let size_mm = [diameter_mm, diameter_mm, height_mm];
                let mut asset = block(name, "bottle-cap", size_mm)?;
                let mut mesh = Mesh::primitive(2);
                for vertex in &mut mesh.vertices {
                    for (component, size) in vertex.iter_mut().zip(size_mm) {
                        *component *= size / 500.;
                    }
                }
                asset.mesh = Some(mesh);
                set_mass(&mut asset, mass_g)?;
                asset
            }
        };
        asset.geometry = asset.calculate_geometry()?;
        Ok(asset)
    }
}

pub struct RoomWall {
    pub asset: Asset,
    pub position_m: [f64; 3],
}

pub struct RoomTemplate {
    pub inner_m: [f64; 2],
    pub floor_m: [f64; 2],
    pub walls: [RoomWall; 3],
}

impl RoomTemplate {
    pub fn build(size_mm: [f64; 3]) -> Result<Self> {
        check_size(size_mm)?;
        let [length, width, height] = size_mm;
        let thickness = (length.min(width) / 10.).clamp(0.01, 50.);
        let x = (length + thickness) / 2000.;
        let y = (width + thickness) / 2000.;
        let outer_length = length + 2. * thickness;
        let wall = |name, category, size, position_m| -> Result<RoomWall> {
            let mut asset = block(name, category, size)?;
            asset.geometry = asset.calculate_geometry()?;
            Ok(RoomWall { asset, position_m })
        };
        Ok(Self {
            inner_m: [length / 1000., width / 1000.],
            floor_m: [outer_length / 1000., (width + 2. * thickness) / 1000.],
            walls: [
                wall(
                    "Left wall",
                    "room-template-left",
                    [thickness, width, height],
                    [-x, 0., 0.],
                )?,
                wall(
                    "Right wall",
                    "room-template-right",
                    [thickness, width, height],
                    [x, 0., 0.],
                )?,
                wall(
                    "Back wall",
                    "room-template-back",
                    [outer_length, thickness, height],
                    [0., y, 0.],
                )?,
            ],
        })
    }

    pub fn preview(&self) -> Asset {
        let mut asset = Asset::default();
        for wall in &self.walls {
            asset
                .geometry
                .colliders
                .extend(
                    wall.asset
                        .geometry
                        .colliders
                        .iter()
                        .cloned()
                        .map(|mut body| {
                            for (center, offset) in body.center_m.iter_mut().zip(wall.position_m) {
                                *center += offset;
                            }
                            body
                        }),
                );
        }
        asset
    }
}

fn block(name: &str, category: &str, size_mm: [f64; 3]) -> Result<Asset> {
    check_size(size_mm)?;
    Ok(Asset {
        name: name.to_owned(),
        category: category.to_owned(),
        dimensions: size_mm.map(|value| {
            Some(Dimension {
                value,
                unit: Unit::Mm,
                provenance: Origin::Operator,
            })
        }),
        ..Asset::default()
    })
}

fn check_size(size_mm: [f64; 3]) -> Result<()> {
    // Match the minimum thickness represented by survey mesh geometry.
    ensure!(
        size_mm.iter().all(|s| s.is_finite() && *s >= 0.01),
        "Each dimension must be finite and at least 0.01 mm"
    );
    Ok(())
}

fn set_mass(asset: &mut Asset, mass_g: f64) -> Result<()> {
    let mass_kg = mass_g / 1000.;
    ensure!(
        mass_kg.is_finite() && mass_kg > 0.,
        "Enter a positive finite mass in grams"
    );
    asset.physics.mass_kg.edit(Some(mass_kg));
    asset.physics.movable.edit(true);
    asset.physics.graspable.edit(true);
    Ok(())
}
