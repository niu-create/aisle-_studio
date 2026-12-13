use super::*;
use anyhow::Context;
use glam::{Mat4, Vec3};
use std::{fs, io::Write, path::Path};

/// Preserve named GLB nodes, world transforms and material base colour. OBJ coordinates are Z up.
/// Import an OBJ or glTF file. OBJ keeps its faces as written. glTF stores only triangles, so each flat
/// pair of matching triangles is joined back into a quad, like Blender's Tris to Quads, and Edit Mode
/// shows the modelled faces.
pub fn import_mesh(path: &Path) -> Result<Vec<(String, Mesh)>> {
    let mut parts = import_triangles(path)?;
    let extension = path.extension().unwrap_or_default().to_string_lossy().to_ascii_lowercase();
    if matches!(extension.as_str(), "glb" | "gltf") {
        for (_, mesh) in &mut parts {
            mesh.join_flat_triangles();
        }
    }
    Ok(parts)
}

fn import_triangles(path: &Path) -> Result<Vec<(String, Mesh)>> {
    ensure!(
        fs::metadata(path)?.len() <= 96 * 1024 * 1024,
        "Mesh file exceeds 96 MiB"
    );
    let name = path
        .file_stem()
        .unwrap_or_default()
        .to_string_lossy()
        .to_string();
    match path
        .extension()
        .unwrap_or_default()
        .to_string_lossy()
        .to_ascii_lowercase()
        .as_str()
    {
        "obj" => {
            let mut mesh = Mesh::default();
            let mut color = CLAY;
            for (n, line) in fs::read_to_string(path)?.lines().enumerate() {
                let mut t = line.split('#').next().unwrap_or("").split_whitespace();
                match t.next() {
                    Some("v") => {
                        let xyz = t
                            .take(3)
                            .map(str::parse)
                            .collect::<std::result::Result<Vec<f64>, _>>()?;
                        mesh.vertices.push(xyz.try_into().map_err(|_| {
                            anyhow::anyhow!("Incomplete OBJ vertex on line {}", n + 1)
                        })?);
                    }
                    Some("usemtl") => {
                        color = t
                            .next()
                            .and_then(|s| s.strip_prefix("aisle_"))
                            .and_then(|s| u32::from_str_radix(s, 16).ok())
                            .map(|c| [(c >> 16) as u8, (c >> 8) as u8, c as u8])
                            .unwrap_or(CLAY);
                    }
                    Some("f") => {
                        let ids = t
                            .map(|v| -> Result<usize> {
                                let j = v.split('/').next().unwrap_or("").parse::<i64>()?;
                                let k = if j < 0 {
                                    mesh.vertices.len() as i64 + j
                                } else {
                                    j - 1
                                };
                                ensure!(
                                    k >= 0 && (k as usize) < mesh.vertices.len(),
                                    "Invalid OBJ index on line {}",
                                    n + 1
                                );
                                Ok(k as usize)
                            })
                            .collect::<Result<_>>()?;
                        mesh.faces.push(Face {
                            finish: SurfaceFinish::default(),
                            indices: ids,
                            color,
                        });
                    }
                    _ => {}
                }
            }
            mesh.tessellate()?;
            Ok(vec![(name, mesh)])
        }
        "glb" => {
            let g = gltf::Gltf::open(path)?;
            let bin = g
                .blob
                .as_deref()
                .context("Expected embedded GLB geometry")?;
            let mut out = vec![];
            fn visit(
                node: gltf::Node,
                parent: Mat4,
                bin: &[u8],
                out: &mut Vec<(String, Mesh)>,
            ) -> Result<()> {
                let transform = parent * Mat4::from_cols_array_2d(&node.transform().matrix());
                if let Some(src) = node.mesh() {
                    let mut m = Mesh::default();
                    let mut unique = BTreeMap::new();
                    for p in src.primitives() {
                        ensure!(
                            p.mode() == gltf::mesh::Mode::Triangles,
                            "Only triangle GLB primitives are supported"
                        );
                        let read = p.reader(|b| if b.index() == 0 { Some(bin) } else { None });
                        let mut indices = Vec::new();
                        for v in read.read_positions().context("Missing GLB positions")? {
                            let xyz = transform.transform_point3(Vec3::from(v));
                            let pos = [xyz.x as f64, -xyz.z as f64, xyz.y as f64];
                            indices.push(
                                *unique
                                    .entry(pos.map(|x| if x == 0. { 0 } else { x.to_bits() }))
                                    .or_insert_with(|| {
                                        m.vertices.push(pos);
                                        m.vertices.len() - 1
                                    }),
                            );
                        }
                        let order = read
                            .read_indices()
                            .map(|i| i.into_u32().collect())
                            .unwrap_or_else(|| (0..indices.len() as u32).collect::<Vec<_>>());
                        let material = p.material().pbr_metallic_roughness();
                        let base = material.base_color_factor();
                        let finish = SurfaceFinish {
                            roughness: material.roughness_factor(),
                            metallic: material.metallic_factor(),
                        };
                        let colors = read
                            .read_colors(0)
                            .map(|s| s.into_rgba_f32().collect::<Vec<_>>());
                        for t in order.chunks_exact(3) {
                            let mut ids = t
                                .iter()
                                .map(|&i| {
                                    indices
                                        .get(i as usize)
                                        .copied()
                                        .context("Invalid GLB vertex index")
                                })
                                .collect::<Result<Vec<_>>>()?;
                            if transform.determinant() < 0. {
                                ids.reverse();
                            }
                            if (m.point(ids[1]) - m.point(ids[0]))
                                .cross(m.point(ids[2]) - m.point(ids[0]))
                                .length_squared()
                                == 0.
                            {
                                continue;
                            }
                            let color = std::array::from_fn(|k| {
                                let factor = colors.as_ref().map_or(1., |v| {
                                    t.iter().map(|&i| v[i as usize][k]).sum::<f32>() / 3.
                                });
                                ((factor * base[k]).clamp(0., 1.).powf(1. / 2.2) * 255.).round()
                                    as u8
                            });
                            m.faces.push(Face {
                                indices: ids,
                                color,
                                finish,
                            });
                        }
                    }
                    m.compact();
                    m.tessellate()?;
                    out.push((node.name().or(src.name()).unwrap_or("Mesh").to_owned(), m));
                }
                for child in node.children() {
                    visit(child, transform, bin, out)?;
                }
                Ok(())
            }
            for node in g
                .default_scene()
                .or_else(|| g.scenes().next())
                .context("GLB has no scene")?
                .nodes()
            {
                visit(node, Mat4::IDENTITY, bin, &mut out)?;
            }
            ensure!(!out.is_empty(), "No mesh nodes in this scene");
            Ok(out)
        }
        _ => bail!("Choose an OBJ or binary glTF (.glb) file"),
    }
}
pub fn export_mesh(path: &Path, mesh: &Mesh) -> Result<()> {
    use serde_json::json;
    let tess = mesh.tessellate()?;
    let mut out =
        tempfile::NamedTempFile::new_in(path.parent().context("Choose an output folder")?)?;
    match path
        .extension()
        .unwrap_or_default()
        .to_string_lossy()
        .to_ascii_lowercase()
        .as_str()
    {
        "obj" => {
            writeln!(out, "# AISLE Studio, metres, Z up")?;
            for [x, y, z] in &mesh.vertices {
                writeln!(out, "v {x} {y} {z}")?;
            }
            let mut prev = None;
            for f in &mesh.faces {
                if prev != Some(f.color) {
                    let [r, g, b] = f.color;
                    writeln!(out, "usemtl aisle_{r:02x}{g:02x}{b:02x}")?;
                    prev = Some(f.color);
                }
                write!(out, "f")?;
                for i in &f.indices {
                    write!(out, " {}", i + 1)?;
                }
                writeln!(out)?;
            }
        }
        "glb" => {
            let mut bin = vec![];
            let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
            for [x, y, z] in &mesh.vertices {
                for (k, v) in [*x as f32, *z as f32, -*y as f32].into_iter().enumerate() {
                    lo[k] = lo[k].min(v);
                    hi[k] = hi[k].max(v);
                    bin.extend(v.to_le_bytes());
                }
            }
            let mut views = vec![json!({"buffer":0,"byteLength":bin.len(),"target":34962})];
            let mut access = vec![
                json!({"bufferView":0,"componentType":5126,"count":mesh.vertices.len(),"type":"VEC3","min":lo,"max":hi}),
            ];
            let mut groups = BTreeMap::<([u8; 3], u32, u32), Vec<u32>>::new();
            for (t, i) in tess.triangles.iter().zip(tess.faces) {
                let f = &mesh.faces[i];
                groups
                    .entry((f.color, f.finish.roughness.to_bits(), f.finish.metallic.to_bits()))
                    .or_default()
                    .extend(t.map(|v| v as u32));
            }
            let mut mats = vec![];
            let mut prims = vec![];
            for ((color, roughness, metallic), ids) in groups {
                let off = bin.len();
                for i in &ids {
                    bin.extend(i.to_le_bytes());
                }
                let id = views.len();
                views.push(
                    json!({"buffer":0,"byteOffset":off,"byteLength":bin.len()-off,"target":34963}),
                );
                access.push(
                    json!({"bufferView":id,"componentType":5125,"count":ids.len(),"type":"SCALAR"}),
                );
                let [r, g, b] = color.map(|c| (c as f32 / 255.).powf(2.2));
                prims.push(json!({"attributes":{"POSITION":0},"indices":id,"material":mats.len()}));
                mats.push(json!({"doubleSided":true,"pbrMetallicRoughness":{"baseColorFactor":[r,g,b,1.0],"roughnessFactor":f32::from_bits(roughness),"metallicFactor":f32::from_bits(metallic)}}));
            }
            let mut doc = serde_json::to_vec(
                &json!({"asset":{"version":"2.0"},"scene":0,"scenes":[{"nodes":[0]}],"nodes":[{"mesh":0}],"meshes":[{"primitives":prims}],"buffers":[{"byteLength":bin.len()}],"bufferViews":views,"accessors":access,"materials":mats}),
            )?;
            while doc.len() % 4 != 0 {
                doc.push(b' ');
            }
            for x in [
                0x46546c67u32,
                2,
                (28 + doc.len() + bin.len()) as u32,
                doc.len() as u32,
                0x4e4f534a,
            ] {
                out.write_all(&x.to_le_bytes())?;
            }
            out.write_all(&doc)?;
            out.write_all(&(bin.len() as u32).to_le_bytes())?;
            out.write_all(&0x004e4942u32.to_le_bytes())?;
            out.write_all(&bin)?;
        }
        _ => bail!("Use an .obj or .glb extension"),
    }
    out.as_file().sync_all()?;
    out.persist(path)?;
    Ok(())
}
