//! Pure-Rust survey photo region analysis, planar ruler projection, and asset property
//! suggestion synthesizer — replacing `tools/aisle_workbench/asset_suggestions.py`.

use crate::survey::suggestion::{Decision, Field, FlatReference, Part, Suggestion};
use image::{ImageDecoder, ImageReader, RgbImage};
use serde_json::{json, Value};
use sha2::{Digest, Sha256};
use std::collections::VecDeque;
use std::fs;
use std::path::Path;

const AXES: [&str; 3] = ["width", "depth", "height"];

#[derive(Clone, Debug)]
struct CandidateRegion {
    id: String,
    outline: Vec<[f64; 2]>,
    bounds_px: [[f64; 2]; 2],
    mean_rgb: [u8; 3],
}

fn sha256_bytes(bytes: &[u8]) -> String {
    format!("{:x}", Sha256::digest(bytes))
}

fn sha256_file(path: &Path) -> Result<String, String> {
    let bytes = fs::read(path).map_err(|e| format!("Failed to read {}: {e}", path.display()))?;
    Ok(sha256_bytes(&bytes))
}

fn extract_json_object(reply: &str) -> Result<Value, String> {
    let trimmed = reply.trim();
    if let Ok(v) = serde_json::from_str::<Value>(trimmed) {
        if v.is_object() {
            return Ok(v);
        }
    }
    let start = trimmed
        .find('{')
        .ok_or_else(|| "Model reply did not contain a JSON suggestion".to_owned())?;
    let end = trimmed
        .rfind('}')
        .filter(|&e| e > start)
        .ok_or_else(|| "Model reply contained an incomplete JSON object".to_owned())?;
    serde_json::from_str::<Value>(&trimmed[start..=end])
        .map_err(|e| format!("Invalid JSON in asset suggestion: {e}"))
}

fn point_in_polygon(px: f64, py: f64, poly: &[[f64; 2]]) -> bool {
    let mut inside = false;
    let n = poly.len();
    if n < 3 {
        return false;
    }
    let mut j = n - 1;
    for i in 0..n {
        let [xi, yi] = poly[i];
        let [xj, yj] = poly[j];
        let intersects = ((yi > py) != (yj > py))
            && (px < (xj - xi) * (py - yi) / ((yj - yi) + 1e-12) + xi);
        if intersects {
            inside = !inside;
        }
        j = i;
    }
    inside
}

fn mean_rgb_in_polygon(rgb: &RgbImage, poly_scaled: &[[f64; 2]]) -> [u8; 3] {
    let (w, h) = rgb.dimensions();
    if w == 0 || h == 0 || poly_scaled.len() < 3 {
        return [0, 0, 0];
    }
    let mut min_x = w as f64;
    let mut min_y = h as f64;
    let mut max_x = 0.0f64;
    let mut max_y = 0.0f64;
    for &[x, y] in poly_scaled {
        min_x = min_x.min(x);
        min_y = min_y.min(y);
        max_x = max_x.max(x);
        max_y = max_y.max(y);
    }
    let x0 = (min_x.floor().max(0.0) as u32).min(w - 1);
    let y0 = (min_y.floor().max(0.0) as u32).min(h - 1);
    let x1 = (max_x.ceil().min((w - 1) as f64) as u32).max(x0);
    let y1 = (max_y.ceil().min((h - 1) as f64) as u32).max(y0);
    let mut sum = [0u64; 3];
    let mut count = 0u64;
    let stride = (((x1 - x0 + 1) * (y1 - y0 + 1)) / 20_000).max(1);
    let mut step = 0u32;
    for y in y0..=y1 {
        for x in x0..=x1 {
            step = step.wrapping_add(1);
            if stride > 1 && step % stride != 0 {
                continue;
            }
            if point_in_polygon(x as f64 + 0.5, y as f64 + 0.5, poly_scaled) {
                let p = rgb.get_pixel(x, y).0;
                sum[0] += p[0] as u64;
                sum[1] += p[1] as u64;
                sum[2] += p[2] as u64;
                count += 1;
            }
        }
    }
    if count == 0 {
        return [0, 0, 0];
    }
    [
        ((sum[0] as f64 / count as f64).round()).clamp(0.0, 255.0) as u8,
        ((sum[1] as f64 / count as f64).round()).clamp(0.0, 255.0) as u8,
        ((sum[2] as f64 / count as f64).round()).clamp(0.0, 255.0) as u8,
    ]
}

fn convex_hull(mut pts: Vec<[f64; 2]>) -> Vec<[f64; 2]> {
    if pts.len() <= 3 {
        return pts;
    }
    pts.sort_by(|a, b| a[0].total_cmp(&b[0]).then_with(|| a[1].total_cmp(&b[1])));
    pts.dedup();
    let cross = |o: [f64; 2], a: [f64; 2], b: [f64; 2]| {
        (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    };
    let mut lower = Vec::new();
    for p in &pts {
        while lower.len() >= 2 && cross(lower[lower.len() - 2], lower[lower.len() - 1], *p) <= 0.0 {
            lower.pop();
        }
        lower.push(*p);
    }
    let mut upper = Vec::new();
    for p in pts.iter().rev() {
        while upper.len() >= 2 && cross(upper[upper.len() - 2], upper[upper.len() - 1], *p) <= 0.0 {
            upper.pop();
        }
        upper.push(*p);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

fn polygon_area(poly: &[[f64; 2]]) -> f64 {
    if poly.len() < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..poly.len() {
        let j = (i + 1) % poly.len();
        sum += poly[i][0] * poly[j][1] - poly[j][0] * poly[i][1];
    }
    (sum * 0.5).abs()
}

fn simplify_polygon(poly: &[[f64; 2]], max_vertices: usize) -> Vec<[f64; 2]> {
    if poly.len() <= max_vertices {
        return poly.to_vec();
    }
    let stride = (poly.len() as f64 / max_vertices as f64).ceil() as usize;
    poly.iter().step_by(stride.max(1)).copied().collect()
}

/// Extracts candidate object regions from the survey thumbnail plus any operator-drawn outline,
/// using pure-Rust Sobel gradients + 3x3 morphological closing + 8-connected components.
fn extract_regions(
    rgb: &RgbImage,
    original_size: (u32, u32),
    marks: &Value,
) -> Result<Vec<CandidateRegion>, String> {
    let (w, h) = rgb.dimensions();
    if w == 0 || h == 0 {
        return Ok(Vec::new());
    }
    let scale_x = original_size.0 as f64 / w as f64;
    let scale_y = original_size.1 as f64 / h as f64;
    let mut polygons: Vec<(String, Vec<[f64; 2]>)> = Vec::new();

    if let Some(outline) = marks["outline"].as_array() {
        if outline.len() >= 3 {
            let mut pts = Vec::with_capacity(outline.len());
            for p in outline {
                let Some(arr) = p.as_array() else {
                    return Err("A photo outline contains invalid source pixels".into());
                };
                if arr.len() != 2 {
                    return Err("A photo outline contains invalid source pixels".into());
                }
                let (Some(x), Some(y)) = (arr[0].as_f64(), arr[1].as_f64()) else {
                    return Err("A photo outline contains invalid source pixels".into());
                };
                pts.push([x, y]);
            }
            polygons.push(("operator-outline".into(), pts));
        }
    }

    // Luminance -> 3x3 blur -> Sobel gradient magnitude -> 3x3 close -> connected components.
    let wu = w as usize;
    let hu = h as usize;
    let mut lum = vec![0.0f32; wu * hu];
    for y in 0..hu {
        for x in 0..wu {
            let p = rgb.get_pixel(x as u32, y as u32).0;
            lum[y * wu + x] = 0.299 * p[0] as f32 + 0.587 * p[1] as f32 + 0.114 * p[2] as f32;
        }
    }
    let mut blur = lum.clone();
    for y in 1..hu.saturating_sub(1) {
        for x in 1..wu.saturating_sub(1) {
            let mut acc = 0.0f32;
            for dy in -1i32..=1 {
                for dx in -1i32..=1 {
                    acc += lum[(y as i32 + dy) as usize * wu + (x as i32 + dx) as usize];
                }
            }
            blur[y * wu + x] = acc / 9.0;
        }
    }
    let mut edges = vec![0u8; wu * hu];
    for y in 1..hu.saturating_sub(1) {
        for x in 1..wu.saturating_sub(1) {
            let at = |xx: usize, yy: usize| blur[yy * wu + xx];
            let gx = -at(x - 1, y - 1) + at(x + 1, y - 1) - 2.0 * at(x - 1, y)
                + 2.0 * at(x + 1, y)
                - at(x - 1, y + 1)
                + at(x + 1, y + 1);
            let gy = -at(x - 1, y - 1) - 2.0 * at(x, y - 1) - at(x + 1, y - 1)
                + at(x - 1, y + 1)
                + 2.0 * at(x, y + 1)
                + at(x + 1, y + 1);
            if (gx * gx + gy * gy).sqrt() >= 55.0 {
                edges[y * wu + x] = 1;
            }
        }
    }
    // 3x3 morphological close (dilate then erode).
    let mut dilated = vec![0u8; wu * hu];
    for y in 1..hu.saturating_sub(1) {
        for x in 1..wu.saturating_sub(1) {
            if edges[y * wu + x] == 1 {
                for dy in -1i32..=1 {
                    for dx in -1i32..=1 {
                        dilated[(y as i32 + dy) as usize * wu + (x as i32 + dx) as usize] = 1;
                    }
                }
            }
        }
    }
    let mut closed = vec![0u8; wu * hu];
    for y in 1..hu.saturating_sub(1) {
        for x in 1..wu.saturating_sub(1) {
            let mut all = 1u8;
            'nbr: for dy in -1i32..=1 {
                for dx in -1i32..=1 {
                    if dilated[(y as i32 + dy) as usize * wu + (x as i32 + dx) as usize] == 0 {
                        all = 0;
                        break 'nbr;
                    }
                }
            }
            closed[y * wu + x] = all;
        }
    }

    // Connected components on closed edge map -> convex hulls filtered by area fraction.
    let mut visited = vec![false; wu * hu];
    let mut detected: Vec<(f64, Vec<[f64; 2]>)> = Vec::new();
    let img_area = (wu * hu) as f64;
    let mut queue = VecDeque::new();
    for y in 0..hu {
        for x in 0..wu {
            let idx = y * wu + x;
            if closed[idx] == 0 || visited[idx] {
                continue;
            }
            visited[idx] = true;
            queue.push_back((x, y));
            let mut comp_pts = Vec::new();
            while let Some((cx, cy)) = queue.pop_front() {
                comp_pts.push([cx as f64, cy as f64]);
                for dy in -1i32..=1 {
                    for dx in -1i32..=1 {
                        if dx == 0 && dy == 0 {
                            continue;
                        }
                        let nx = cx as i32 + dx;
                        let ny = cy as i32 + dy;
                        if nx >= 0 && ny >= 0 && (nx as usize) < wu && (ny as usize) < hu {
                            let nidx = ny as usize * wu + nx as usize;
                            if closed[nidx] != 0 && !visited[nidx] {
                                visited[nidx] = true;
                                queue.push_back((nx as usize, ny as usize));
                            }
                        }
                    }
                }
            }
            if comp_pts.len() < 24 {
                continue;
            }
            let hull = simplify_polygon(&convex_hull(comp_pts), 32);
            let area = polygon_area(&hull);
            if hull.len() >= 3 && area >= 0.006 * img_area && area <= 0.95 * img_area {
                let scaled = hull
                    .into_iter()
                    .map(|[px, py]| {
                        [
                            ((px * scale_x * 100.0).round() / 100.0)
                                .clamp(0.0, original_size.0 as f64 - 0.01),
                            ((py * scale_y * 100.0).round() / 100.0)
                                .clamp(0.0, original_size.1 as f64 - 0.01),
                        ]
                    })
                    .collect();
                detected.push((area, scaled));
            }
        }
    }
    detected.sort_by(|a, b| b.0.total_cmp(&a.0));
    for (_, poly) in detected {
        if polygons.len() >= 9 {
            break;
        }
        polygons.push((format!("image-region-{}", polygons.len() + 1), poly));
    }

    let mut result = Vec::with_capacity(polygons.len());
    for (name, points) in polygons {
        if points.len() < 3 {
            return Err("A photo outline contains invalid source pixels".into());
        }
        let mut min_x = f64::INFINITY;
        let mut min_y = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        for &[x, y] in &points {
            if !x.is_finite()
                || !y.is_finite()
                || x < 0.0
                || y < 0.0
                || x >= original_size.0 as f64
                || y >= original_size.1 as f64
            {
                return Err("A photo outline contains invalid source pixels".into());
            }
            min_x = min_x.min(x);
            min_y = min_y.min(y);
            max_x = max_x.max(x);
            max_y = max_y.max(y);
        }
        let poly_thumb: Vec<[f64; 2]> = points
            .iter()
            .map(|&[x, y]| [x / scale_x, y / scale_y])
            .collect();
        let mean_rgb = mean_rgb_in_polygon(rgb, &poly_thumb);
        result.push(CandidateRegion {
            id: name,
            outline: points,
            bounds_px: [[min_x, min_y], [max_x, max_y]],
            mean_rgb,
        });
    }
    Ok(result)
}

/// Validates and computes a coplanar pixel-to-metre projection scale from an operator ruler.
pub fn planar_scale(
    sheet: &Value,
    size: (u32, u32),
) -> Result<Option<(&'static str, [f64; 2], f64, FlatReference)>, String> {
    let reference = &sheet["flat_reference"];
    if reference.is_null() {
        return Ok(None);
    }
    let Some(axis_u64) = reference["axis"].as_u64() else {
        return Err("Choose width, depth or height for the planar reference".into());
    };
    let axis = axis_u64 as usize;
    if axis >= 3 {
        return Err("Choose width, depth or height for the planar reference".into());
    }
    let metres = reference["length_m"]
        .as_f64()
        .ok_or("The calibration must match the marked reference in the source photo")?;
    let parse_endpoints = |v: &Value| -> Option<[[f64; 2]; 2]> {
        let arr = v.as_array()?;
        if arr.len() != 2 {
            return None;
        }
        let a = arr[0].as_array()?;
        let b = arr[1].as_array()?;
        if a.len() != 2 || b.len() != 2 {
            return None;
        }
        Some([
            [a[0].as_f64()?, a[1].as_f64()?],
            [b[0].as_f64()?, b[1].as_f64()?],
        ])
    };
    let Some(line) = parse_endpoints(&sheet["marks"]["rulers"][axis]) else {
        return Err("The calibration must match the marked reference in the source photo".into());
    };
    let Some(ref_ends) = parse_endpoints(&reference["endpoints"]) else {
        return Err("The calibration must match the marked reference in the source photo".into());
    };
    let on_photo = |p: [f64; 2]| {
        p[0].is_finite()
            && p[1].is_finite()
            && p[0] >= 0.0
            && p[1] >= 0.0
            && p[0] < size.0 as f64
            && p[1] < size.1 as f64
    };
    if !on_photo(line[0])
        || !on_photo(line[1])
        || line != ref_ends
        || !metres.is_finite()
        || metres <= 0.0
    {
        return Err("The calibration must match the marked reference in the source photo".into());
    }
    let dx = line[1][0] - line[0][0];
    let dy = line[1][1] - line[0][1];
    let length = dx.hypot(dy);
    if length < 2.0 {
        return Err("The reference endpoints are too close together".into());
    }
    Ok(Some((
        AXES[axis],
        [dx / length, dy / length],
        metres / length,
        FlatReference {
            axis,
            length_m: metres,
            endpoints: line,
        },
    )))
}

fn codex_image_reply(
    executable: &Path,
    thumb: &RgbImage,
    model: &str,
    prompt: &str,
) -> Option<String> {
    let work = tempfile::tempdir().ok()?;
    thumb.save(work.path().join("survey.png")).ok()?;
    let mut cmd = std::process::Command::new(executable);
    crate::runtime::configure(&mut cmd);
    cmd.current_dir(work.path()).args([
        "exec",
        "--skip-git-repo-check",
        "--sandbox",
        "read-only",
        "--image",
        "survey.png",
        "--output-last-message",
        "reply.txt",
    ]);
    if !model.is_empty() {
        cmd.arg("--model").arg(model);
    }
    let status = cmd
        .arg("--")
        .arg(prompt)
        .stdin(std::process::Stdio::null())
        .stdout(std::process::Stdio::null())
        .stderr(std::process::Stdio::null())
        .status()
        .ok()?;
    if !status.success() {
        return None;
    }
    fs::read_to_string(work.path().join("reply.txt"))
        .ok()
        .filter(|s| extract_json_object(s).is_ok())
}

/// Preserve the compound model editor when the native provider actually saw the photo.
/// The normal suggestion review validates the part geometry before showing the draft.
fn proposed_shape(choice: &Value, saw_photo: bool) -> Result<(Option<Field>, Vec<Part>), String> {
    let shape = choice["shape"].as_str().unwrap_or("");
    let parts = match shape {
        "unknown" => return Ok((None, Vec::new())),
        "box" | "four_leg_table" => Vec::new(),
        "compound" if saw_photo => {
            let items = choice["parts"]
                .as_array()
                .filter(|items| (1..=16).contains(&items.len()))
                .ok_or("A compound photo model needs 1 to 16 parts")?;
            items.iter()
                .map(|item| serde_json::from_value::<Part>(item.clone()))
                .collect::<Result<Vec<_>, _>>()
                .map_err(|e| format!("Invalid photo model part: {e}"))?
        }
        _ => return Err("Unsupported proposed collision shape".into()),
    };
    let field = Field {
        field: "shape".into(),
        value: shape.to_owned(),
        status: Decision::Pending,
        applied: None,
    };
    Ok((Some(field), parts))
}

/// Evaluates one survey photo in pure Rust and invokes the native local coding-agent bridge
/// (`Codex` / `Octos`) to return a validated [`Suggestion`].
pub fn suggest(
    photo_dir: &Path,
    sheet: &Value,
    provider: &str,
    studio_root: &Path,
) -> Result<Suggestion, String> {
    if !matches!(provider, "codex" | "octos-deepseek") {
        return Err(format!("Unsupported suggestion provider: {provider}"));
    }
    let photo_raw = fs::read(photo_dir.join("photo.json"))
        .map_err(|e| format!("Failed to read photo metadata: {e}"))?;
    let photo: Value =
        serde_json::from_slice(&photo_raw).map_err(|e| format!("Invalid photo.json: {e}"))?;
    let photo_id = photo["id"].as_str().ok_or("Missing photo id")?;
    let photo_sha = photo["sha256"].as_str().ok_or("Missing photo sha256")?;
    let fmt = photo["format"].as_str().ok_or("Missing photo format")?;
    let source = photo_dir.join(format!("original.{fmt}"));
    if sha256_file(&source)? != photo_sha || Some(photo_id) != sheet["photo"].as_str() {
        return Err("The selected source photo has changed".into());
    }

    let reader = ImageReader::open(&source)
        .map_err(|e| format!("Failed to open survey photo: {e}"))?
        .with_guessed_format()
        .map_err(|e| format!("Failed to guess survey photo format: {e}"))?;
    let mut decoder = reader
        .into_decoder()
        .map_err(|e| format!("Failed to decode survey photo: {e}"))?;
    let orientation = decoder
        .orientation()
        .unwrap_or(image::metadata::Orientation::NoTransforms);
    let mut img = image::DynamicImage::from_decoder(decoder)
        .map_err(|e| format!("Failed to decode image pixels: {e}"))?;
    img.apply_orientation(orientation);
    let size = (img.width(), img.height());
    if Some(size.0 as u64) != photo["width"].as_u64()
        || Some(size.1 as u64) != photo["height"].as_u64()
    {
        return Err("Photo dimensions do not match the saved annotation frame".into());
    }

    let scale = planar_scale(sheet, size)?;
    let thumb = img.thumbnail(1000, 850).to_rgb8();
    let candidates = extract_regions(&thumb, size, &sheet["marks"])?;
    if candidates.is_empty() {
        return Err("Mark an outline around the target and try again".into());
    }
    let candidate_json: Vec<Value> = candidates
        .iter()
        .map(|c| {
            json!({
                "id": c.id,
                "outline": c.outline,
                "bounds_px": c.bounds_px,
                "mean_rgb": c.mean_rgb,
            })
        })
        .collect();
    let description = sheet["description"].as_str().unwrap_or("").trim();
    let observations = json!({
        "original_size_px": [size.0, size.1],
        "regions": candidate_json,
        "operator_description": description,
        "asset_name": sheet["name"].as_str().unwrap_or(""),
        "flat_reference": sheet["flat_reference"],
    });
    let region_ids: Vec<&str> = candidates.iter().map(|c| c.id.as_str()).collect();
    let obs_json = serde_json::to_string(&observations).map_err(|e| e.to_string())?;
    let prompt = format!(
        "Review one physical asset for a robotics survey. Select the region best matching the operator description. \
        An operator-outline, when present, identifies the object. If the identity is ambiguous set supported=false. \
        Propose a concise name and a collision shape. Explain the uncertainty. \
        Dimensions are computed separately from marked rulers. Photo measurements use oriented source pixels.\n\
        Respond with ONLY a single JSON object (no markdown fences) matching:\n\
        {{\"supported\":true,\"region\":\"<{ids}>\",\"name\":\"...\",\"shape\":\"box|four_leg_table|unknown\",\"reason\":\"...\"}}\n\
        {obs_json}",
        ids = region_ids.join("|")
    );
    let photo_prompt = format!(
        "{prompt}\nWith the attached image you may also choose shape \"compound\" for objects that \
        need more detail. Only in that case add an array \"parts\" of 1 to 16 objects like \
        {{\"kind\":\"ring\",\"center_mm\":[0,0,4],\"size_mm\":[40,40,8],\"rotation_deg\":[0,0,0],\
        \"srgb\":[150,20,170],\"hole_ratio\":0.6}}. Use box, cylinder or ring, with the cylinder \
        or ring along local Z. Use full XYZ extents in mm (1..5000), then XYZ Euler rotations \
        in degrees (-360..360), then the center offset in mm (-5000..5000, Z up, origin at bottom \
        center). Set hole_ratio to the inner/outer diameter ratio (0.05..0.95) for rings and zero \
        otherwise. Match visible colors and openings. Use explicit measurements where provided \
        and explain which dimensions are estimates in the operator's language."
    );

    let profile_path = crate::runtime::user_data().join("agent_profile.json");
    let mut profile = fs::read(&profile_path)
        .ok()
        .and_then(|b| serde_json::from_slice::<dorobot_agent_bridge::LocalAgentProfile>(&b).ok())
        .unwrap_or_default();
    if profile.policy.unrestricted_runtime() {
        profile.policy = dorobot_agent_bridge::AgentPolicy::default();
    }
    profile.yolo_runtimes.clear();
    profile.runtime = match provider {
        "octos-deepseek" => dorobot_agent_bridge::RuntimeKind::Octos,
        "codex" => dorobot_agent_bridge::RuntimeKind::Codex,
        _ => profile.runtime,
    };

    let (tx, _rx) = std::sync::mpsc::channel();
    let image_reply = (provider == "codex")
        .then(|| {
            codex_image_reply(
                std::path::Path::new("codex"),
                &thumb,
                &profile.model_or_profile,
                &photo_prompt,
            )
        })
        .flatten();
    let saw_photo = image_reply.is_some();
    let request_bytes = serde_json::to_vec(&json!({
        "provider": provider,
        "photo_sha256": photo_sha,
        "prompt": if saw_photo { &photo_prompt } else { &prompt },
    }))
    .map_err(|e| e.to_string())?;
    let request_sha256 = sha256_bytes(&request_bytes);
    let input_mode = if saw_photo {
        "survey RGB and region measurements"
    } else {
        "RGB-derived region measurements"
    };
    let reply = if let Some(reply) = image_reply {
        reply
    } else {
        dorobot_agent_bridge::run_native_turn(
            &profile,
            &prompt,
            studio_root,
            "asset-suggestions",
            &tx,
            || {},
        )
        .map_err(|e| format!("Suggestion failed: {e}"))?
    };
    let choice = extract_json_object(&reply)?;
    if choice["supported"].as_bool() != Some(true) {
        let reason = choice["reason"]
            .as_str()
            .filter(|s| !s.trim().is_empty())
            .unwrap_or("The model could not identify the object");
        return Err(reason.chars().take(300).collect());
    }
    let region_id = choice["region"].as_str().unwrap_or("");
    let chosen = candidates
        .iter()
        .find(|c| c.id == region_id)
        .ok_or("The model did not return a valid photo region and asset name")?;
    let proposed_name = choice["name"].as_str().unwrap_or("").trim();
    if proposed_name.is_empty() || proposed_name.chars().count() > 100 {
        return Err("The model did not return a valid photo region and asset name".into());
    }
    let mut fields = vec![Field {
        field: "name".into(),
        value: proposed_name.to_owned(),
        status: Decision::Pending,
        applied: None,
    }];
    let (shape, parts) = proposed_shape(&choice, saw_photo)?;
    fields.extend(shape);

    let flat_reference = if let Some((axis, dir, metres_per_px, flat_ref)) = scale {
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for &[x, y] in &chosen.outline {
            let proj = x * dir[0] + y * dir[1];
            lo = lo.min(proj);
            hi = hi.max(proj);
        }
        let estimate = (hi - lo) * metres_per_px;
        if estimate.is_finite() && estimate > 0.0 {
            fields.push(Field {
                field: axis.to_owned(),
                value: format!("{estimate:.4}")
                    .trim_end_matches('0')
                    .trim_end_matches('.')
                    .to_owned(),
                status: Decision::Pending,
                applied: None,
            });
        }
        Some(flat_ref)
    } else {
        None
    };

    let model = (!profile.model_or_profile.trim().is_empty())
        .then(|| profile.model_or_profile.trim().to_owned())
        .unwrap_or_else(|| profile.runtime.default_binary().to_owned());

    Ok(Suggestion {
        parts,
        photo: photo_id.to_owned(),
        photo_sha256: photo_sha.to_owned(),
        provider: provider.to_owned(),
        model,
        input_mode: input_mode.into(),
        request_sha256,
        outline: chosen.outline.clone(),
        reason: choice["reason"]
            .as_str()
            .unwrap_or("")
            .chars()
            .take(350)
            .collect(),
        flat_reference,
        fields,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use image::Rgb;

    #[test]
    fn compound_proposals_require_an_image_and_a_bounded_parts_list() {
        let ring = json!({
            "kind":"ring", "center_mm":[0,0,4], "size_mm":[40,40,8],
            "rotation_deg":[0,0,0], "srgb":[150,20,170], "hole_ratio":0.6
        });
        let mut proposal = json!({"shape":"compound","parts":[ring]});
        let (shape, parts) = proposed_shape(&proposal, true).unwrap();
        assert_eq!(shape.unwrap().value, "compound");
        assert_eq!(parts[0].hole_ratio, 0.6);
        assert!(proposed_shape(&proposal, false).is_err());
        proposal["parts"] = json!([]);
        assert!(proposed_shape(&proposal, true).is_err());
        proposal["parts"] = Value::Array(vec![ring; 17]);
        assert!(proposed_shape(&proposal, true).is_err());
        let (shape, parts) = proposed_shape(&json!({"shape":"box"}), false).unwrap();
        assert_eq!(shape.unwrap().value, "box");
        assert!(parts.is_empty());
    }

    #[cfg(unix)]
    #[test]
    fn codex_receives_survey_png_and_measurements() {
        use std::os::unix::fs::PermissionsExt;
        let temp = tempfile::tempdir().unwrap();
        let cli = temp.path().join("codex");
        fs::write(
            &cli,
            r#"#!/bin/sh
while [ "$#" -gt 0 ]; do
    case "$1" in
        --image) test "$2" = survey.png && test -s "$2" || exit 2; shift ;;
        --output-last-message) reply=$2; shift ;;
        --) shift; test "$1" = measurements || exit 3; break ;;
    esac
    shift
done
cp survey.png "$(dirname "$0")/received.png"
printf '%s' '{"supported":true}' > "$reply"
"#,
        )
        .unwrap();
        fs::set_permissions(&cli, fs::Permissions::from_mode(0o700)).unwrap();
        let thumb = RgbImage::from_pixel(3, 2, Rgb([17, 92, 61]));
        assert_eq!(
            codex_image_reply(&cli, &thumb, "", "measurements").as_deref(),
            Some(r#"{"supported":true}"#)
        );
        assert_eq!(
            image::open(temp.path().join("received.png"))
                .unwrap()
                .to_rgb8(),
            thumb
        );
        assert!(codex_image_reply(&cli, &thumb, "", "different").is_none());
    }

    #[test]
    fn regions_and_planar_scale_detect_box_and_project_length() {
        let mut img = RgbImage::from_pixel(200, 160, Rgb([235, 235, 235]));
        for y in 40..120 {
            for x in 50..150 {
                img.put_pixel(x, y, Rgb([210, 40, 35]));
            }
        }
        let marks = json!({
            "outline": [[50.0, 40.0], [150.0, 40.0], [150.0, 120.0], [50.0, 120.0]],
            "rulers": [[[50.0, 130.0], [150.0, 130.0]], [], []]
        });
        let regs = extract_regions(&img, (200, 160), &marks).expect("regions extracted");
        assert!(!regs.is_empty());
        assert_eq!(regs[0].id, "operator-outline");
        assert!(regs[0].mean_rgb[0] > 180 && regs[0].mean_rgb[1] < 80);
        assert!(regs.len() >= 2, "expected Sobel auto-detected region too");

        let sheet = json!({
            "marks": marks,
            "flat_reference": {"axis": 0, "length_m": 0.50, "endpoints": [[50.0, 130.0], [150.0, 130.0]]}
        });
        let (axis, dir, m_per_px, _) = planar_scale(&sheet, (200, 160))
            .expect("planar scale ok")
            .expect("some scale");
        assert_eq!(axis, "width");
        assert!((dir[0] - 1.0).abs() < 1e-9);
        assert!((m_per_px - 0.005).abs() < 1e-9);
    }
}
