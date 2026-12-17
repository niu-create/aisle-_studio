//! Add small, repeatable changes to pickable items after explicit batch bindings.
use serde_json::{json, Map, Value};
use sha2::{Digest, Sha256};
use std::collections::HashSet;

const EPS: f64 = 1e-7;

#[derive(Clone, Copy)]
struct Bounds {
    xy: [f64; 2],
    half: [f64; 2],
    yaw: f64,
    bottom: f64,
    top: f64,
}

impl Bounds {
    // A surface has a 2D size and no thickness. Both use the parent instance's frame.
    fn world(item: &Value, shape: &Value) -> Option<Self> {
        let pos = &item["position_m"];
        let local = &shape["center_m"];
        let size = &shape["size_m"];
        let yaw = item["yaw_deg"].as_f64().unwrap_or(0.0).to_radians();
        let (s, c) = yaw.sin_cos();
        let (x, y) = (local[0].as_f64()?, local[1].as_f64()?);
        let z = pos[2].as_f64()? + local[2].as_f64()?;
        let h = size[2].as_f64().unwrap_or(0.0) / 2.0;
        Some(Self {
            xy: [pos[0].as_f64()? + c * x - s * y, pos[1].as_f64()? + s * x + c * y],
            half: [size[0].as_f64()? / 2.0, size[1].as_f64()? / 2.0],
            yaw,
            bottom: z - h,
            top: z + h,
        })
    }

    // Project the other box onto our axes. Test both frames for a separating axis.
    fn projection(&self, other: &Self) -> ([f64; 2], [f64; 2]) {
        let (s, c) = self.yaw.sin_cos();
        let (x, y) = (other.xy[0] - self.xy[0], other.xy[1] - self.xy[1]);
        let d = [(c * x + s * y).abs(), (c * y - s * x).abs()];
        let (s, c) = (other.yaw - self.yaw).sin_cos();
        let [w, h] = other.half;
        (d, [c.abs() * w + s.abs() * h, s.abs() * w + c.abs() * h])
    }

    fn contains(&self, other: &Self) -> bool {
        let (d, r) = self.projection(other);
        (0..2).all(|k| d[k] + r[k] <= self.half[k] + EPS)
    }

    fn overlaps_xy(&self, other: &Self) -> bool {
        [(self, other), (other, self)].iter().all(|(a, b)| {
            let (d, r) = a.projection(b);
            (0..2).all(|k| d[k] < a.half[k] + r[k] - EPS)
        })
    }

    fn intersects(&self, other: &Self) -> bool {
        self.bottom < other.top - EPS && other.bottom < self.top - EPS && self.overlaps_xy(other)
    }
}

fn boxes(item: &Value, asset: &Value) -> Vec<Bounds> {
    asset["geometry"]["colliders"]
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(|shape| Bounds::world(item, shape))
        .collect()
}

fn support(i: usize, items: &[Value], assets: &[&Value], world: &[Vec<Bounds>], floor: Bounds) -> Option<Bounds> {
    let pin = &items[i]["support"];
    let bottom = world[i].iter().map(|b| b.bottom).reduce(f64::min)?;
    let supports = |b: &Bounds| (b.top - bottom).abs() <= EPS && world[i].iter().all(|part| b.contains(part));
    if pin.is_object() {
        let j = items.iter().position(|item| item["id"] == pin["instance"])?;
        if !world[j].iter().any(supports) {
            return None;
        }
        let surface = assets[j]["geometry"]["surfaces"]
            .as_array()?
            .iter()
            .find(|s| s["name"] == pin["surface"])?;
        return Bounds::world(&items[j], surface);
    }
    if bottom.abs() <= EPS {
        return Some(floor);
    }
    // Older hand-positioned scenes put a block on a box with no named support.
    world
        .iter()
        .enumerate()
        .filter(|(j, _)| *j != i)
        .flat_map(|(_, shapes)| shapes)
        .find(|b| supports(b))
        .copied()
}

// Shared with the Python worker. An item-local stream keeps unrelated draws stable.
fn draw(seed: u64, id: &str, attempt: u32) -> [f64; 3] {
    let hash = Sha256::digest(format!("object-variation:{seed}:{id}:{attempt}").as_bytes());
    let unit = |i: usize| u32::from_be_bytes(hash[i..i + 4].try_into().unwrap()) as f64 / 4_294_967_296.0;
    let radius = 0.05 * unit(0).sqrt();
    let (s, c) = (std::f64::consts::TAU * unit(4)).sin_cos();
    [radius * c, radius * s, 30.0 * unit(8) - 15.0]
}

pub(super) fn apply(
    task: &Value,
    scene: &mut Value,
    options: &Value,
    seed: u64,
    claimed: &HashSet<(String, String)>,
    placements: &Map<String, Value>,
    values: &mut Map<String, Value>,
) {
    let (position, yaw) = (options["position"] == true, options["yaw"] == true);
    if !position && !yaw {
        return;
    }
    let room = &scene["room_m"];
    let floor = Bounds {
        xy: [0.0; 2],
        yaw: 0.0,
        bottom: 0.0,
        top: 0.0,
        half: [0, 1].map(|k| room[k].as_f64().unwrap_or(f64::INFINITY) / 2.0),
    };
    let pose = &scene["registration"]["robot_xy_yaw"];
    let robot = Bounds {
        xy: [0, 1].map(|k| pose[k].as_f64().unwrap_or(0.0)),
        half: [0.29, 0.31],
        yaw: pose[2].as_f64().unwrap_or(0.0).to_radians(),
        bottom: 0.0,
        top: if task["robot"] == "G1" { 1.55 } else { 0.40 },
    };
    let (Some(items), Some(all)) = (
        scene.get_mut("instances").and_then(Value::as_array_mut),
        task["assets"].as_array(),
    ) else {
        return;
    };
    let assets: Vec<_> = items
        .iter()
        .map(|item| {
            let pin = &item["asset"];
            all.iter()
                .find(|a| a["id"] == pin["id"] && a["revision"] == pin["revision"])
                .unwrap_or(&Value::Null)
        })
        .collect();
    let mut world: Vec<_> = items
        .iter()
        .zip(&assets)
        .map(|(item, asset)| boxes(item, asset))
        .collect();
    let mut order: Vec<_> = (0..items.len()).collect();
    order.sort_by_key(|&i| items[i]["id"].as_str());
    for i in order {
        let item = &items[i];
        let Some(id) = item["id"].as_str() else {
            continue;
        };
        let physics = &assets[i]["physics"];
        if physics["movable"]["value"] != true
            || physics["graspable"]["value"] != true
            || world[i].is_empty()
            || placements.contains_key(id)
            || task["placement"]["instance"] == id
            || task["target_surfaces"]
                .as_array()
                .into_iter()
                .flatten()
                .any(|name| name == &item["name"] || name == id)
        {
            continue;
        }
        let bound = |key: &str| claimed.contains(&(id.to_owned(), key.to_owned()));
        let move_xy = position && !["x", "y", "z"].into_iter().any(bound);
        let rotate = yaw && !bound("yaw");
        if !move_xy && !rotate {
            continue;
        }
        let others: Vec<_> = world
            .iter()
            .enumerate()
            .filter(|(j, _)| *j != i)
            .flat_map(|(_, parts)| parts)
            .collect();
        // Do not displace a movable item that itself supports another one.
        if others.iter().any(|b| {
            world[i]
                .iter()
                .any(|a| (b.bottom - a.top).abs() <= EPS && a.overlaps_xy(b))
        }) {
            continue;
        }
        let mut result = item.clone();
        let mut chosen = None;
        if let Some(base) = support(i, items, &assets, &world, floor) {
            for attempt in 0..32 {
                let [dx, dy, angle] = draw(seed, id, attempt);
                if move_xy {
                    for (k, delta) in [dx, dy].into_iter().enumerate() {
                        let xy = item["position_m"][k].as_f64().unwrap_or(0.0) + delta;
                        result["position_m"][k] = json!((xy * 1e12).round() / 1e12);
                    }
                }
                if rotate {
                    result["yaw_deg"] = json!(item["yaw_deg"].as_f64().unwrap_or(0.0) + angle);
                }
                let parts = boxes(&result, assets[i]);
                if parts.iter().all(|b| {
                    floor.contains(b)
                        && base.contains(b)
                        && !robot.intersects(b)
                        && !others.iter().any(|other| b.intersects(other))
                }) {
                    chosen = Some(parts);
                    break;
                }
            }
        }
        let applied = chosen.is_some();
        if let Some(parts) = chosen {
            world[i] = parts;
        } else {
            result = item.clone();
        }
        let name = item["name"].as_str().unwrap_or(id);
        let mut record = |label: &str, value: Value, unit: &str, binding: Value| {
            let mut key = format!("{name} {label}");
            while values.contains_key(&key) {
                key.push_str(&format!(" ({id})"));
            }
            values.insert(
                key,
                json!({"source":"object_variation","value":value,"type":"number",
                "unit":unit,"binding":binding,"applied":applied}),
            );
        };
        if move_xy {
            for (k, axis) in ["x", "y"].into_iter().enumerate() {
                record(
                    &axis.to_uppercase(),
                    result["position_m"][k].clone(),
                    "m",
                    json!({"kind":"position","instance":id,"axis":axis}),
                );
            }
        }
        if rotate {
            record(
                "朝向",
                json!(result["yaw_deg"].as_f64().unwrap_or(0.0)),
                "deg",
                json!({"kind":"yaw","instance":id}),
            );
        }
        items[i] = result;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sample_trial_layout;

    fn task() -> Value {
        let mut task = json!({
            "robot":"Nano","target_objects":["white"],"assets":[],
            "scene":{"room_m":[3.8,2.8],"instances":[]}
        });
        for (id, pos, size, mobile) in [
            ("box", [0.42, -0.22, 0.0], [0.12, 0.10, 0.05], false),
            ("black", [0.42, -0.22, 0.05], [0.03, 0.02, 0.03], true),
            ("white", [0.52, 0.30, 0.0], [0.06, 0.06, 0.06], true),
        ] {
            task["scene"]["instances"].as_array_mut().unwrap().push(json!({
                "id":id,"name":id,"asset":{"id":id,"revision":1},"position_m":pos,"yaw_deg":0.0
            }));
            task["assets"].as_array_mut().unwrap().push(json!({
                "id":id,"revision":1,"geometry":{"colliders":[{"center_m":[0,0,size[2]/2.0],"size_m":size}]},
                "physics":{"movable":{"value":mobile},"graspable":{"value":mobile},"friction":{"value":0.7}}
            }));
        }
        task
    }

    #[test]
    fn variation_is_seeded_and_stays_on_the_original_support() {
        let task = task();
        let config = json!({"object_variation":{"position":true,"yaw":true}});
        let sample = |seed| sample_trial_layout(Some(&task), &config, seed).unwrap();
        let layout = sample(42);
        assert_eq!(layout, sample(42));
        assert_ne!(layout["scene"], sample(43)["scene"]);
        assert_eq!(layout["assets"], task["assets"]);
        assert_eq!(layout["materials"], json!({}));
        assert_eq!(layout["values"].as_object().unwrap().len(), 6);
        // Reference values shared with the Python worker.
        assert_eq!(layout["values"]["white X"]["value"], 0.487569026219);
        assert_eq!(layout["values"]["white Y"]["value"], 0.298488582260);
        assert!((layout["values"]["white 朝向"]["value"].as_f64().unwrap() - 8.285933195147663).abs() < 1e-10);
        for seed in 0..64 {
            let run = sample(seed);
            let items = &run["scene"]["instances"];
            let original = &task["scene"]["instances"];
            assert_eq!(items[0], original[0]);
            for i in [1, 2] {
                let [dx, dy] = [0, 1].map(|k| {
                    items[i]["position_m"][k].as_f64().unwrap() - original[i]["position_m"][k].as_f64().unwrap()
                });
                assert!(dx.hypot(dy) > 0.0 && dx.hypot(dy) <= 0.05 + EPS);
                assert_eq!(items[i]["position_m"][2], original[i]["position_m"][2]);
                let yaw = items[i]["yaw_deg"].as_f64().unwrap();
                assert!(0.0 < yaw.abs() && yaw.abs() <= 15.0);
                if i == 1 {
                    let (s, c) = yaw.to_radians().sin_cos();
                    assert!(dx.abs() + 0.015 * c + 0.010 * s.abs() <= 0.06 + EPS);
                    assert!(dy.abs() + 0.010 * c + 0.015 * s.abs() <= 0.05 + EPS);
                }
            }
        }
    }

    #[test]
    fn variation_options_are_independent_and_respect_explicit_bindings() {
        let mut task = task();
        task["scene"]["instances"][1]["yaw_deg"] = json!(90.0);
        task["scene"]["instances"][2]["start_area"] = json!({"bounds_m":[[0.4,0.2],[0.6,0.4]]});
        let sample = |config: Value| sample_trial_layout(Some(&task), &config, 42).unwrap();
        let source = &task["scene"]["instances"];
        assert_eq!(sample(json!({}))["scene"], task["scene"]);
        let xy = sample(json!({"object_variation":{"position":true}}));
        assert_eq!(xy["scene"]["instances"][1]["yaw_deg"], 90.0);
        assert_ne!(xy["scene"]["instances"][1]["position_m"], source[1]["position_m"]);
        let turn = sample(json!({"object_variation":{"yaw":true}}));
        assert_eq!(turn["scene"]["instances"][1]["position_m"], source[1]["position_m"]);
        assert!((turn["scene"]["instances"][1]["yaw_deg"].as_f64().unwrap() - 90.0).abs() <= 15.0);
        let mut config = json!({"active_start_areas":["white"],"parameters":[
            {"name":"custom","type":"number","unit":"m","default":0.43,
             "binding":{"kind":"position","instance":"black","axis":"x"}}]});
        let manual = sample(config.clone());
        config["object_variation"] = json!({"yaw":true,"position":true});
        let run = sample(config);
        assert_eq!(run["scene"]["instances"][2], manual["scene"]["instances"][2]);
        assert_eq!(run["scene"]["instances"][1]["position_m"], json!([0.43, -0.22, 0.05]));
        assert_ne!(run["scene"]["instances"][1]["yaw_deg"], 90.0);
    }

    #[test]
    fn variation_rejects_overlap_and_keeps_an_exact_fit_fixed() {
        let mut task = task();
        task["assets"][0]["geometry"]["colliders"][0]["size_m"] = json!([0.03, 0.02, 0.05]);
        task["scene"]["instances"][2]["position_m"] = json!([0.32, 0.20, 0.0]);
        let config = json!({"object_variation":{"position":true,"yaw":true}});
        let run = sample_trial_layout(Some(&task), &config, 42).unwrap();
        assert_eq!(run["scene"]["instances"][1], task["scene"]["instances"][1]);
        assert_eq!(run["values"]["black X"]["applied"], false);
        // First draw would intrude into the robot's initial footprint.
        let white = &run["scene"]["instances"][2];
        assert!(white["position_m"][0].as_f64().unwrap() > 0.32);
        assert_eq!(run["values"]["white X"]["applied"], true);
    }
}
