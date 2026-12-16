//! Read the policy's original camera and encoder channels at a recorded decision tick.
mod npz;
use anyhow::{bail, ensure, Context, Result};
use dorobot_nexus_native::{sha256_bytes, sha256_file};
use image::{imageops, RgbImage};
use serde_json::{json, Value};
use std::collections::BTreeMap;
use std::{
    fs,
    io::{BufRead, BufReader},
    path::{Path, PathBuf},
};

pub(super) const CAMERAS: [&str; 3] = ["head", "left_wrist", "right_wrist"];

pub(super) struct Exposure {
    pub image: RgbImage,
    pub channels: Value,
}

fn array(
    members: &mut BTreeMap<String, Vec<u8>>,
    channel: &str,
) -> Result<(String, Vec<usize>, Vec<u8>)> {
    let mut data = members
        .remove(&format!("{channel}.npy"))
        .context("Missing NPY channel")?;
    ensure!(
        data.starts_with(b"\x93NUMPY\x01\x00") && data.len() >= 10,
        "Invalid NPY member {channel}"
    );
    let offset = 10 + u16::from_le_bytes([data[8], data[9]]) as usize;
    let header = std::str::from_utf8(data.get(10..offset).context("Truncated NPY header")?)?;
    let field = |key: &str| -> Result<&str> {
        Ok(header
            .split_once(&format!("'{key}'"))
            .context("Missing NPY field")?
            .1
            .trim_start()
            .strip_prefix(':')
            .context("Invalid NPY field")?
            .trim_start())
    };
    ensure!(
        field("fortran_order")?.starts_with("False"),
        "Unsupported column-major exposure"
    );
    let dtype = field("descr")?
        .strip_prefix('\'')
        .and_then(|s| s.split_once('\''))
        .context("Invalid dtype")?
        .0
        .to_owned();
    let shape = field("shape")?
        .strip_prefix('(')
        .and_then(|s| s.split_once(')'))
        .context("Invalid NPY shape")?
        .0
        .split(',')
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(str::parse)
        .collect::<Result<Vec<_>, _>>()?;
    Ok((dtype, shape, data.split_off(offset)))
}

pub(super) fn packet(path: &Path, calibration: &Value, stamp: u64) -> Result<Exposure> {
    ensure!(
        path.metadata()?.len() <= 13_000_000,
        "Oversized exposure file"
    );
    let mut members = npz::decode(&fs::read(path)?)?;
    let (kind, shape, data) = array(&mut members, "stamp_ns")?;
    ensure!(
        kind == "<i8"
            && shape.is_empty()
            && u64::from_le_bytes(
                data.try_into()
                    .map_err(|_| anyhow::anyhow!("Invalid timestamp size"))?
            ) == stamp,
        "Wrong exposure timestamp"
    );
    let (kind, shape, data) = array(&mut members, "encoders")?;
    let n = calibration["joint_names"]
        .as_array()
        .context("Missing calibrated joints")?
        .len();
    let finite = match kind.as_str() {
        "<f4" => {
            data.len() == n * 4
                && data
                    .chunks_exact(4)
                    .all(|x| f32::from_le_bytes(x.try_into().unwrap()).is_finite())
        }
        "<f8" => {
            data.len() == n * 8
                && data
                    .chunks_exact(8)
                    .all(|x| f64::from_le_bytes(x.try_into().unwrap()).is_finite())
        }
        _ => false,
    };
    ensure!(shape == [n] && finite, "Invalid encoders");
    let mut channels = json!({"encoders":sha256_bytes(&data)});
    let mut frames = vec![];
    for cam in CAMERAS {
        let (dtype, shape, data) = array(&mut members, cam)?;
        let &[h, w, 3] = shape.as_slice() else {
            bail!("Wrong RGB shape for {cam}")
        };
        ensure!(
            dtype == "|u1"
                && (1..=4096).contains(&w)
                && (1..=4096).contains(&h)
                && data.len() == w * h * 3,
            "Invalid {cam} pixels"
        );
        if let Some(res) = calibration["cameras"][cam].get("resolution") {
            ensure!(*res == json!([w, h]), "Camera calibration mismatch")
        }
        channels[cam] = json!(sha256_bytes(&data));
        frames.push(RgbImage::from_raw(w as u32, h as u32, data).context("Truncated RGB image")?);
    }
    let image = strip(frames);
    Ok(Exposure { image, channels })
}

fn strip(frames: Vec<RgbImage>) -> RgbImage {
    let mut image = RgbImage::new(
        frames.iter().map(|im| im.width()).sum(),
        frames.iter().map(|im| im.height()).max().unwrap(),
    );
    let mut x = 0;
    for frame in frames {
        imageops::replace(&mut image, &frame, x, 0);
        x += i64::from(frame.width());
    }
    image
}
fn png_packet(
    trial: &Path,
    tick: u64,
    stamp: u64,
    cal: &Value,
    action: &Value,
) -> Result<Exposure> {
    ensure!(action["stamp_ns"] == stamp, "Wrong PNG exposure timestamp");
    let encoders = action["encoders"]
        .as_array()
        .context("Missing exposure encoders")?;
    ensure!(
        cal["joint_names"]
            .as_array()
            .is_some_and(|j| j.len() == encoders.len()),
        "Encoder count differs from calibration"
    );
    let mut bytes = Vec::new();
    for n in encoders {
        bytes.extend_from_slice(&n.as_f64().context("Invalid encoder")?.to_le_bytes());
    }
    let mut channels = json!({"encoders":sha256_bytes(&bytes)});
    let mut frames = Vec::new();
    for cam in CAMERAS {
        let path = trial.join(format!("grasp-observations/{tick:06}/{cam}.png"));
        let raw = fs::read(path)?;
        ensure!(
            action["frame_sha256"][cam] == sha256_bytes(&raw),
            "Changed {cam} exposure"
        );
        let img = image::load_from_memory_with_format(&raw, image::ImageFormat::Png)?.into_rgb8();
        ensure!(
            cal["cameras"][cam]["resolution"] == json!([img.width(), img.height()]),
            "Wrong {cam} geometry"
        );
        channels[cam] = json!(sha256_bytes(img.as_raw()));
        frames.push(img);
    }
    Ok(Exposure {
        image: strip(frames),
        channels,
    })
}

pub(super) fn journal(path: &Path) -> Result<Vec<Value>> {
    BufReader::new(fs::File::open(path)?)
        .lines()
        .map(|line| Ok(serde_json::from_str(&line?)?))
        .collect()
}

/// The exposure used for the first differing motor action, or the first exposure of identical runs.
pub(super) fn retained_tick(trial: &Path, action: Option<u64>) -> Option<u64> {
    let mut ticks = fs::read_dir(trial.join("grasp-observations"))
        .ok()?
        .filter_map(|entry| {
            let path = entry.ok()?.path();
            let tick = path.file_name()?.to_str()?.parse::<u64>().ok()?;
            path.join("head.png").is_file().then_some(tick)
        })
        .collect::<Vec<_>>();
    ticks.sort_unstable();
    match action {
        Some(at) => ticks
            .partition_point(|&tick| tick <= at)
            .checked_sub(1)
            .map(|i| ticks[i]),
        None => ticks.first().copied(),
    }
}

pub(super) fn compare(pairs: &[Option<(PathBuf, u64)>; 2], out: &Path) -> Result<()> {
    let mut views = json!({});
    for (side, pair) in ["previous", "current"].into_iter().zip(pairs) {
        let Some((trial, tick)) = pair else { continue };
        let result = super::experiment_replay::read(&trial.join("result.json"))?;
        ensure!(
            result["kind"] == "table-transfer",
            "Expected a table transfer"
        );
        let cal = super::experiment_replay::read(&trial.join("calibration.json"))?;
        let stamp = (*tick as f64
            * cal["physics_dt_s"]
                .as_f64()
                .context("Missing physics timestep")?
            * 1e9)
            .round() as u64;
        let stopped = &result["last_pickup_observation"];
        let file = if stopped["stopped_tick"] == *tick && stopped["stamp_ns"] == stamp {
            let name = "last-pickup-observation.npz";
            ensure!(
                stopped["file"] == name && stopped["sha256"] == sha256_file(&trial.join(name))?,
                "Stopped packet has changed"
            );
            name.into()
        } else if trial.join(format!("grasp-observations/{tick:06}")).is_dir() {
            format!("grasp-observations/{tick:06}")
        } else {
            format!("grasp-observations/{tick:06}.npz")
        };
        let path = trial.join(&file);
        let (exposure, hash) = if file.starts_with("grasp-observations/") {
            let actions = journal(&trial.join("actions.jsonl"))?;
            let action = actions
                .iter()
                .find(|a| {
                    a["op"] == "grasp observation" && a["tick"] == *tick && a["stamp_ns"] == stamp
                })
                .context("Missing recorded grasp observation")?;
            if path.is_dir() {
                (
                    png_packet(trial, *tick, stamp, &cal, action)?,
                    sha256_bytes(&serde_json::to_vec(action)?),
                )
            } else {
                (packet(&path, &cal, stamp)?, sha256_file(&path)?)
            }
        } else {
            (packet(&path, &cal, stamp)?, sha256_file(&path)?)
        };
        fs::write(out.join(format!("{side}.rgb")), exposure.image.as_raw())?;
        views[side] = json!({"trial":trial.file_name().and_then(|n|n.to_str()).context("Invalid trial id")?,"tick":tick,"stamp_ns":stamp,"channels":exposure.channels,
            "file":file,"width":exposure.image.width(),"height":exposure.image.height(),"packet_sha256":hash});
    }
    ensure!(
        views.as_object().is_some_and(|m| !m.is_empty()),
        "No retained observations"
    );
    let same = (!views["previous"].is_null() && !views["current"].is_null()).then(|| {
        views["previous"]["channels"] == views["current"]["channels"]
            && views["previous"]["stamp_ns"] == views["current"]["stamp_ns"]
    });
    fs::write(
        out.join("observations.json"),
        serde_json::to_vec(&json!({"cameras":CAMERAS,"views":views,"identical_inputs":same}))?,
    )?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    // NumPy savez_compressed: three 3x2 RGB images (10, 20, 30), f64 encoder 0.75 and tick 1.
    const PACKET:&str=concat!(
        "504b03042d000000080000002100a2aeebb1ffffffffffffffff08001400686561642e6e707901001000920000000000",
        "000049000000000000009bec17ea1b10c9c850c650ad9e925a9c5ca46ea5a05e536aa8aea3a09e965f54529498179f5f",
        "94920a12774bcc294e058a17672416a402f91a463a0ac640a4a9a350ab401ee0c20400504b03042d0000000800000021",
        "002ed64c28ffffffffffffffff0e0014006c6566745f77726973742e6e70790100100092000000000000004a00000000",
        "0000009bec17ea1b10c9c850c650ad9e925a9c5ca46ea5a05e536aa8aea3a09e965f54529498179f5f94920a12774bcc",
        "294e058a17672416a402f91a463a0ac640a4a9a350ab401ee012c10000504b03042d000000080000002100aa012e5fff",
        "ffffffffffffff0f00140072696768745f77726973742e6e70790100100092000000000000004a000000000000009bec",
        "17ea1b10c9c850c650ad9e925a9c5ca46ea5a05e536aa8aea3a09e965f54529498179f5f94920a12774bcc294e058a17",
        "672416a402f91a463a0ac640a4a9a350ab401ee092c30000504b03042d000000080000002100e24fc055ffffffffffff",
        "ffff0c001400656e636f646572732e6e707901001000880000000000000049000000000000009bec17ea1b10c9c850c6",
        "50ad9e925a9c5ca46ea5a06e9366a1aea3a09e965f54529498179f5f94920a12774bcc294e058a17672416a402f91a86",
        "3a9a3a0ab50a14002e063078610f00504b03042d000000080000002100c8e32348ffffffffffffffff0c001400737461",
        "6d705f6e732e6e707901001000880000000000000048000000000000009bec17ea1b10c9c850c650ad9e925a9c5ca46e",
        "a5a06e9369a1aea3a09e965f54529498179f5f94920a12774bcc294e058a17672416a402f91a9a3a0ab50a1401ae8669",
        "3318400000504b01022d032d000000080000002100a2aeebb14900000092000000080000000000000000000000800100",
        "000000686561642e6e7079504b01022d032d0000000800000021002ed64c284a000000920000000e0000000000000000",
        "0000008001830000006c6566745f77726973742e6e7079504b01022d032d000000080000002100aa012e5f4a00000092",
        "0000000f000000000000000000000080010d01000072696768745f77726973742e6e7079504b01022d032d0000000800",
        "00002100e24fc05549000000880000000c0000000000000000000000800198010000656e636f646572732e6e7079504b",
        "01022d032d000000080000002100c8e3234848000000880000000c000000000000000000000080011f0200007374616d",
        "705f6e732e6e7079504b0506000000000500050023010000a50200000000",
    );
    #[test]
    fn numpy_and_native_png_packets_compare_the_original_pixels_and_encoders() {
        let tmp = tempfile::tempdir().unwrap();
        let raw: Vec<u8> = PACKET
            .as_bytes()
            .chunks_exact(2)
            .map(|pair| u8::from_str_radix(std::str::from_utf8(pair).unwrap(), 16).unwrap())
            .collect();
        let mut pairs = [None, None];
        for (i, name) in ["old", "new"].iter().enumerate() {
            let dir = tmp.path().join(name);
            let obs = dir.join("grasp-observations");
            fs::create_dir_all(&obs).unwrap();
            let mut cal = json!({"joint_names":["j"],"physics_dt_s":0.01});
            let mut act =
                json!({"op":"grasp observation","tick":1,"stamp_ns":10000000,"encoders":[0.75]});
            for (j, cam) in CAMERAS.iter().enumerate() {
                cal["cameras"][cam]["resolution"] = json!([3, 2]);
                if i == 1 {
                    let folder = obs.join("000001");
                    fs::create_dir_all(&folder).unwrap();
                    let path = folder.join(format!("{cam}.png"));
                    RgbImage::from_pixel(3, 2, image::Rgb([10 * (j as u8 + 1); 3]))
                        .save(&path)
                        .unwrap();
                    act["frame_sha256"][cam] = json!(sha256_file(&path).unwrap());
                }
            }
            if i == 0 {
                fs::write(obs.join("000001.npz"), &raw).unwrap();
            }
            for (file, value) in [
                ("calibration.json", cal),
                ("actions.jsonl", act),
                (
                    "result.json",
                    json!({"kind":"table-transfer","physics_ticks":1}),
                ),
            ] {
                fs::write(dir.join(file), value.to_string()).unwrap();
            }
            pairs[i] = Some((dir, 1));
        }
        compare(&pairs, tmp.path()).unwrap();
        let out =
            super::super::experiment_replay::read(&tmp.path().join("observations.json")).unwrap();
        assert_eq!(out["identical_inputs"], true);
        assert_eq!(
            fs::read(tmp.path().join("current.rgb")).unwrap(),
            fs::read(tmp.path().join("previous.rgb")).unwrap()
        );
        fs::write(
            tmp.path().join("new/grasp-observations/000001/head.png"),
            b"changed",
        )
        .unwrap();
        assert!(compare(&pairs, tmp.path()).is_err());
    }
}
