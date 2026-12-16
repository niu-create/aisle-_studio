//! Standalone Adora Nano Nexus 3D simulation HTTP server binary (pure Rust, zero Python).

use std::path::PathBuf;

use dorobot_nexus_native::sim_server::{default_cam_dims, default_demo_env, serve_http};

fn resolve_default_urdf() -> PathBuf {
    let candidates = [
        PathBuf::from("data/adora_nano/adora_nano.urdf"),
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../data/adora_nano/adora_nano.urdf"),
    ];
    for p in candidates {
        if p.is_file() {
            return p;
        }
    }
    PathBuf::from("data/adora_nano/adora_nano.urdf")
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut bind = "127.0.0.1:8765".to_owned();
    let mut urdf = resolve_default_urdf();
    let mut scene_path: Option<PathBuf> = None;
    let mut seed: u64 = 0;
    let (mut width, mut height) = default_cam_dims();

    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--bind" => {
                if let Some(v) = args.next() {
                    bind = v;
                }
            }
            "--urdf" => {
                if let Some(v) = args.next() {
                    urdf = PathBuf::from(v);
                }
            }
            "--scene" => {
                if let Some(v) = args.next() {
                    scene_path = Some(PathBuf::from(v));
                }
            }
            "--seed" => {
                if let Some(v) = args.next() {
                    seed = v.parse().unwrap_or(0);
                }
            }
            "--width" => {
                if let Some(v) = args.next() {
                    width = v.parse().unwrap_or(width);
                }
            }
            "--height" => {
                if let Some(v) = args.next() {
                    height = v.parse().unwrap_or(height);
                }
            }
            "--help" | "-h" => {
                println!(
                    "Usage: nano_sim_server [--bind 127.0.0.1:8765] [--urdf PATH] [--scene PATH] [--seed N] [--width 480] [--height 360]"
                );
                return Ok(());
            }
            other => {
                eprintln!("Ignoring unknown argument: {other}");
            }
        }
    }

    let env = if let Some(ref sp) = scene_path {
        dorobot_nexus_native::load_scene_environment(sp.as_path())?
    } else {
        default_demo_env(seed)
    };
    serve_http(&bind, urdf, env, None, width, height)?;
    Ok(())
}
