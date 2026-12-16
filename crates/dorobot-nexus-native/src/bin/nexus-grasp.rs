//! CPU contact integration in Studio's Nexus3D rigid-body world.
//! Only the base and gripper pads are driven. Targets are unconstrained dynamic bodies.
use nexus3d::{prelude::NexusState, rapier::prelude::*};
use serde::{Deserialize, Serialize};
use std::io;

#[derive(Deserialize)]
struct Body {
    kind: String,
    shape: String,
    size: [f32; 3],
    pos: [f32; 3],
    yaw: f32,
    friction: f32,
    mass: f32,
}

#[derive(Deserialize)]
struct Request {
    bodies: Vec<Body>,
    // Kinematic trajectories at 50 Hz, xyz in metres.
    path: Vec<Vec<[f32; 3]>>,
}

#[derive(Serialize)]
struct Sample {
    objects: Vec<[f32; 7]>,
    speed: Vec<[f32; 2]>,
    contacts: Vec<[usize; 2]>,
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let req: Request = serde_json::from_reader(io::stdin().lock())?;
    let mut state = NexusState::default();
    let mut moving = Vec::new();
    let mut free = Vec::new();
    for (idx, b) in req.bodies.iter().enumerate() {
        let builder = match b.kind.as_str() {
            "fixed" => RigidBodyBuilder::fixed(),
            "servo" => RigidBodyBuilder::kinematic_position_based(),
            "free" => RigidBodyBuilder::dynamic()
                .can_sleep(false)
                .ccd_enabled(true),
            _ => return Err("invalid body type".into()),
        };
        if !b.size.iter().all(|x| *x > 0.0 && x.is_finite()) || b.friction < 0.0 || b.mass <= 0.0 {
            return Err("invalid geometry or material".into());
        }
        let [x, y, z] = b.size.map(|a| a * 0.5);
        let shape = match b.shape.as_str() {
            "ball" => ColliderBuilder::ball(x),
            "cylinder" => {
                let mut points = Vec::new();
                for i in 0..24 {
                    let theta = (i as f32 + 0.5) * std::f32::consts::TAU / 24.;
                    for end in [-x, x] {
                        points.push(Vector::new(end, y * theta.cos(), z * theta.sin()));
                    }
                }
                ColliderBuilder::convex_hull(&points).ok_or("invalid cylinder")?
            }
            "box" => ColliderBuilder::cuboid(x, y, z),
            _ => return Err("invalid shape".into()),
        };
        let rigid = builder
            .angular_damping(if b.shape == "box" { 0.05 } else { 3.0 })
            .translation(Vector::from_array(b.pos))
            .rotation(Vector::new(0., 0., b.yaw))
            .build();
        let col = shape
            .user_data(idx as u128)
            .friction(b.friction)
            .mass(b.mass)
            .build();
        let h = state.insert_rigid_body(rigid, col);
        match b.kind.as_str() {
            "servo" => moving.push(h),
            "free" => free.push(h),
            _ => {}
        }
    }
    let world = state.rbd_world_mut(0);
    world.gravity = Vector::new(0., 0., -9.81);
    let params = &mut world.integration_parameters;
    params.dt = 0.002;
    params.normalized_allowed_linear_error = 0.00001;
    params.normalized_prediction_distance = 0.0002;
    params.num_solver_iterations = 8;
    params.num_internal_pgs_iterations = 3;
    params.max_ccd_substeps = 2;
    let mut samples = Vec::new();
    for pair in req.path.windows(2) {
        if pair.iter().any(|x| x.len() != moving.len()) {
            return Err("servo count mismatch".into());
        }
        for i in 1..=10 {
            for (j, h) in moving.iter().enumerate() {
                let a = Vector::from_array(pair[0][j]);
                let b = Vector::from_array(pair[1][j]);
                world.bodies[*h].set_next_kinematic_translation(a.lerp(b, i as f32 / 10.));
            }
            world.step();
            let mut frame = Sample {
                objects: vec![],
                speed: vec![],
                contacts: vec![],
            };
            for h in &free {
                let body = &world.bodies[*h];
                let p = body.translation();
                let r = body.rotation();
                if !p.is_finite() || !r.is_finite() {
                    return Err("unstable state".into());
                }
                frame.objects.push([p.x, p.y, p.z, r.w, r.x, r.y, r.z]);
                frame
                    .speed
                    .push([body.linvel().length(), body.angvel().length()]);
            }
            for c in world.contact_pairs() {
                if c.has_any_active_contact() && c.total_impulse_magnitude() > 1e-9 {
                    frame.contacts.push(
                        [c.collider1, c.collider2].map(|h| world.colliders[h].user_data as usize),
                    );
                }
            }
            samples.push(frame);
        }
    }
    serde_json::to_writer(io::stdout().lock(), &samples)?;
    Ok(())
}
