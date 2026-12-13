use dorobot_studio_core::api::aisle::Robot;
use serde_json::Value;
use std::path::Path;

/// Typed capability descriptor for a supported robot platform so generic UI
/// pages avoid ad-hoc robot identity branches.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct RobotCapabilities {
    pub supports_onboard_rgb: bool,
    pub supports_camera_calibration: bool,
    pub calibration_note: &'static str,
    pub camera_mounts: &'static [(&'static str, &'static str)],
}

const NANO_CAMERAS: &[(&str, &str)] = &[
    ("head", "Head"),
    ("left_wrist", "Left wrist"),
    ("right_wrist", "Right wrist"),
];

impl RobotCapabilities {
    pub(crate) fn for_robot(robot: Robot) -> Self {
        match robot {
            Robot::Nano => Self {
                supports_onboard_rgb: true,
                supports_camera_calibration: true,
                calibration_note: "",
                camera_mounts: NANO_CAMERAS,
            },
            Robot::G1 => Self {
                supports_onboard_rgb: false,
                supports_camera_calibration: false,
                calibration_note: "Uses joint encoders and IMU telemetry. Check adapters in Hardware preflight.",
                camera_mounts: &[],
            },
        }
    }
}

/// One line of Robot > Cameras for a camera of the active survey (the imported robot override or
/// the workspace survey): its own frame size, vertical field of view and mount link, in place
/// of the built-in defaults. `None` when the survey does not describe the camera's optics.
pub(crate) fn surveyed_camera_line(label: &str, camera: &serde_json::Value) -> Option<String> {
    let size = camera["resolution"].as_array()?;
    let (width, height) = (size.first()?.as_f64()?, size.get(1)?.as_f64()?);
    let focal = camera["intrinsics"][1][1].as_f64().filter(|f| *f > 0.0)?;
    let fov = (2.0 * (height / (2.0 * focal)).atan()).to_degrees();
    let mut line = format!("{label} · {width:.0}×{height:.0} · FOV {fov:.0}°");
    if let Some(link) = camera["parent_link"].as_str() {
        line.push_str(&format!(" · {link}"));
    }
    Some(line)
}

/// Shared worker registry loader backed by `DOROBOT_AISLE_WORKERS`, used by
/// both Run -> Simulation's remote worker drawer and Run -> Experiments.
pub(crate) fn registered_worker_aliases() -> Result<Vec<String>, String> {
    let mut aliases = vec!["local".to_string()];
    if let Some(path) = std::env::var_os("DOROBOT_AISLE_WORKERS") {
        let bytes = std::fs::read(Path::new(&path))
            .map_err(|e| format!("Cannot open worker registry: {e}"))?;
        let data: Value = serde_json::from_slice(&bytes)
            .map_err(|e| format!("Cannot parse worker registry: {e}"))?;
        aliases.extend(
            data.as_object()
                .ok_or("Invalid worker registry")?
                .keys()
                .filter(|n| *n != "local")
                .cloned(),
        );
    }
    Ok(aliases)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nano_capabilities_enable_cameras() {
        let caps = RobotCapabilities::for_robot(Robot::Nano);
        assert!(caps.supports_onboard_rgb);
        assert!(caps.supports_camera_calibration);
        assert_eq!(caps.camera_mounts.len(), 3);
    }

    #[test]
    fn a_surveyed_camera_is_described_by_its_own_optics() {
        let camera = serde_json::json!({
            "parent_link": "head_tilt",
            "resolution": [480, 360],
            "intrinsics": [[300.0, 0, 240], [0, 300.0, 180], [0, 0, 1]],
        });
        assert_eq!(
            surveyed_camera_line("Head", &camera).as_deref(),
            Some("Head · 480×360 · FOV 62° · head_tilt")
        );
        // No optics in the survey: the caller keeps its default line.
        assert_eq!(surveyed_camera_line("Head", &serde_json::Value::Null), None);
        assert_eq!(
            surveyed_camera_line("Head", &serde_json::json!({"resolution": [480, 360]})),
            None
        );
    }

    #[test]
    fn g1_capabilities_report_encoder_telemetry() {
        let caps = RobotCapabilities::for_robot(Robot::G1);
        assert!(!caps.supports_onboard_rgb);
        assert!(!caps.supports_camera_calibration);
        assert!(caps.camera_mounts.is_empty());
        assert!(!caps.calibration_note.is_empty());
    }
}
