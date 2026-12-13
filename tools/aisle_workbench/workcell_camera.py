"""Portable registration of a fixed optical setup in the robot ground frame."""
import json
import os
from pathlib import Path
import tempfile

import numpy as np
from tabletop_photo import validate_pose


def save_json(path, data):
    path = Path(path)
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as tmp:
        name = tmp.name
    try:
        Path(name).write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf8")
        os.replace(name, path)
    finally:
        Path(name).unlink(missing_ok=True)


def camera_key(path, image, intrinsics):
    manifest = json.loads(Path(path).read_bytes())
    return dict(serial=manifest.get("serial") or "", size=list(image.size),
                intrinsics=list(map(float, intrinsics)))


def profile(key, pose, digest, marks):
    return dict(schema="aisle.camera-registration.v1", frame="robot_ground",
                camera=key, base_from_camera=validate_pose(pose).tolist(),
                calibration_capture=digest, calibration_pixels=list(marks))


def restore(data, key, current_pose):
    if data.get("schema") != "aisle.camera-registration.v1" or data.get("frame") != "robot_ground":
        raise ValueError("请选择 Studio 工位标定文件。")
    camera = data["camera"]
    if (camera["size"] != key["size"] or camera["serial"] != key["serial"]
            or not np.allclose(camera["intrinsics"], key["intrinsics"], rtol=0, atol=.001)):
        raise ValueError("相机序列号、分辨率或内参与标定文件不匹配。")
    pose = validate_pose(data["base_from_camera"])
    if current_pose is not None and not np.allclose(pose, current_pose, atol=1e-5, rtol=0):
        raise ValueError("该帧已有不同的相机位姿，请核对标定或重新采集。")
    return pose
