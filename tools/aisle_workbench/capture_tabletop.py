"""Record one aligned Orbbec RGB-D observation in a new folder for Studio."""
import argparse
import json
from pathlib import Path
import tempfile
import time

import cv2
import numpy as np


def capture(parent, serial=None):
    try:
        import pyorbbecsdk as ob
    except ImportError as exc:
        raise RuntimeError("相机所在电脑的 Python 需要 pyorbbecsdk；也可以直接打开已录制的采集文件。") from exc
    ctx = ob.Context()
    devices = ctx.query_devices()
    available = {}
    for i in range(devices.get_count()):
        device = devices.get_device_by_index(i)
        available[device.get_device_info().get_serial_number()] = device
    if serial is None and len(available)==1:
        serial = next(iter(available))
    if serial not in available:
        raise ValueError("请选择相机序列号。可见设备：" + (", ".join(available) or "无"))
    pipe = ob.Pipeline(available[serial])
    cfg = ob.Config()
    colors = pipe.get_stream_profile_list(ob.OBSensorType.COLOR_SENSOR)
    profile = colors.get_video_stream_profile(640, 480, ob.OBFormat.RGB, 30)
    cfg.enable_stream(profile)
    cfg.enable_stream(pipe.get_stream_profile_list(ob.OBSensorType.DEPTH_SENSOR).get_default_video_stream_profile())
    pipe.enable_frame_sync()
    align = ob.AlignFilter(align_to_stream=ob.OBStreamType.COLOR_STREAM)
    pipe.start(cfg)
    try:
        end = time.monotonic()+8
        while time.monotonic()<end:
            frames = pipe.wait_for_frames(250)
            if not frames or not frames.get_color_frame() or not frames.get_depth_frame():
                continue
            aligned = align.process(frames)
            if not aligned:
                continue
            if not hasattr(aligned, "get_depth_frame"):
                aligned = aligned.as_frame_set()
            color, depth = aligned.get_color_frame(), aligned.get_depth_frame()
            if not color or not depth:
                continue
            h,w = color.get_height(),color.get_width()
            if (depth.get_height(),depth.get_width())!=(h,w):
                continue
            rgb=np.frombuffer(color.get_data(),np.uint8).reshape(h,w,3).copy()
            raw_depth=np.frombuffer(depth.get_data(),np.uint16).reshape(h,w).copy()
            if np.count_nonzero(raw_depth)<100:
                continue
            scale=depth.get_depth_scale()
            break
        else:
            raise RuntimeError("没有收到对齐且有效的彩色和深度帧。")
        intrinsic=profile.get_intrinsic()
        distortion=profile.get_distortion()
        coeffs=[getattr(distortion,k) for k in ("k1","k2","p1","p2","k3","k4","k5","k6")]
        k=np.array([[intrinsic.fx,0,intrinsic.cx],[0,intrinsic.fy,intrinsic.cy],[0,0,1.]])
        mx,my=cv2.initUndistortRectifyMap(k,np.array(coeffs),None,k,(w,h),cv2.CV_32FC1)
        rgb=cv2.remap(rgb,mx,my,cv2.INTER_LINEAR)
        raw_depth=cv2.remap(raw_depth,mx,my,cv2.INTER_NEAREST)
    finally:
        pipe.stop()
    parent=Path(parent)
    folder=Path(tempfile.mkdtemp(prefix="studio-rgbd-",dir=parent))
    for name,data in (("color.png",rgb[:,:,::-1]),("depth.png",raw_depth)):
        ok,encoded=cv2.imencode(".png",data)
        if not ok:
            raise RuntimeError("PNG 编码失败")
        (folder/name).write_bytes(encoded.tobytes())
    manifest=folder/"capture.json"
    manifest.write_text(json.dumps(dict(color="color.png",depth="depth.png",aligned_to="color",
        serial=serial,intrinsics=[intrinsic.fx,intrinsic.fy,intrinsic.cx,intrinsic.cy],
        depth_scale_mm=scale),indent=2),encoding="utf-8")
    return manifest


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory",type=Path)
    parser.add_argument("--serial")
    args=parser.parse_args()
    print(capture(args.directory,args.serial))
