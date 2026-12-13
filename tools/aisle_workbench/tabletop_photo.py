"""Fit a horizontal tabletop and box proxies in a registered RGB-D capture."""
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageOps


def validate_pose(value):
    pose = np.asarray(value, dtype=float)
    if (pose.shape != (4, 4) or not np.isfinite(pose).all()
            or not np.allclose(pose[3], [0, 0, 0, 1])
            or not np.allclose(pose[:3, :3].T @ pose[:3, :3], np.eye(3), atol=1e-4)
            or abs(np.linalg.det(pose[:3, :3])-1) > 1e-4):
        raise ValueError("相机到机器人坐标变换必须是有效的刚体变换。")
    return pose


def camera_points(depth, intrinsics, scale):
    fx, fy, cx, cy = intrinsics
    if (depth.ndim != 2 or depth.dtype != np.uint16 or not np.isfinite([*intrinsics, scale]).all()
            or min(fx, fy, scale) <= 0):
        raise ValueError("需要对齐的 16 位深度 PNG、有效相机内参和毫米深度系数。")
    y, x = np.indices(depth.shape, dtype=np.float32)
    z = depth.astype(np.float32) * scale
    return np.stack(((x-cx)*z/fx, (y-cy)*z/fy, z), axis=-1)


def pose_from_marks(points, pixels, origin_mm):
    xyz = []
    for u, v in pixels:
        patch = points[max(0,v-2):v+3, max(0,u-2):u+3]
        patch = patch[patch[..., 2] > 0]
        if len(patch) < 5:
            raise ValueError("标记处缺少深度，请在桌面有效深度区域重新选点。")
        xyz.append(np.median(patch, axis=0))
    origin, along_x, along_y = xyz
    x, y = along_x-origin, along_y-origin
    if min(np.linalg.norm(x), np.linalg.norm(y)) < 50:
        raise ValueError("三个参考点请至少相隔 50 毫米。")
    x /= np.linalg.norm(x)
    y /= np.linalg.norm(y)
    if abs(np.dot(x, y)) > 0.15:
        raise ValueError("机器人正前和正左两条参考线应相互垂直。")
    z = np.cross(x, y)
    z /= np.linalg.norm(z)
    if z @ origin >= 0:
        raise ValueError("坐标轴朝向不正确，请按原点、正前、正左顺序点击。")
    pose = np.eye(4)
    pose[:3,:3] = [x, np.cross(z, x), z]
    pose[:3,3] = (np.asarray(origin_mm) - pose[:3,:3] @ origin) / 1000
    return validate_pose(pose)


def contours(mask):
    return sorted(cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)[0], key=cv2.contourArea, reverse=True)


def metric_item(kind, xy, height, bottom, contour):
    (x, y), (length, width), angle = cv2.minAreaRect(np.ascontiguousarray(xy, dtype=np.float32))
    if length < width:
        length, width, angle = width, length, angle+90
    values = [length, width, height, x, y, bottom, (angle+90)%180-90]
    sources = ["depth"] * 7
    if kind == "table":
        sources[5] = "default"  # feet on floor
    return dict(kind=kind, values=[round(float(n), 2) for n in values], sources=sources,
                outline=cv2.approxPolyDP(contour, 1.5, True).reshape(-1,2).tolist())


def measure(depth, intrinsics, scale, pose):
    pose = validate_pose(pose)
    points = camera_points(depth, intrinsics, scale)
    xyz = points @ pose[:3,:3].T + 1000*pose[:3,3]
    height = xyz[...,2]
    valid = (depth > 0) & (height > 40) & (height < 2400)
    if valid.sum() < 100:
        raise ValueError("没有足够的地面以上有效深度点。")
    bins = np.bincount(np.rint(height[valid]/5).astype(int))
    level = 5 * int(np.argmax(bins))
    plane = valid & (np.abs(height-level) <= 6)
    groups = contours(plane)
    if not groups or cv2.contourArea(groups[0]) < max(100, depth.size*0.04):
        raise ValueError("未发现占据足够画面的水平桌面，请检查标定及拍摄范围。")
    desk = groups[0]
    mask = np.zeros(depth.shape, np.uint8)
    cv2.drawContours(mask, [desk], -1, 1, cv2.FILLED)
    top = np.median(height[plane & (mask > 0)])
    result = [metric_item("table", xyz[plane & (mask > 0),:2], top, 0., desk)]
    # Only boxes inside the visible support polygon, raised above the table.
    raised = (mask > 0) & valid & (height > top+7) & (height < top+450)
    for contour in contours(raised):
        if cv2.contourArea(contour) < 30:
            break
        region = np.zeros_like(mask)
        cv2.drawContours(region, [contour], -1, 1, cv2.FILLED)
        rows = xyz[(region > 0) & raised]
        roof = np.percentile(rows[:,2], 95)
        upper = rows[rows[:,2] >= roof-4, :2]
        if len(upper) >= 12:
            box = metric_item("box", upper, roof-top, top, contour)
            if min(box["values"][:3]) >= 3:
                result.append(box)
        if len(result) >= 32:
            break
    return result


def reviewed(item, values):
    values = list(map(float, values))
    if len(values) != 7 or not np.isfinite(values).all() or min(values[:3]) <= 0:
        raise ValueError("尺寸须为正数，位置和角度须为有限数值。")
    fitted = dict(kind=item["kind"], values=values, sources=[
        src if value == old else "manual" for value, old, src in zip(values, item["values"], item["sources"])])

    if item.get("appearance"):
        fitted["appearance"] = item["appearance"]
    if "srgb" in item:
        fitted["srgb"] = list(item["srgb"])
    return fitted


DEFAULT_TABLE_MM = (1200, 600, 750)


def photo_item(kind, outline, box_index=0):
    # Uncalibrated photo coordinates use an editable demonstration layout in robot millimetres.
    if kind == "table":
        values = [*DEFAULT_TABLE_MM, 900, 0, 0, 0]
    else:
        row, column = divmod(box_index, 6)
        x = 450 + 100 * column
        y = 80 * ((row + 1) // 2) * (-1 if row % 2 else 1)
        values = [50, 40, 30, x, y, DEFAULT_TABLE_MM[2], 0]
    return dict(kind=kind, values=values, sources=["default"]*7, outline=outline)


# Hue ranges are in OpenCV's 0..179 scale. Red straddles the hue origin.
def colour_masks(rgb):
    hue, saturation, value = cv2.split(cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV))
    vivid = (saturation >= 85) & (value >= 45)
    return {"red": vivid & ((hue <= 10) | (hue >= 169)),
            "green": vivid & (hue >= 38) & (hue <= 84),
            "blue": vivid & (hue >= 98) & (hue <= 135)}


def sample_box_colour(image, item):
    if item["kind"] != "box" or "srgb" in item:
        return
    outline = np.asarray(item["outline"], np.float32)
    x,y,w,h = cv2.boundingRect(outline)
    crop = image.crop((x,y,x+w,y+h))
    crop.thumbnail((96,96))
    polygon = np.rint((outline - [x,y]) * [crop.width/w,crop.height/h]).astype(np.int32)
    inside = np.zeros((crop.height,crop.width), np.uint8)
    cv2.fillPoly(inside,[polygon],1)
    # Sample the dominant interior material, avoiding background, highlights and cast shadows.
    inset = cv2.erode(inside, np.ones((3, 3), np.uint8), borderType=cv2.BORDER_CONSTANT, borderValue=0)
    pixels = np.asarray(crop)[(inset if inset.any() else inside) != 0].astype(np.int32)
    if not len(pixels):
        return
    bins = pixels // 32
    keys = bins @ [64, 8, 1]
    winner = np.bincount(keys, minlength=512).argmax()
    centre = np.median(pixels[keys == winner], axis=0)
    nearby = pixels[np.max(np.abs(pixels - centre), axis=1) <= 24]
    rgb = np.rint(np.median(nearby, axis=0)).astype(np.uint8)
    item["srgb"] = rgb.tolist()
    item["appearance"] = next((name for name, mask in colour_masks(rgb.reshape(1, 1, 3)).items()
                               if mask.item()), "neutral")


def same_region(a, b):
    x,y,w,h = a
    u,v,s,t = b
    overlap = max(0,min(x+w,u+s)-max(x,u)) * max(0,min(y+h,v+t)-max(y,v))
    return overlap > .5 * (w*h + s*t - overlap)


def rgb_proposals(image):
    rgb = np.asarray(image)
    # Work on a thumbnail, keep every reported outline in source-image coordinates.
    scale = min(1., 900 / max(image.size))
    reduced = cv2.resize(rgb, None, fx=scale, fy=scale)
    gray = cv2.cvtColor(reduced, cv2.COLOR_RGB2GRAY)
    edges = cv2.Canny(cv2.GaussianBlur(gray, (5,5), 0), 35, 110)
    edges = cv2.morphologyEx(edges, cv2.MORPH_CLOSE, np.ones((3,3),np.uint8))
    shapes = cv2.findContours(edges, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)[0]
    result, seen = [], []
    for shape in sorted(shapes, key=cv2.contourArea, reverse=True):
        area = cv2.contourArea(shape)
        if not 0.0008*gray.size < area < 0.96*gray.size:
            continue
        poly = cv2.approxPolyDP(shape, .025*cv2.arcLength(shape, True), True)
        if not 4 <= len(poly) <= 6 or not cv2.isContourConvex(poly):
            continue
        x,y,w,h = cv2.boundingRect(poly)
        if any(max(abs(x-a),abs(y-b),abs(w-c),abs(h-d)) < 6 for a,b,c,d in seen):
            continue
        seen.append((x,y,w,h))
        kind = "table" if not result and area > .12*gray.size else "box"
        box_index = sum(item["kind"] == "box" for item in result)
        result.append(photo_item(kind, (poly.reshape(-1,2)/scale).tolist(), box_index))
        if len(result) == 12:
            break
    for item in result:
        sample_box_colour(image,item)
    # Colour boundaries can survive shadows and low grayscale contrast.
    for mask in colour_masks(reduced).values():
        for contour in contours(mask):
            if len(result) >= 12:
                return result
            area = cv2.contourArea(contour)
            if not max(25, gray.size*.0003) <= area < gray.size*.12:
                continue
            (_, _), (length,width), _ = cv2.minAreaRect(contour)
            if min(length,width) < .45*max(length,width) or area < .80*length*width:
                continue
            poly = cv2.approxPolyDP(contour,.025*cv2.arcLength(contour,True),True)
            if not 4 <= len(poly) <= 6 or not cv2.isContourConvex(poly):
                continue
            bounds = cv2.boundingRect(contour)
            x,y,w,h = bounds
            # External contours also enclose holes (for example a coloured frame).
            if np.count_nonzero(mask[y:y+h,x:x+w]) < .65*area:
                continue
            if any(same_region(bounds,other) for other in seen):
                continue
            seen.append(bounds)
            index = sum(item["kind"]=="box" for item in result)
            item = photo_item("box",(poly.reshape(-1,2)/scale).tolist(),index)
            sample_box_colour(image, item)
            result.append(item)
    return result


def load_capture(path):
    path = Path(path)
    manifest = json.loads(path.read_bytes()) if path.suffix.lower()==".json" else None
    digest = hashlib.sha256()
    def member(name):
        entry = (path.parent / name).resolve()
        if not entry.is_relative_to(path.parent.resolve()):
            raise ValueError("采集文件必须位于清单所在目录内。")
        return entry
    photo = member(manifest["color"]) if manifest is not None else path
    digest.update(photo.read_bytes())
    with Image.open(photo) as src:
        image = (src if manifest is not None else ImageOps.exif_transpose(src)).convert("RGB")
    if manifest is None:
        return image, None, digest.hexdigest()
    if manifest.get("aligned_to") != "color":
        raise ValueError("采集清单需要 aligned_to=color，且深度图已对齐到矫正后的彩色图。")
    raw = member(manifest["depth"]).read_bytes()
    digest.update(raw)
    digest.update(path.read_bytes())
    depth = cv2.imdecode(np.frombuffer(raw,np.uint8), cv2.IMREAD_UNCHANGED)
    if depth is None or depth.shape != (image.height,image.width) or depth.dtype != np.uint16:
        raise ValueError("深度图应为与彩色图同尺寸的 16 位单通道 PNG。")
    intrinsics = manifest["intrinsics"]
    scale = float(manifest["depth_scale_mm"])
    camera_points(depth,intrinsics,scale)
    pose = manifest.get("base_from_camera")
    return image, (depth,intrinsics,scale,None if pose is None else validate_pose(pose)), digest.hexdigest()
