"""Project scene proxies and compare independent survey marks in robot millimetres."""
import cv2
import numpy as np


def rectangle_map(pixels, reference):
    x, y, z, length, width = reference
    if not np.isfinite(reference).all() or min(length, width) <= 0:
        raise ValueError("参考矩形需要有限坐标和正的两条边长。")
    dst = np.asarray(pixels, np.float32)
    if (dst.shape != (4,2) or not np.isfinite(dst).all() or not cv2.isContourConvex(dst)
            or cv2.contourArea(dst) < 64):
        raise ValueError("请按顺序选取四个分开的凸矩形角点。")
    src = np.float32([[x,y],[x+length,y],[x+length,y+width],[x,y+width]])
    return cv2.getPerspectiveTransform(src, dst), z


def perspective(points, matrix):
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    q = np.column_stack([points, np.ones(len(points))]) @ matrix.T
    if np.any(np.abs(q[:,2]) < 1e-9):
        raise ValueError("点超出当前投影的有效范围。")
    return q[:,:2] / q[:,2,None]


def projected_edges(kind, values, capture=None, plane=None):
    length, width, height, x, y, z, yaw = values
    if min(length, width, height) <= 0 or not np.isfinite(values).all():
        return []
    r = np.radians(yaw)
    rot = np.array([[np.cos(r), -np.sin(r)], [np.sin(r),np.cos(r)]])
    xy = np.array([[-1,-1],[1,-1],[1,1],[-1,1]]) * [length/2,width/2] @ rot.T + [x,y]
    ring = [(i,(i+1)%4) for i in range(4)]
    if capture is not None and capture[3] is not None:
        _, (fx,fy,cx,cy), _, pose = capture
        corners = np.vstack([np.column_stack([xy,np.full(4,level)]) for level in (z,z+height)])
        camera = (corners - 1000*pose[:3,3]) @ pose[:3,:3]
        edges = ([(a+4,b+4) for a,b in ring] + [(i,i+4) for i in range(4)])
        if kind == "box":
            edges += ring
        def pixel(i):
            a,b,c = camera[i]
            return [fx*a/c+cx,fy*b/c+cy]
        return [(pixel(i), pixel(j)) for i,j in edges if min(camera[i,2],camera[j,2])>1.]
    if plane is not None:
        matrix, level = plane
        proxy_level = z+height if kind=="table" else z
        if abs(proxy_level-level) <= 1:
            pixels = perspective(xy, matrix)
            return [(pixels[i],pixels[j]) for i,j in ring]
    return []


def checkpoint(pixel, truth, capture, plane, reference_pixels):
    if any(np.linalg.norm(np.subtract(pixel, p)) < 6 for p in reference_pixels):
        raise ValueError("核对点与标定点重合，请另选独立实测点。")
    if capture is not None and capture[3] is not None:
        depth, (fx,fy,cx,cy), scale, pose = capture
        u,v = pixel
        raw = depth[v,u]
        if raw == 0:
            raise ValueError("该点没有有效深度，请选择有深度的可辨认标记。")
        z = float(raw)*scale
        observed = pose[:3,:3] @ [(u-cx)*z/fx,(v-cy)*z/fy,z] + 1000*pose[:3,3]
    elif plane is not None:
        observed = perspective([pixel], np.linalg.inv(plane[0]))[0]
    else:
        raise ValueError("请先进行平面或 RGB-D 标定。")
    truth = np.asarray(truth, dtype=float)
    if truth.shape != observed.shape or not np.isfinite(truth).all():
        raise ValueError("请输入与核对模式一致的实测坐标。")
    delta = observed - truth
    return dict(pixel=list(pixel), measured_mm=truth.tolist(), estimated_mm=observed.tolist(),
                error_mm=delta.tolist(), distance_error_mm=float(np.linalg.norm(delta)))
