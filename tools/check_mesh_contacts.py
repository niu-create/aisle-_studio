"""Drop one cube through the space between two shelves and another onto a shelf."""

from pathlib import Path
import sys
import numpy as np
from aisle.sim import nexus_backend as nx

sys.path.insert(0, str(Path(__file__).resolve().parent / "aisle-validation"))
from nexus_box import add_scene_box


def main():
    scene = nx._new_scene(
        nx._ensure_nexus(),
        {"sim": {"dt": 0.005, "gravity": [0, 0, -9.81]}},
        1,
        [0.6] * 3,
    )

    def box(name, size, pos, fixed=True, **extras):
        return add_scene_box(
            scene,
            dict(
                name=name,
                size=size,
                position=pos,
                fixed=fixed,
                color=[0.4, 0.6, 0.8, 1.0],
                **extras,
            ),
            {},
        )

    box("floor", [3, 3, 0.1], [0, 0, -0.05])
    vs, ts = [], []
    for cx in [-0.5, 0.5]:
        b = len(vs)
        vs.extend(
            [
                [cx + dx, dy, dz]
                for dz in [-0.05, 0.05]
                for dy in [-0.4, 0.4]
                for dx in [-0.15, 0.15]
            ]
        )
        for a, c, d, e in [
            (0, 2, 3, 1),
            (4, 5, 7, 6),
            (0, 1, 5, 4),
            (1, 3, 7, 5),
            (3, 2, 6, 7),
            (2, 0, 4, 6),
        ]:
            ts.extend([[b + a, b + c, b + d], [b + a, b + d, b + e]])
    box(
        "shelves",
        [1.3, 0.8, 0.1],
        [0, 0, 0.45],
        mesh=dict(vertices=vs, triangles=ts, colors=[[60, 150, 190]] * len(ts)),
    )
    probes = [
        box(f"probe{i}", [0.08] * 3, [x, 0, 0.78], False)
        for i, x in enumerate([0.0, 0.5])
    ]
    # A movable authored mesh uses the convex hull and its declared mass.
    dynamic_mesh = dict(
        vertices=[
            [0.04 * x, 0.04 * y, 0.04 * z]
            for z in (-1, 1)
            for y in (-1, 1)
            for x in (-1, 1)
        ],
        triangles=ts[:12],
        colors=[[200, 55, 30]] * 12,
    )
    moving = box(
        "convex cargo",
        [0.08] * 3,
        [-0.5, 0, 0.78],
        False,
        mesh=dynamic_mesh,
        mass_kg=0.12,
    )
    camera = scene.add_camera((192, 128), 52, pos=[0, -2.2, 1.8], lookat=[0, 0, 0.25])
    scene.build()
    for _ in range(300):
        scene.step()
    heights = [float(p.get_pos()[2]) for p in probes]
    print("gap and shelf final heights (m)", heights, flush=True)
    moving_height = float(moving.get_pos()[2])
    rgb, depth, segmentation, _ = camera.render(rgb=True, depth=True, segmentation=True)
    assert np.asarray(rgb).std() > 8 and np.isfinite(np.asarray(depth)).any()
    assert len(np.unique(segmentation)) >= 4, np.unique(segmentation)
    print(
        "movable mesh height (m)",
        moving_height,
        "visible segmentation IDs",
        np.unique(segmentation).tolist(),
    )
    assert abs(moving_height - 0.54) < 0.012
    assert abs(heights[0] - 0.04) < 0.012 and abs(heights[1] - 0.54) < 0.012, heights


if __name__ == "__main__":
    main()
