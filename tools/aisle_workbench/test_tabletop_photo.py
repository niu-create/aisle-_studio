import unittest
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from PIL import Image


class TabletopPhotoTest(unittest.TestCase):
    def test_calibrated_view_finds_table_and_box_in_robot_frame(self):
        from tabletop_photo import measure
        depth = np.zeros((160, 200), dtype=np.uint16)
        depth[10:150, 10:190] = 600
        depth[65:85, 110:140] = 550
        pose = np.diag([1., -1., -1., 1.])
        pose[:3, 3] = [0.3, -0.1, 1.25]
        found = measure(depth, [300, 300, 100, 80], 1., pose)
        table, box = found
        self.assertEqual([table["kind"], box["kind"]], ["table", "box"])
        self.assertAlmostEqual(table["values"][2], 650., places=1)
        np.testing.assert_allclose(sorted(box["values"][:2]), [35., 53.2], atol=3)
        np.testing.assert_allclose(box["values"][2:6], [50, 345, -90, 650], atol=3)

    def test_rejects_reflected_pose(self):
        from tabletop_photo import validate_pose
        with self.assertRaises(ValueError):
            validate_pose(np.diag([-1., 1., 1., 1.]))

    def test_three_marks_register_camera_in_metres(self):
        from tabletop_photo import camera_points, pose_from_marks
        points = camera_points(np.full((160,200),600,np.uint16), [300,300,100,80],1.)
        pose = pose_from_marks(points,[(100,80),(150,80),(100,30)],[300,-100,650])
        np.testing.assert_allclose(pose[:3,3], [.3,-.1,1.25], atol=1e-6)
        np.testing.assert_allclose(pose[:3,:3],np.diag([1.,-1.,-1.]),atol=1e-6)
        with self.assertRaises(ValueError):
            pose_from_marks(points,[(100,80),(150,80),(100,130)],[300,-100,650])

    def test_rgb_photo_has_editable_default_position(self):
        from tabletop_photo import rgb_proposals, reviewed
        rgb = np.zeros((160,200,3),np.uint8)
        rgb[60:95,80:130]=255
        item = rgb_proposals(Image.fromarray(rgb))[0]
        self.assertEqual(item["kind"],"box")
        self.assertEqual(item["values"], [50,40,30,450,0,750,0])
        self.assertEqual(reviewed(item,item["values"])["sources"], ["default"]*7)
        result = reviewed(item,[50,40,30,120,30,650,10])
        self.assertEqual(result["sources"],["default"]*3 + ["manual"]*4)

    def test_default_table_supports_separate_box_positions(self):
        from tabletop_photo import rgb_proposals
        rgb = np.zeros((240,320,3), np.uint8)
        rgb[30:205,35:285] = 200
        rgb[80:101,90:111] = 40
        rgb[120:147,195:222] = 40
        table, first, second = rgb_proposals(Image.fromarray(rgb))
        self.assertEqual(table["values"], [1200,600,750,900,0,0,0])
        self.assertNotEqual(first["values"][3:5], second["values"][3:5])
        for box in [first, second]:
            self.assertEqual(box["values"][5], table["values"][2])
            self.assertEqual(box["sources"], ["default"]*7)

    def test_colour_recovers_equal_luminance_box(self):
        from tabletop_photo import rgb_proposals, reviewed
        rgb = np.full((220,320,3), 15, np.uint8)
        rgb[20:200,20:300] = 76
        rgb[80:104,120:144] = [254,0,0]
        table, box = rgb_proposals(Image.fromarray(rgb))
        self.assertEqual([table["kind"], box["kind"]], ["table","box"])
        self.assertEqual(reviewed(box,box["values"])["appearance"], "red")

    def test_colour_and_edges_produce_one_candidate(self):
        from tabletop_photo import rgb_proposals
        rgb = np.full((240,360,3), [0,0,85], np.uint8)
        rgb[20:220,20:340] = 225
        rgb[90:120,110:140] = [215,20,25]
        rgb[90:120,210:240] = [20,45,210]
        items = rgb_proposals(Image.fromarray(rgb))
        self.assertEqual([item["kind"] for item in items], ["table","box","box"])
        self.assertEqual(sorted(i["appearance"] for i in items[1:]), ["blue","red"])

    def test_samples_visible_box_colour_including_nonprimary_and_gray(self):
        from tabletop_photo import rgb_proposals, reviewed
        for rgb in ([155,40,205], [230,155,42], [130,130,130], [163,23,28]):
            image = np.full((180,260,3),235,np.uint8)
            image[65:103,120:158] = rgb
            box, = rgb_proposals(Image.fromarray(image))
            self.assertEqual(reviewed(box,box["values"])["srgb"],rgb)

    def test_load_rejects_8bit_depth(self):
        from tabletop_photo import load_capture
        with TemporaryDirectory() as tmp:
            p=Path(tmp)
            Image.new("RGB",(200,160)).save(p/"color.png")
            Image.new("L",(200,160)).save(p/"depth.png")
            manifest=p/"capture.json"
            manifest.write_text(json.dumps(dict(color="color.png", depth="depth.png",aligned_to="color",
                                                 intrinsics=[300,300,100,80],depth_scale_mm=1)))
            with self.assertRaisesRegex(ValueError,"16 位"):
                load_capture(manifest)

    def test_size_override_keeps_other_sources(self):
        from tabletop_photo import reviewed
        item = dict(kind="box", values=[52, 40, 30, 200, 40, 650, 0],
                    sources=["depth"] * 7)
        result = reviewed(item, [50, 40, 30, 200, 40, 650, 0])
        self.assertEqual(result["sources"], ["manual"] + ["depth"] * 6)
        self.assertEqual(item["values"][0], 52)
