import unittest
import tempfile
from pathlib import Path
import json
import numpy as np
from workcell_camera import profile, restore, save_json


class CameraRegistrationTest(unittest.TestCase):
    def test_profile_roundtrip_and_moved_camera(self):
        key = dict(serial="A", size=[640,480], intrinsics=[600,600,320,240])
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/"工位.json"
            save_json(path, profile(key,np.eye(4),"capture",[(10,20)]))
            data = json.loads(path.read_bytes())
        np.testing.assert_equal(restore(data,key,None), np.eye(4))
        for override in (dict(serial="B"), dict(size=[320,240]), dict(intrinsics=[590,600,320,240])):
            with self.assertRaises(ValueError):
                restore(data,dict(key,**override),None)
        moved = np.eye(4)
        moved[0,3] = .03
        with self.assertRaises(ValueError):
            restore(data,key,moved)
