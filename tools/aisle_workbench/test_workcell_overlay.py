import unittest
import numpy as np
from workcell_overlay import checkpoint, projected_edges, rectangle_map


class OverlayTest(unittest.TestCase):
    def test_rgb_planar_overlay_and_independent_measurement(self):
        marks = [(10,10),(110,10),(110,110),(10,110)]
        plane = rectangle_map(marks,[0,0,750,200,200])
        edges = projected_edges("box",[20,20,40,100,100,750,0],plane=plane)
        np.testing.assert_allclose(edges[0],[[55,55],[65,55]])
        self.assertEqual(projected_edges("box",[20,20,40,100,100,700,0],plane=plane),[])
        result = checkpoint((60,60),[97,104],None,plane,marks)
        np.testing.assert_allclose(result["error_mm"],[3,-4])
        with self.assertRaises(ValueError):
            checkpoint((11,10),[0,0],None,plane,marks)

    def test_depth_check_and_projection_in_millimetres(self):
        pose = np.eye(4)
        pose[0,3] = .3
        capture = (np.full((50,50),1000,np.uint16),[500,500,25,25],1,pose)
        check = checkpoint((30,25),[309,1,996],capture,None,[])
        np.testing.assert_allclose(check["error_mm"],[1,-1,4])
        edges = projected_edges("box",[20,20,20,300,0,1000,90],capture)
        self.assertEqual(len(edges),12)
        capture[0][25,30]=0
        with self.assertRaises(ValueError):
            checkpoint((30,25),[0,0,0],capture,None,[])
