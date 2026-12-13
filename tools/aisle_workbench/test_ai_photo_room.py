import unittest

from ai_photo_scene import entries


ORIGIN = {"photo": "a" * 64}
COLOUR = [180, 160, 140]


def wall(side, start, end):
    return dict(side=side, span=[start, end], srgb=COLOUR)


def room(walls, floor=True):
    return dict(size_mm=[4000, 3000, 2600], walls=walls, floor_visible=floor, floor_srgb=COLOUR)


def obj(kind, x, y, size, yaw=0, support=-1):
    return dict(name=kind, kind=kind, size_mm=size, xy_mm=[x, y], bottom_mm=0,
                yaw_deg=yaw, table_index=support, parts=[], srgb=COLOUR, fixed=False)


class RoomPhotoTests(unittest.TestCase):
    def test_corner_preserves_door_and_excludes_unseen_walls(self):
        walls = [wall("far", 0, 1), wall("right", 0, .3), wall("right", .55, 1)]
        floor, back, first, second = entries([], ORIGIN, room(walls))["items"]
        self.assertEqual(floor["values"][2] + floor["values"][5], 0)
        self.assertEqual([p["kind"] for p in (back, first, second)], ["wall"] * 3)
        a, b = first["values"], second["values"]
        self.assertAlmostEqual((b[3]-b[0]/2)-(a[3]+a[0]/2), 1000)
        self.assertEqual(b[3]+b[0]/2, back["values"][3]-back["values"][0]/2)

    def test_empty_room_and_hidden_floor(self):
        result = entries([], ORIGIN, room([wall("left", 0, 1)], floor=False))
        self.assertEqual([o["kind"] for o in result["items"]], ["wall"])
        self.assertEqual(result["room_size_mm"], [4000, 3000, 2600])

    def test_close_up_has_no_architecture(self):
        result = entries([obj("box", 600, 0, [40, 20, 30])], ORIGIN)
        self.assertIsNone(result["room_size_mm"])
        self.assertEqual([o["kind"] for o in result["items"]], ["box"])

    def test_bounds_correction_preserves_supported_object(self):
        objects = [obj("table", 2000, 0, [1000, 800, 750], yaw=90),
                   obj("box", 100, 0, [100, 100, 100], support=0)]
        result = entries(objects, ORIGIN, room([wall("far", 0, 1)]))
        table, box = result["items"][-2:]
        self.assertAlmostEqual(table["values"][3], 1560)
        self.assertAlmostEqual(box["values"][3], 1560)
        self.assertAlmostEqual(box["values"][4], 100)
        self.assertEqual(box["values"][5], 750)

    def test_duplicate_segment_is_rejected(self):
        with self.assertRaises(ValueError):
            entries([], ORIGIN, room([wall("far", 0, .7), wall("far", .5, 1)]))


if __name__ == "__main__":
    unittest.main()
