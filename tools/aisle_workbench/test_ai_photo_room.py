import unittest

from ai_photo_scene import entries


ORIGIN = {"photo": "a" * 64}
COLOUR = [180, 160, 140]


def wall(side, start, end):
    return dict(side=side, span=[start, end], srgb=COLOUR)


def room(walls, floor=True, openings=()):
    return dict(size_mm=[4000, 3000, 2600], walls=walls, openings=openings, floor_visible=floor, floor_srgb=COLOUR)


def obj(kind, x, y, size, yaw=0, support=-1):
    return dict(name=kind, kind=kind, size_mm=size, xy_mm=[x, y], bottom_mm=0,
                yaw_deg=yaw, table_index=support, parts=[], srgb=COLOUR, fixed=False)


class RoomPhotoTests(unittest.TestCase):
    def test_entrance_in_photo_keeps_its_left_opening_and_no_second_door(self):
        photo = room([wall("near", 0, 1)], openings=[dict(side="near", span=[2/3, 1])])
        items = entries([], ORIGIN, photo)["items"]
        front, = [item for item in items if item["kind"] == "wall"]
        self.assertAlmostEqual(front["values"][1], 2000)
        self.assertAlmostEqual(front["values"][4], -500)
        self.assertFalse(any(i["kind"] == "inferred_door" for i in items))

    def test_corner_preserves_observed_door_and_completes_other_sides(self):
        walls = [wall("far", 0, 1), wall("right", 0, .3), wall("right", .55, 1)]
        items = entries([], ORIGIN, room(walls, openings=[dict(side="right",span=[.3,.55])]))["items"]
        floor, back, first, second = [i for i in items if i["kind"] in ("floor","wall")]
        inferred = [i for i in items if i["kind"].startswith("inferred_")]
        self.assertTrue(all("右侧" not in i["name"] for i in inferred))
        door, = [i for i in inferred if i["kind"] == "inferred_door"]
        for actual, expected in zip(door["values"][:3], [40, 900, 2050]):
            self.assertAlmostEqual(actual,expected)
        self.assertTrue(any("左侧" in i["name"] for i in inferred))
        lintel, = [i for i in inferred if "门楣" in i["name"]]
        self.assertEqual(lintel["values"][5], door["values"][2])
        self.assertEqual(lintel["values"][1], door["values"][1])
        self.assertEqual(floor["values"][2] + floor["values"][5], 0)
        self.assertEqual([p["kind"] for p in (back, first, second)], ["wall"] * 3)
        a, b = first["values"], second["values"]
        self.assertAlmostEqual((b[3]-b[0]/2)-(a[3]+a[0]/2), 1000)
        self.assertEqual(b[3]+b[0]/2, back["values"][3]-back["values"][0]/2)

    def test_empty_room_and_hidden_floor(self):
        result = entries([], ORIGIN, room([wall("left", 0, 1)], floor=False))
        self.assertNotIn("floor", [o["kind"] for o in result["items"]])
        self.assertEqual(sum(o["kind"]=="wall" for o in result["items"]), 1)
        self.assertEqual(result["room_size_mm"], [4000, 3000, 2600])

    def test_complete_room_does_not_get_an_extra_door(self):
        walls = [wall(side,0,1) for side in ("near","far","left","right")]
        items = entries([], ORIGIN, room(walls))["items"]
        self.assertEqual([o["kind"] for o in items], ["floor"]+["wall"]*4)

    def test_known_opening_overrides_overlapping_wall(self):
        walls = [wall("far", 0, 1)]
        result = entries([], ORIGIN, room(walls, openings=[dict(side="far",span=[.4,.6])]))
        far = [o for o in result["items"] if o["name"]=="远侧墙"]
        self.assertEqual(len(far),2)
        self.assertAlmostEqual(sum(o["values"][1] for o in far),2400)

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
