"""A survey ruler calibrates one axis only when explicitly tied to the source pixels."""

from copy import deepcopy
import unittest
import numpy as np

from asset_suggestions import planar_scale


class PlanarScaleTests(unittest.TestCase):
    def setUp(self):
        ends = [[10, 20], [70, 100]]
        self.sheet = dict(
            marks=dict(rulers=[[], ends, []]),
            flat_reference=dict(axis=1, length_m=0.20, endpoints=deepcopy(ends)),
        )

    def test_independent_scale_follows_reference_direction(self):
        axis, direction, m_per_px = planar_scale(self.sheet, (200, 200))
        self.assertEqual(axis, "depth")
        np.testing.assert_allclose(direction, [0.6, 0.8])
        self.assertAlmostEqual(m_per_px, 0.002)
        del self.sheet["flat_reference"]
        self.assertIsNone(planar_scale(self.sheet, (200, 200)))

    def test_stale_degenerate_or_invalid_reference_fails(self):
        for key, value in [
            ("axis", True),
            ("axis", 3),
            ("length_m", 0),
            ("length_m", float("inf")),
            ("endpoints", [[10, 20], [70, 99]]),
        ]:
            sheet = deepcopy(self.sheet)
            sheet["flat_reference"][key] = value
            with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                planar_scale(sheet, (200, 200))
        for ends in [[[0, 0], [0, 0]], [[0, 0], [0, 1]], [[0, 0], [200, 20]]]:
            self.sheet["marks"]["rulers"][1] = self.sheet["flat_reference"][
                "endpoints"
            ] = ends
            with self.subTest(ends=ends), self.assertRaises(ValueError):
                planar_scale(self.sheet, (200, 200))

class CompoundSuggestionTests(unittest.TestCase):
    def test_photo_proposal_carries_editable_parts_into_the_review(self):
        import json
        import tempfile
        from pathlib import Path
        from unittest.mock import patch
        from PIL import Image, ImageDraw
        from asset_suggestions import suggest
        from worker import digest

        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            image = Image.new("RGB", (100, 80), "white")
            ImageDraw.Draw(image).ellipse((20, 20, 60, 60), outline="purple", width=8)
            image.save(folder / "original.png")
            photo = dict(id="photo", format="png", width=100, height=80, sha256=digest(folder / "original.png"))
            (folder / "photo.json").write_text(json.dumps(photo))
            sheet = dict(photo="photo", description="Purple washer", marks={"outline": [[18,18],[62,18],[62,62],[18,62]]})
            part = dict(kind="ring", center_mm=[0,0,4], size_mm=[40,40,8],
                        rotation_deg=[0,0,0], srgb=[128,0,128], hole_ratio=0.60)

            def answer(provider, prompt, schema, work, survey_input):
                self.assertIn("compound", schema["properties"]["shape"]["enum"])
                self.assertIn("parts", schema["required"])
                self.assertEqual(survey_input["images"][0]["sha256"], digest(work / "survey.png"))
                (work / "controller-request.json").write_text("{}")
                return dict(supported=True, region="operator-outline", name="Washer", shape="compound",
                            reason="Approximate dimensions", parts=[part]), "test-provider"

            with patch("asset_suggestions.request_controller", side_effect=answer):
                proposal = suggest(folder, sheet, "codex", folder)
            self.assertEqual(proposal["parts"], [part])
            self.assertIn(dict(field="shape", value="compound"), proposal["fields"])
