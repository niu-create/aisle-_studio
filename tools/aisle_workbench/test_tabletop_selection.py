"""Exercise the actual photo-review controls for single and batch insertion."""
import tkinter as tk
import unittest

from PIL import Image
from tabletop_photo import photo_item
from tabletop_review import Review


class PhotoSelectionTest(unittest.TestCase):
    def setUp(self):
        self.root = tk.Tk()
        self.root.withdraw()
        self.ui = Review(self.root)
        self.ui.image = Image.new("RGB",(64,64),"purple")
        self.ui.digest = "a" * 64
        self.ui.plane, self.ui.checks = None, []
        outline = [[2,2],[20,2],[20,20],[2,20]]
        self.ui.set_items([photo_item(kind,outline) for kind in ("table","box")])

    def tearDown(self):
        try:
            self.root.destroy()
        except tk.TclError:
            pass

    def test_only_checkbox_for_box(self):
        self.assertTrue(self.ui.apply_button.instate(["disabled"]))
        self.ui.choice_buttons[1].invoke()
        self.ui.apply_button.invoke()
        self.assertEqual([item["kind"] for item in self.ui.result],["box"])

    def test_all_none_and_individual_removal(self):
        self.ui.select_all(True)
        self.ui.select_all(False)
        self.assertTrue(self.ui.apply_button.instate(["disabled"]))
        self.ui.select_all(True)
        self.ui.choice_buttons[0].invoke()
        self.ui.choice_buttons[0].invoke()
        self.ui.apply_button.invoke()
        self.assertEqual([item["kind"] for item in self.ui.result],["table","box"])
