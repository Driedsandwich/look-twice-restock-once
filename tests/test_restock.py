import contextlib
import io
import json
import pathlib
import shutil
import tempfile
import unittest

import restock
import stops

EXAMPLE = pathlib.Path(__file__).resolve().parent.parent / "examples/three-doubts"


def call(folder):
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        code = restock.main([str(folder)])
    return code, json.loads(out.getvalue())


class RestockTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.folder = pathlib.Path(temporary.name) / "case"
        shutil.copytree(EXAMPLE, self.folder)

    def edit(self, name, change):
        path = self.folder / f"{name}.json"
        data = json.loads(path.read_text())
        change(data)
        path.write_text(json.dumps(data))

    def test_three_doubts_end_three_ways(self):
        code, result = call(self.folder)
        self.assertEqual(code, 3)
        self.assertEqual(result["camera_only_alerts"], ["A1", "A2", "A3"])
        self.assertEqual(result["false_alarms_avoided"], ["A2"])
        self.assertEqual(result["restock"], [{"slot": "A3", "sku": "green-box"}])
        self.assertEqual(result["unknown"], ["A1"])

    def test_second_shelf_is_settled_by_one_robot_photo(self):
        code, result = call(EXAMPLE.parent / "second-shelf")
        self.assertEqual(code, 0)
        self.assertEqual(result["camera_only_alerts"], ["L2", "L3", "M2", "M3", "T1"])
        self.assertEqual(result["false_alarms_avoided"], ["L2", "L3", "M2"])
        self.assertEqual([ticket["slot"] for ticket in result["restock"]], ["M3", "T1"])
        self.assertEqual(result["evidence"]["T1"], "camera")
        self.assertEqual([visit["viewpoint"] for visit in result["visits"]], ["right"])

    def test_the_ticket_uses_the_stock_list(self):
        self.edit("stock", lambda stock: stock.update(A3="oat milk"))
        self.assertEqual(call(self.folder)[1]["restock"], [{"slot": "A3", "sku": "oat milk"}])

    def test_without_robot_photos_nothing_is_guessed(self):
        self.edit("photos", lambda photos: [photos.pop(name) for name in list(photos) if name != "camera"])
        code, result = call(self.folder)
        self.assertEqual((code, result["restock"], result["unknown"]), (3, [], ["A1", "A2", "A3"]))
        self.assertFalse(any(visit["arrived"] for visit in result["visits"]))

    def test_all_read_exits_zero(self):
        for name in ("shelf", "stock"):
            self.edit(name, lambda data: data["slots"].pop(0) if "slots" in data else data.pop("A1"))
        self.assertEqual(call(self.folder)[0], 0)

    def test_stock_list_that_does_not_match_is_refused(self):
        self.edit("stock", lambda stock: stock.update(Z9="ghost"))
        code, result = call(self.folder)
        self.assertEqual(code, 2)
        self.assertIn("Z9", result["error"])

    def test_missing_files_are_reported_as_json(self):
        for name in ("photos.json", "camera.png", "colours.json", "mid.png"):
            with self.subTest(name=name):
                (self.folder / name).rename(self.folder / "away")
                code, result = call(self.folder)
                (self.folder / "away").rename(self.folder / name)
                self.assertEqual((code, list(result)), (2, ["error"]))
                self.assertIn(name, result["error"])

    def test_broken_files_are_reported_as_json(self):
        def swap(ref):
            ref["empty"] = ref["product"]
        cases = {
            "same colour": ("colours", lambda c: swap(c["camera"]["A4"]), "A4"),
            "three numbers": ("colours", lambda c: c["views"]["mid"]["A2"]["empty"].pop(), "A2"),
            "no camera colours": ("colours", lambda c: c.pop("camera"), "colours"),
            "photo is a list": ("photos", lambda p: p["camera"].update(file=[]), ""),
            "photo elsewhere": ("photos", lambda p: p["camera"].update(file="../case/camera.png"), "same folder"),
            "no lens angle": ("photos", lambda p: p["camera"]["view"].update(vfov=0), "vfov"),
            "no camera aim": ("shelf", lambda s: s["camera"].pop("yaw"), "yaw"),
            "camera twice": ("shelf", lambda s: s["viewpoints"][0].update(id="Camera"), "Viewpoint ids"),
            "id is a path": ("shelf", lambda s: s["viewpoints"][0].update(id="../left"), "Viewpoint ids"),
            "same file twice": ("shelf", lambda s: s["viewpoints"][0].update(id="MID"), "Viewpoint ids"),
        }
        for title, (name, change, message) in cases.items():
            with self.subTest(title):
                path = self.folder / f"{name}.json"
                good = path.read_text()
                self.edit(name, change)
                code, result = call(self.folder)
                path.write_text(good)
                self.assertEqual((code, list(result)), (2, ["error"]))
                self.assertIn(message, result["error"])
        self.assertEqual(call(self.folder)[0], 3)

    def test_a_link_to_a_photo_elsewhere_is_refused(self):
        photo = self.folder / "camera.png"
        photo.rename(self.folder.parent / "camera.png")
        photo.symlink_to(self.folder.parent / "camera.png")
        self.assertEqual(call(self.folder)[0], 2)

    def test_wrong_shapes_are_refused(self):
        for shelf, stock in (([], {}), ({}, {}), ({"slots": [1]}, {}), ({"slots": []}, [])):
            with self.subTest(shelf=shelf), self.assertRaises(stops.SceneError):
                restock.with_stock(shelf, stock)


if __name__ == "__main__":
    unittest.main()
