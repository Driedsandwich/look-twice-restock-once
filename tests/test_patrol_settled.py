"""Tests for the details settled after the first end-to-end runs."""

import math
import unittest
from unittest import mock

import patrol


def make_scene():
    slots = [{"id": name, "sku": "tea", "pos": [3, y, 0.4], "size": [0.4, 0.3], "facing": math.pi}
             for name, y in (("a", 1), ("b", 0), ("c", -1))]
    viewpoints = [{"id": name, "x": 2, "y": y, "yaw": 0} for name, y in (("far", -1), ("mid", 0), ("near", 1))]
    return {"slots": slots, "occluders": [], "viewpoints": viewpoints, "camera": {"pos": [0, 0, 2]},
            "robot": {"eye_height": 0.4, "hfov": 3, "max_range": 9, "start": [2, 5]}}


class World:
    def __init__(self, missed=()):
        self.missed = missed

    def camera_photo(self):
        return "photo", "camera"

    def visit(self, viewpoint):
        return None if viewpoint["id"] in self.missed else ("photo", viewpoint["id"])


class SettledTest(unittest.TestCase):
    def patrol(self, world, views):
        """Run with every photo unreadable; return the result, planning starts and read options."""
        starts, options = [], []

        def plan(scene, _):
            starts.append(scene["robot"]["start"])
            return {"stops": [{"viewpoint": v["id"]} for v in scene["viewpoints"][:1]]}

        def read(_, view, slots, refs, **kwargs):
            options.append((view, refs, kwargs))
            return {}

        with mock.patch("patrol.stops.plan", plan), mock.patch("patrol.look.read", read):
            return patrol.run(make_scene(), {"camera": {}, "views": views}, world), starts, options

    def test_unit_only_the_fixed_camera_is_read_without_slack(self):
        _, _, options = self.patrol(World(), {})
        self.assertEqual([(view, kwargs) for view, _, kwargs in options],
                         [("camera", {"wobble": 0}), ("far", {}), ("mid", {}), ("near", {})])

    def test_unit_planning_starts_from_the_last_place_the_robot_reached(self):
        _, starts, _ = self.patrol(World(missed={"mid"}), {})
        self.assertEqual(starts, [[2, 5], [2, -1], [2, -1], [2, 1]])

    def test_unit_viewpoint_without_references_settles_nothing(self):
        result, _, options = self.patrol(World(), {"mid": {"b": "colours"}})
        self.assertEqual([refs for _, refs, _ in options], [{}, {}, {"b": "colours"}, {}])
        self.assertEqual(result["unknown"], ["a", "b", "c"])


if __name__ == "__main__":
    unittest.main()
