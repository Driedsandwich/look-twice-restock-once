"""Tests for scheduling visits and reporting only photographed shelf evidence."""

from copy import deepcopy
import json
import math
import random
import unittest

import patrol

import look
import stops
from test_look import BLUE, GREEN, RED, draw, references, slot, solid, view


def viewpoint(identifier, x=0, y=0, yaw=0):
    return dict(id=identifier, x=x, y=y, yaw=yaw)


def scene_with(slots, viewpoints=(), hfov=1.30):
    return {
        "slots": list(slots),
        "viewpoints": list(viewpoints),
        "occluders": [],
        "camera": {"pos": [0, 0, 1.3]},
        "robot": {"start": [0, 0], "eye_height": 1.3, "max_range": 5, "hfov": hfov},
    }


class ScriptWorld:
    """Return scripted photos, recording every request to the world."""

    def __init__(self, camera, visits=None):
        self.camera = camera
        self.photos = {} if visits is None else visits
        self.calls = []

    def camera_photo(self):
        self.calls.append("camera")
        if isinstance(self.camera, Exception):
            raise self.camera
        return self.camera

    def visit(self, stop):
        identifier = stop["id"]
        self.calls.append(identifier)
        result = self.photos[identifier]
        if isinstance(result, Exception):
            raise result
        return result


def visit_record(identifier, arrived, *settled):
    return {"viewpoint": identifier, "arrived": arrived, "settled": list(settled)}


def coded_references(labels):
    """Encode per-slot readings for an in-frame photo of solid red."""
    refs = {}
    for identifier, label in labels.items():
        if label == "product":
            refs.update(references([slot(identifier)]))
        elif label == "empty":
            refs.update(references([slot(identifier)], GREEN, RED))
        elif label == "blocked":
            refs.update(references([slot(identifier)], BLUE, GREEN))
    return refs


CASE_SLOTS = ("a", "b", "c")
# Every stop is at the same position, so distances are tied on every replan.
CASE_COVERAGE = {
    "b-retry": {"b"}, "a-retry": {"a"}, "b-first": {"b"}, "a-first": {"a"},
    "c-only": {"c"}, "sees-none": set(),
}


def random_case(rng, photo):
    shelves = [slot(identifier, pos=(3, y, 1.3))
               for identifier, y in zip(CASE_SLOTS, (-1, 0, 1))]
    aims = {s["id"]: math.atan2(s["pos"][1], s["pos"][0]) for s in shelves}
    stops = [viewpoint(identifier, yaw=aims[next(iter(coverage))] if coverage else math.pi)
             for identifier, coverage in CASE_COVERAGE.items()]
    scene = scene_with(shelves, stops, hfov=0.24)
    labels = ("product", "empty", "blocked", "missing")
    camera_codes = {identifier: rng.choice(labels) for identifier in CASE_SLOTS}
    stop_codes = {stop["id"]: (None if rng.random() < 0.22 else {
        identifier: rng.choice(labels) for identifier in CASE_SLOTS
    }) for stop in stops}
    refs = {"camera": coded_references(camera_codes),
            "views": {identifier: coded_references(codes or {})
                      for identifier, codes in stop_codes.items()}}
    photos = {identifier: None if codes is None else photo
              for identifier, codes in stop_codes.items()}
    return scene, refs, photos, camera_codes, stop_codes, rng.randrange(7)


def reference_report(scene, camera_codes, stop_codes, budget):
    """Apply patrol rules to cases with known readings, fixed coverage and equal distances."""
    statuses = {}
    evidence = {}
    to_do = set()
    visits = []
    for identifier, label in camera_codes.items():
        if label in ("product", "empty"):
            statuses[identifier] = {"product": "present", "empty": "empty"}[label]
            evidence[identifier] = "camera"
        else:
            to_do.add(identifier)
    alerts = sorted(identifier for identifier, label in camera_codes.items()
                    if label != "product")

    untried = set(stop_codes)
    for _ in range(budget):
        choices = [(len(to_do & CASE_COVERAGE[name]), name) for name in untried]
        choices = [(-count, name) for count, name in choices if count]
        if not choices:
            break
        _, name = min(choices)
        untried.remove(name)
        readings = stop_codes[name]
        settled = []
        if readings is not None:
            for identifier in sorted(to_do):
                label = readings[identifier]
                if label in ("product", "empty"):
                    statuses[identifier] = {"product": "hidden", "empty": "empty"}[label]
                    evidence[identifier] = name
                    settled.append(identifier)
            to_do.difference_update(settled)
        visits.append(visit_record(name, readings is not None, *settled))

    for identifier in to_do:
        statuses[identifier] = "unknown"
        evidence[identifier] = None
    skus = {s["id"]: s["sku"] for s in scene["slots"]}
    return {
        "slots": statuses,
        "evidence": evidence,
        "restock": [{"slot": identifier, "sku": skus[identifier]}
                    for identifier in sorted(statuses) if statuses[identifier] == "empty"],
        "false_alarms_avoided": sorted(identifier for identifier in statuses
                                       if statuses[identifier] == "hidden"),
        "unknown": sorted(to_do),
        "visits": visits,
        "camera_only_alerts": alerts,
    }


class PatrolTest(unittest.TestCase):
    def test_e2e_unmapped_clutter_in_camera_photo_drives_visits_and_report(self):
        shelves = [
            slot("z-empty", pos=(3, -0.94, 1.3), size=(0.66, 0.56)),
            slot("x-unreachable", pos=(-10, 0, 1.3)),
            slot("c-hidden", pos=(3, 1.67, 1.3), size=(0.66, 0.56)),
            slot("present", pos=(3, -1.85, 1.3), size=(0.66, 0.56)),
            slot("y-unreachable", pos=(-12, 0, 1.3)),
            slot("b-hidden", pos=(3, 0, 1.3), size=(0.66, 0.56)),
            slot("a-empty", pos=(3, 0.83, 1.3), size=(0.66, 0.56)),
        ]
        scene = scene_with(shelves, [viewpoint("wrong-way", yaw=math.pi),
                                     viewpoint("side", x=0.75, y=1.8, yaw=-0.36)])
        camera = view(yaw=-0.025, pitch=0.035, roll=0.025)
        actual = view(pos=(0.75, 1.8, 1.3), yaw=-0.39, pitch=-0.01, roll=0.02)
        reported = view(pos=(0.768, 1.78, 1.31), yaw=-0.401, pitch=-0.025, roll=0.01)

        full_faces = [(shelf, RED) for shelf in shelves]
        empty_faces = [(shelf, GREEN) for shelf in shelves]
        stock = [(shelf, GREEN if shelf["id"].endswith("-empty") else RED)
                 for shelf in shelves]
        # These cardboard boxes are only in the rendered photos.
        clutter = [
            ((0.90, -0.14, 1.14), (1.10, 0.14, 1.46), BLUE),
            ((0.90, 0.38, 1.14), (1.10, 0.76, 1.46), BLUE),
        ]
        self.assertEqual(scene["occluders"], [])
        camera_refs = look.learn(draw(camera, full_faces), draw(camera, empty_faces), camera,
                                 [s for s in shelves if s["id"] != "a-empty"])
        side_refs = look.learn(draw(actual, full_faces), draw(actual, empty_faces), actual,
                               shelves)
        refs = {"camera": camera_refs, "views": {"side": side_refs}}
        camera_photo = draw(camera, stock, clutter)
        side_photo = draw(actual, stock, clutter)
        world = ScriptWorld((camera_photo, camera), {"side": (side_photo, reported)})

        result = patrol.run(scene, refs, world)
        self.assertEqual(world.calls, ["camera", "side"])
        self.assertEqual(result, {
            "slots": {
                "a-empty": "empty", "b-hidden": "hidden", "c-hidden": "hidden",
                "present": "present", "x-unreachable": "unknown",
                "y-unreachable": "unknown", "z-empty": "empty",
            },
            "evidence": {
                "a-empty": "side", "b-hidden": "side", "c-hidden": "side",
                "present": "camera", "x-unreachable": None, "y-unreachable": None,
                "z-empty": "camera",
            },
            "restock": [{"slot": "a-empty", "sku": "sku-a-empty"},
                        {"slot": "z-empty", "sku": "sku-z-empty"}],
            "false_alarms_avoided": ["b-hidden", "c-hidden"],
            "unknown": ["x-unreachable", "y-unreachable"],
            "visits": [visit_record("side", True, "a-empty", "b-hidden", "c-hidden")],
            "camera_only_alerts": [
                "a-empty", "b-hidden", "c-hidden", "x-unreachable", "y-unreachable", "z-empty",
            ],
        })
        self.assertEqual(json.loads(json.dumps(result)), result)

    def test_e2e_first_photo_settles_an_off_plan_slot_and_cancels_second_stop(self):
        a = slot("a", pos=(3, 0, 1.3))
        b = slot("b", pos=(3, 0.85, 1.3))
        scene = scene_with([b, a], [viewpoint("second", y=0.85), viewpoint("first")],
                           hfov=0.28)
        self.assertEqual(stops.plan(scene, ["a", "b"])["stops"],
                         [{"viewpoint": "first", "slots": ["a"]},
                          {"viewpoint": "second", "slots": ["b"]}])
        camera = view()
        robot = view(pos=(0.02, 0.04, 1.3), yaw=0.11, pitch=-0.015, roll=0.03)
        world = ScriptWorld((draw(camera, [(a, RED), (b, GREEN)]), camera),
                            {"first": (draw(robot, [(a, RED), (b, GREEN)]), robot)})
        refs = {"camera": {}, "views": {"first": references([a, b])}}
        result = patrol.run(scene, refs, world)
        self.assertEqual(world.calls, ["camera", "first"])
        self.assertEqual(result["slots"], {"a": "hidden", "b": "empty"})
        self.assertEqual(result["evidence"], {"a": "first", "b": "first"})
        self.assertEqual(result["visits"], [visit_record("first", True, "a", "b")])
        self.assertEqual(result["unknown"], [])

    def test_e2e_camera_photo_wins_over_a_stale_clutter_location_in_scene(self):
        shelf = slot()
        scene = scene_with([shelf], [viewpoint("backup", y=1.3, yaw=-0.56)])
        old_low, old_high = (0.9, -0.23, 1.08), (1.1, 0.23, 1.52)
        scene["occluders"] = [
            {"id": "movable-box", "min": list(old_low), "max": list(old_high)},
        ]
        camera = view()
        self.assertFalse(stops.line_clear(camera["pos"], shelf["pos"], scene["occluders"]))
        moved_low, moved_high = (0.9, 0.70, 1.08), (1.1, 1.16, 1.52)
        image = draw(camera, [(shelf, RED)], [(moved_low, moved_high, BLUE)])
        world = ScriptWorld((image, camera))
        result = patrol.run(scene, {"camera": references([shelf]), "views": {}}, world)
        self.assertEqual(world.calls, ["camera"])
        self.assertEqual(result["slots"], {"target": "present"})
        self.assertEqual(result["evidence"], {"target": "camera"})
        self.assertEqual(result["camera_only_alerts"], [])

    def test_unit_run_validates_scene_before_world_calls_and_stop_budget(self):
        scene = scene_with([slot()], [viewpoint("v")])
        invalid_scenes = [None, {}, scene_with([]), scene_with([slot(), slot()])]
        invalid_fields = {
            "size": (None, [], [1], [1, 1, 1], [0, 1], [1, -1], [math.inf, 1], [1, "1"]),
            "facing": (None, "east", [], math.nan, math.inf),
            "pos": (None, [1, 2], [1, 2, math.inf]),
            "sku": (None, 1),
        }
        for field, values in invalid_fields.items():
            for value in values:
                broken = deepcopy(scene)
                broken["slots"][0][field] = value
                invalid_scenes.append(broken)
        for field in ("size", "facing"):
            broken = deepcopy(scene)
            del broken["slots"][0][field]
            invalid_scenes.append(broken)
        for field, key, value in (
            ("camera", "pos", [0, 0]), ("robot", "max_range", 0),
            ("robot", "hfov", math.tau), ("robot", "start", [0]),
        ):
            broken = deepcopy(scene)
            broken[field][key] = value
            invalid_scenes.append(broken)
        broken = deepcopy(scene)
        broken["viewpoints"][0]["yaw"] = "straight"
        invalid_scenes.append(broken)
        broken = deepcopy(scene)
        broken["occluders"] = [{"id": "bad-box", "min": [1, 0, 0], "max": [0, 1, 1]}]
        invalid_scenes.append(broken)
        refs = {"camera": {}, "views": {}}
        for invalid in invalid_scenes:
            with self.subTest(scene=invalid):
                with self.assertRaises(stops.SceneError):
                    patrol.validate(invalid)
                world = ScriptWorld(AssertionError("Invalid scene reached the camera"))
                with self.assertRaises(stops.SceneError):
                    patrol.run(invalid, refs, world)
                self.assertEqual(world.calls, [])
        world = ScriptWorld(AssertionError("Invalid scene reached the camera"))
        with self.assertRaises(stops.SceneError):
            patrol.run(invalid_scenes[0], refs, world, max_stops=-1)
        self.assertEqual(world.calls, [])
        # Facing is a direction in radians and has no prescribed interval.
        patrol.validate(scene_with([slot(facing=5 * math.pi)]))

    def test_unit_run_rejects_noninteger_negative_and_boolean_stop_budgets(self):
        scene = scene_with([slot()])
        refs = {"camera": {}, "views": {}}
        for invalid in (-1, -4, True, False, 1.0, 0.5, "2", None):
            with self.subTest(max_stops=invalid):
                world = ScriptWorld((solid(RED), view()))
                with self.assertRaises(ValueError) as caught:
                    patrol.run(scene, refs, world, max_stops=invalid)
                self.assertNotIsInstance(caught.exception, stops.SceneError)

    def test_unit_run_counts_failed_visits_and_tries_each_viewpoint_at_most_once(self):
        shelf = slot()
        scene = scene_with([shelf], [
            viewpoint("z-unused"), viewpoint("b-alternate"), viewpoint("a-missed"),
        ])
        photo = (solid(RED), view())
        refs = {"camera": {}, "views": {"b-alternate": references([shelf])}}
        for budget in (0, 1, 2, 6):
            with self.subTest(max_stops=budget):
                world = ScriptWorld(photo, {"a-missed": None, "b-alternate": photo})
                result = patrol.run(scene, refs, world, max_stops=budget)
                visits = []
                if budget >= 1:
                    visits.append(visit_record("a-missed", False))
                if budget >= 2:
                    visits.append(visit_record("b-alternate", True, "target"))
                self.assertEqual(world.calls, ["camera"] + [item["viewpoint"] for item in visits])
                self.assertEqual(result["visits"], visits)
                self.assertEqual(result["slots"], {"target": "hidden" if budget >= 2 else "unknown"})
                self.assertEqual(result["evidence"], {"target": "b-alternate" if budget >= 2 else None})
                self.assertEqual(result["unknown"], [] if budget >= 2 else ["target"])
                self.assertEqual(result["restock"], [])

    def test_unit_run_default_budget_is_ten_attempts_including_failures(self):
        stops = [viewpoint(f"stop-{index:02}") for index in range(12)]
        scene = scene_with([slot()], reversed(stops))
        photo = (solid(RED), view())
        world = ScriptWorld(photo, {stop["id"]: None for stop in stops})
        result = patrol.run(scene, {"camera": {}, "views": {}}, world)
        first_ten = [stop["id"] for stop in stops[:10]]
        self.assertEqual(world.calls, ["camera", *first_ten])
        self.assertEqual(result["visits"], [visit_record(identifier, False)
                                            for identifier in first_ten])
        self.assertEqual(result["unknown"], ["target"])

    def test_unit_run_uses_planner_coverage_with_fixed_furniture(self):
        shelves = [slot("a", pos=(3, 0, 1.3)), slot("b", pos=(3, 0.85, 1.3))]
        scene = scene_with(shelves, [viewpoint("a-near"), viewpoint("z-clear", y=1.6)])
        scene["occluders"] = [
            {"id": "fixed-panel", "min": [0.95, -0.10, 1.05], "max": [1.05, 0.10, 1.55]},
        ]
        self.assertEqual(stops.plan(scene, ["a", "b"])["stops"],
                         [{"viewpoint": "z-clear", "slots": ["a", "b"]}])
        camera_photo = (solid(RED), view())
        visit_photo = (solid(RED), view(pos=(0, 1.6, 1.3), yaw=-0.38))
        world = ScriptWorld(camera_photo, {"z-clear": visit_photo})
        refs = {"camera": {}, "views": {"z-clear": references(shelves)}}
        result = patrol.run(scene, refs, world, max_stops=1)
        self.assertEqual(world.calls, ["camera", "z-clear"])
        self.assertEqual(result["visits"], [visit_record("z-clear", True, "a", "b")])
        self.assertEqual(result["slots"], {"a": "hidden", "b": "hidden"})

    def test_unit_run_never_settles_without_a_reference_and_an_in_frame_photo(self):
        shelf = slot()
        scene = scene_with([shelf], [
            viewpoint("c-blocked"), viewpoint("d-sees-none", yaw=math.pi),
            viewpoint("a-out-of-frame"), viewpoint("b-no-reference"),
        ])
        view_refs = references([shelf])
        refs = {"camera": view_refs,
                "views": {"a-out-of-frame": view_refs, "b-no-reference": {},
                          "c-blocked": view_refs}}
        photo = (solid(BLUE), view())
        world = ScriptWorld(photo, {
            "a-out-of-frame": (solid(GREEN), view(yaw=math.pi)),
            "b-no-reference": (solid(GREEN), view()),
            "c-blocked": photo,
        })
        result = patrol.run(scene, refs, world)
        expected = ["a-out-of-frame", "b-no-reference", "c-blocked"]
        self.assertEqual(world.calls, ["camera", *expected])
        self.assertEqual(result["visits"], [visit_record(name, True) for name in expected])
        self.assertEqual(result["slots"], {"target": "unknown"})
        self.assertEqual(result["evidence"], {"target": None})
        self.assertEqual(result["restock"], [])
        self.assertEqual(result["camera_only_alerts"], ["target"])

    def test_unit_run_never_overwrites_either_camera_or_visit_evidence(self):
        shelves = [slot(identifier, pos=(3, y, 1.3)) for identifier, y in (
            ("visit-second", 1.0), ("camera-empty", -0.88), ("visit-first", 0.0),
            ("camera-present", -0.42),
        )]
        scene = scene_with(shelves, [viewpoint("second", yaw=math.atan2(1, 3)),
                                     viewpoint("first")], hfov=0.30)
        photo = (solid(RED), view())
        world = ScriptWorld(photo, {"first": photo, "second": photo})
        refs = {
            "camera": coded_references({"camera-present": "product", "camera-empty": "empty"}),
            "views": {
                "first": coded_references({"visit-first": "product", "camera-present": "empty",
                                           "camera-empty": "product", "visit-second": "blocked"}),
                "second": coded_references({"visit-second": "empty", "visit-first": "empty"}),
            },
        }
        result = patrol.run(scene, refs, world)
        self.assertEqual(world.calls, ["camera", "first", "second"])
        self.assertEqual(result["slots"], {"camera-present": "present", "camera-empty": "empty",
                                           "visit-first": "hidden", "visit-second": "empty"})
        self.assertEqual(result["evidence"], {"camera-present": "camera", "camera-empty": "camera",
                                              "visit-first": "first", "visit-second": "second"})
        self.assertEqual(result["visits"], [visit_record("first", True, "visit-first"),
                                           visit_record("second", True, "visit-second")])

    def test_unit_run_uses_each_returned_camera_pose(self):
        a = slot("a", pos=(2, 0, 1.3))
        b = slot("b", pos=(2, 0.9, 1.3))
        scene = scene_with([a, b], [viewpoint("north", yaw=0.44)])
        scene["camera"]["pos"] = [4, 0, 1.3]
        refs = {"camera": references([a]), "views": {"north": references([b])}}
        world = ScriptWorld((solid(RED), view()), {
            "north": (solid(GREEN), view(pos=(0.5, 0.9, 1.3))),
        })
        result = patrol.run(scene, refs, world)
        self.assertEqual(world.calls, ["camera", "north"])
        self.assertEqual(result["slots"], {"a": "present", "b": "empty"})
        self.assertEqual(result["evidence"], {"a": "camera", "b": "north"})

    def test_unit_run_propagates_the_original_world_exceptions(self):
        scene = scene_with([slot()], [viewpoint("v")])
        refs = {"camera": {}, "views": {}}
        photo = (solid(RED), view())
        for call in ("camera", "v"):
            with self.subTest(call=call):
                error = RuntimeError(f"Failure from {call}")
                world = (ScriptWorld(error) if call == "camera"
                         else ScriptWorld(photo, {"v": error}))
                with self.assertRaises(RuntimeError) as caught:
                    patrol.run(scene, refs, world)
                self.assertIs(caught.exception, error)
                self.assertEqual(world.calls, ["camera"] if call == "camera"
                                 else ["camera", "v"])

    def test_unit_run_does_not_mutate_scene_references_or_photos(self):
        shelves = [slot("z", pos=(3, 0.4, 1.3)), slot("a", pos=(3, -0.4, 1.3))]
        scene = scene_with(shelves, [viewpoint("z-later"), viewpoint("a-first")])
        photo = (solid(RED), view(yaw=0.03))
        refs = {"camera": references([shelves[0]]),
                "views": {"a-first": references(shelves), "z-later": {}}}
        image, camera = photo
        snapshot = deepcopy((scene, refs, camera, image.size, image.rows))
        world = ScriptWorld(photo, {"a-first": photo})
        self.assertEqual(patrol.run(scene, refs, world)["slots"], {"z": "present", "a": "hidden"})
        self.assertEqual((scene, refs, camera, image.size, image.rows), snapshot)

    def test_prop_run_invariant_under_scene_permutations(self):
        rng = random.Random(32077)
        photo = (solid(RED), view())
        for case in range(205):
            with self.subTest(case=case):
                scene, refs, photos, _, _, budget = random_case(rng, photo)
                shuffled = deepcopy(scene)
                rng.shuffle(shuffled["slots"])
                rng.shuffle(shuffled["viewpoints"])
                before, after = ScriptWorld(photo, photos), ScriptWorld(photo, photos)
                self.assertEqual(patrol.run(scene, refs, before, max_stops=budget),
                                 patrol.run(shuffled, refs, after, max_stops=budget))
                self.assertEqual(before.calls, after.calls)

    def test_diff_run_matches_reference_patrol_on_equal_distance_stops(self):
        rng = random.Random(427491)
        photo = (solid(RED), view())
        for case in range(64):
            with self.subTest(case=case):
                scene, refs, photos, camera_codes, stop_codes, budget = random_case(rng, photo)
                world = ScriptWorld(photo, photos)
                expected = reference_report(scene, camera_codes, stop_codes, budget)
                self.assertEqual(patrol.run(scene, refs, world, max_stops=budget), expected)
                self.assertEqual(world.calls,
                                 ["camera"] + [visit["viewpoint"] for visit in expected["visits"]])
