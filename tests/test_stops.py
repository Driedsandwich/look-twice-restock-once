import copy
import math
from fractions import Fraction
import random
import unittest


def _slot(slot_id, pos, sku="sku"):
    return {"id": slot_id, "sku": sku, "pos": list(pos)}


def _box(lower, upper, box_id="box"):
    return {"id": box_id, "min": list(lower), "max": list(upper)}


def _view(view_id, x, y, yaw=0):
    return {"id": view_id, "x": x, "y": y, "yaw": yaw}


def _scene(slots=None, boxes=(), views=(), *, camera=(0, 0, 1), start=(0, 0),
           eye_height=1, hfov=math.pi / 2, max_range=3):
    return {
        "slots": [_slot("item", (1, 0, 1))] if slots is None else list(slots),
        "occluders": list(boxes),
        "camera": {"pos": list(camera)},
        "viewpoints": list(views),
        "robot": {
            "eye_height": eye_height, "hfov": hfov, "max_range": max_range,
            "start": list(start),
        },
    }


def _example_scene():
    return _scene(
        [
            _slot("棚 未確認", (4, -3, 1), "missing-angle"),
            _slot("空き 枠", (4, 0, 1), "tea"),
            _slot("present camera", (6, 0, 1), "bread"),
            _slot("棚 奥", (5, 1, 1), "shared"),
            _slot("-unknown", (7, 0, 1), "missing-range"),
            _slot("-hidden", (5, 6, 1), "milk"),
            _slot("見えた", (0, -4, 1), "rice"),
            _slot("-empty", (0, 4, 1), "shared"),
        ],
        [_box((1, -1, 0), (2, 1, 2), "-wall")],
        [_view("robot view", 3, 0), _view("-stage", 3, 0, math.pi)],
    )


def _random_scene(rng):
    slot_ids = ("-s", "空 き", "s 2", "s3", "棚", "s5", "s6")
    view_ids = ("-v", "通 路", "A", "v3", "v4", "v5")
    slots = [
        _slot(slot_id, (rng.randint(-6, 6), rng.randint(-6, 6), rng.randrange(6)),
              sku=rng.choice(("", "shared", "茶")))
        for slot_id in slot_ids[:rng.randint(1, len(slot_ids))]
    ]
    boxes = []
    for index in range(rng.randrange(4)):
        lower = [rng.randint(-6, 6), rng.randint(-6, 6), rng.randrange(5)]
        upper = [value + rng.randrange(4) for value in lower]
        boxes.append(_box(lower, upper, f"box {index}"))
    views = [
        _view(view_id, rng.randint(-6, 6), rng.randint(-6, 6),
              rng.choice((0, math.pi / 2, -math.pi, rng.uniform(-8, 8))))
        for view_id in view_ids[:rng.randrange(len(view_ids) + 1)]
    ]
    camera = (rng.randint(-6, 6), rng.randint(-6, 6), rng.randrange(6))
    start = (rng.randint(-6, 6), rng.randint(-6, 6))
    return _scene(slots, boxes, views, camera=camera, start=start,
                  eye_height=rng.randint(1, 4), hfov=rng.choice((0.2, 1.7, math.pi)),
                  max_range=rng.randint(2, 14))


def _random_request(rng, scene):
    return [slot["id"] for slot in scene["slots"] if rng.random() < 0.8]


def _ref_clear(a, b, boxes):
    # A closed-box intersection contains a segment endpoint or a boundary crossing.
    direction = [end - start for start, end in zip(a, b)]
    for box in boxes:
        times = {0, 1}
        for start, delta, low, high in zip(a, direction, box["min"], box["max"]):
            if delta:
                times.update((Fraction(low - start) / Fraction(delta),
                              Fraction(high - start) / Fraction(delta)))
        for time in times:
            if 0 <= time <= 1 and all(
                low <= start + time * delta <= high
                for start, delta, low, high in zip(a, direction, box["min"], box["max"])
            ):
                return False
    return True


def _ref_visible(scene, view, slot):
    robot = scene["robot"]
    eye = (view["x"], view["y"], robot["eye_height"])
    target = slot["pos"]
    dx, dy = target[0] - eye[0], target[1] - eye[1]
    forward_x, forward_y = math.cos(view["yaw"]), math.sin(view["yaw"])
    angle = math.atan2(abs(forward_x * dy - forward_y * dx),
                       forward_x * dx + forward_y * dy) if dx or dy else 0
    return (math.dist(eye, target) <= robot["max_range"] + 1e-9
            and angle <= robot["hfov"] / 2 + 1e-9
            and _ref_clear(eye, target, scene["occluders"]))


def _ref_plan(scene, requested):
    remaining = set(requested)
    stops = []
    current = scene["robot"]["start"]
    coverage = [
        (view, {slot["id"] for slot in scene["slots"] if _ref_visible(scene, view, slot)})
        for view in scene["viewpoints"]
    ]
    while remaining:
        candidates = []
        for view, visible in coverage:
            new = remaining & visible
            if new:
                location = (view["x"], view["y"])
                rank = (-len(new), math.dist(current, location), view["id"])
                candidates.append((rank, location, new))
        if not candidates:
            break
        rank, current, new = min(candidates)
        stops.append({"viewpoint": rank[2], "slots": sorted(new)})
        remaining.difference_update(new)
    return {"stops": stops, "unreachable": sorted(remaining)}


class StopsTestCase(unittest.TestCase):
    def setUp(self):
        # Discover every test even before the module is implemented.
        import stops

        self.tool = stops


class ValidationTests(StopsTestCase):
    def assert_scene_error(self, scene, field):
        with self.assertRaises(self.tool.SceneError) as error:
            self.tool.validate_scene(scene)
        self.assertIn(field.lower(), str(error.exception).lower())

    def test_unit_scene_error_is_a_value_error(self):
        self.assertTrue(issubclass(self.tool.SceneError, ValueError))
        self.assertIsNot(self.tool.SceneError, ValueError)

    def test_unit_validate_accepts_optional_empty_lists_and_boundary_values(self):
        self.assertIsNone(self.tool.validate_scene(_scene()))
        scene = _scene(
            [_slot("同じ - id", (-1.25, 0, 2), "")],
            [_box((1, 1, 1), (1, 1, 1), "同じ - id")],
            [_view("同じ - id", -2.5, 0, 20 * math.pi)],
            eye_height=0.001, hfov=math.pi, max_range=0.001,
        )
        self.assertIsNone(self.tool.validate_scene(scene))

    def test_unit_validate_ignores_extra_keys_at_every_object_level(self):
        scene = _example_scene()
        objects = [scene, scene["camera"], scene["robot"], scene["slots"][0],
                   scene["occluders"][0], scene["viewpoints"][0]]
        for obj in objects:
            obj["extra key"] = {"nested": [True, None, "free form"]}
        self.assertIsNone(self.tool.validate_scene(scene))

    def test_unit_validate_rejects_non_object_scene(self):
        for value in (None, [], "scene", 5, False):
            with self.subTest(value=value):
                self.assert_scene_error(value, "scene")

    def test_unit_validate_requires_all_top_level_fields(self):
        for field in _scene():
            with self.subTest(field=field):
                scene = _scene()
                del scene[field]
                self.assert_scene_error(scene, field)

    def test_unit_validate_requires_lists_of_objects_and_nonempty_slots(self):
        for field in ("slots", "occluders", "viewpoints"):
            for value in (None, {}, 2, "list", [None], [[]]):
                with self.subTest(field=field, value=value):
                    scene = _scene()
                    scene[field] = value
                    self.assert_scene_error(scene, field)
        self.assert_scene_error(_scene(slots=[]), "slots")

    def test_unit_validate_requires_camera_and_robot_objects(self):
        for field in ("camera", "robot"):
            for value in (None, [], "object", 1):
                with self.subTest(field=field, value=value):
                    scene = _scene()
                    scene[field] = value
                    self.assert_scene_error(scene, field)

    def test_unit_validate_requires_all_nested_fields(self):
        scene = _example_scene()
        paths = (("slots", 0), ("occluders", 0), ("camera",),
                 ("viewpoints", 0), ("robot",))
        for path in paths:
            original = scene[path[0]] if len(path) == 1 else scene[path[0]][path[1]]
            for field in original:
                with self.subTest(path=path, field=field):
                    invalid = copy.deepcopy(scene)
                    parent = invalid[path[0]] if len(path) == 1 else invalid[path[0]][path[1]]
                    del parent[field]
                    self.assert_scene_error(invalid, field)

    def test_unit_validate_checks_id_types_and_uniqueness_per_list(self):
        for field in ("slots", "occluders", "viewpoints"):
            for value in ("", None, 8, True, ["id"]):
                with self.subTest(field=field, value=value):
                    scene = _example_scene()
                    scene[field][0]["id"] = value
                    self.assert_scene_error(scene, "id")
            with self.subTest(field=field, duplicate=True):
                scene = _example_scene()
                scene[field].append(copy.deepcopy(scene[field][0]))
                self.assert_scene_error(scene, "id")

    def test_unit_validate_sku_must_be_a_string(self):
        for value in (7, False, None, ["sku"]):
            with self.subTest(value=value):
                self.assert_scene_error(_scene([_slot("item", (1, 0, 1), value)]), "sku")

    def test_unit_validate_vector_shapes_and_all_coordinate_types(self):
        paths = (("slots", "pos", 3), ("occluders", "min", 3),
                 ("occluders", "max", 3), ("camera", "pos", 3), ("robot", "start", 2))
        for parent, field, size in paths:
            invalid_vectors = (None, "123", {}, [], [0] * (size - 1), [0] * (size + 1))
            for bad in (True, False, "1", None, math.nan, math.inf, -math.inf):
                invalid_vectors += tuple([0] * i + [bad] + [0] * (size - i - 1)
                                         for i in range(size))
            for value in invalid_vectors:
                with self.subTest(parent=parent, field=field, value=value):
                    scene = _example_scene()
                    scene["occluders"][0] = _box((-2, -2, -2), (2, 2, 2))
                    obj = scene[parent]
                    if isinstance(obj, list):
                        obj = obj[0]
                    obj[field] = value
                    self.assert_scene_error(scene, field)

    def test_unit_validate_scalar_numbers_exclude_booleans_and_nonfinite_values(self):
        for parent, fields in (("viewpoints", ("x", "y", "yaw")),
                               ("robot", ("eye_height", "hfov", "max_range"))):
            for field in fields:
                for value in (True, False, "1", None, math.nan, math.inf, -math.inf):
                    with self.subTest(field=field, value=value):
                        scene = _example_scene()
                        obj = scene[parent]
                        if isinstance(obj, list):
                            obj = obj[0]
                        obj[field] = value
                        self.assert_scene_error(scene, field)

    def test_unit_validate_enforces_robot_scalar_ranges(self):
        invalid = {"eye_height": (0, -1), "hfov": (0, -1, math.pi + 1e-10),
                   "max_range": (0, -1)}
        for field, values in invalid.items():
            for value in values:
                with self.subTest(field=field, value=value):
                    scene = _scene()
                    scene["robot"][field] = value
                    self.assert_scene_error(scene, field)

    def test_unit_validate_rejects_reversed_box_borders_on_every_axis(self):
        for axis in range(3):
            with self.subTest(axis=axis):
                lower = [0, 0, 0]
                lower[axis] = 2
                scene = _scene(boxes=[_box(lower, (1, 1, 1))])
                with self.assertRaises(self.tool.SceneError) as error:
                    self.tool.validate_scene(scene)
                self.assertRegex(str(error.exception).lower(), r"\b(?:min|max|occluders)\b")


class GeometryTests(StopsTestCase):
    def test_unit_segment_blocks_when_crossing_or_starting_inside(self):
        boxes = [_box((0, 0, 0), (1, 1, 1))]
        for a, b in (((-2, 0.5, 0.5), (2, 0.5, 0.5)),
                     ((2, 0.5, 0.5), (-2, 0.5, 0.5)),
                     ((0.5, 0.5, 0.5), (2, 0.5, 0.5)),
                     ((0.2, 0.2, 0.2), (0.8, 0.8, 0.8))):
            with self.subTest(a=a, b=b):
                self.assertIs(self.tool.line_clear(list(a), list(b), boxes), False)

    def test_unit_closed_box_blocks_face_edge_and_corner_tangencies(self):
        boxes = [_box((0, 0, 0), (1, 1, 1))]
        contacts = {
            "face": ((-1, 0, 0.5), (2, 0, 0.5)),
            "edge": ((-1, 1, 0.5), (1, -1, 0.5)),
            "corner": ((-1, 1, 1), (1, -1, -1)),
            "endpoint": ((-2, 0.5, 0.5), (0, 0.5, 0.5)),
        }
        for contact, (a, b) in contacts.items():
            with self.subTest(contact=contact):
                self.assertIs(self.tool.line_clear(list(a), list(b), boxes), False)
                self.assertIs(self.tool.line_clear(list(b), list(a), boxes), False)

    def test_unit_axis_parallel_segment_outside_any_slab_is_clear(self):
        boxes = [_box((0, 0, 0), (1, 1, 1))]
        for moving_axis in range(3):
            with self.subTest(moving_axis=moving_axis):
                a, b = [0.5] * 3, [0.5] * 3
                a[moving_axis], b[moving_axis] = -1, 2
                self.assertIs(self.tool.line_clear(a, b, boxes), False)
                a[(moving_axis + 1) % 3] = b[(moving_axis + 1) % 3] = -1e-12
                self.assertIs(self.tool.line_clear(a, b, boxes), True)

    def test_unit_segment_is_finite_and_bounding_box_overlap_is_insufficient(self):
        boxes = [_box((0, 0, 0), (1, 1, 1))]
        clear_segments = (
            ((-3, 0.5, 0.5), (-1, 0.5, 0.5)),
            ((2, 0.5, 0.5), (3, 0.5, 0.5)),
            ((-2, 1, 0.5), (1, 4, 0.5)),
        )
        for a, b in clear_segments:
            with self.subTest(a=a, b=b):
                self.assertIs(self.tool.line_clear(list(a), list(b), boxes), True)
        self.assertIs(self.tool.line_clear([0, 0, 0], [1, 1, 1], []), True)

    def test_unit_point_segment_against_interior_boundary_and_exterior(self):
        boxes = [_box((0, 0, 0), (1, 1, 1))]
        for point, clear in (((0.5, 0.5, 0.5), False), ((0, 1, 0), False),
                             ((1, 0.5, 0.5), False), ((1.01, 0.5, 0.5), True)):
            with self.subTest(point=point):
                self.assertIs(self.tool.line_clear(list(point), list(point), boxes), clear)

    def test_unit_segment_checks_every_box_including_zero_thickness(self):
        miss = _box((0, 2, 0), (1, 3, 1), "miss")
        for upper in ((0, 1, 1), (0, 0, 1), (0, 0, 0)):
            with self.subTest(upper=upper):
                blocker = _box((0, 0, 0), upper, "blocker")
                self.assertIs(self.tool.line_clear([-1, 0, 0], [1, 0, 0], [miss, blocker]), False)

    def test_unit_robot_range_uses_3d_distance_from_eye_with_tolerance(self):
        view = _view("-origin", 0, 0)
        scene = _scene(views=[view], eye_height=2, max_range=5, start=(100, 100))
        for position, visible in (((3, 0, 6), True), ((3, 0, 6.0000000005), True),
                                  ((3, 0, 6.000000003), False), ((3, 0, 7), False)):
            with self.subTest(position=position):
                slot = _slot("range edge", position)
                scene["slots"] = [slot]
                self.assertIs(self.tool.robot_can_see(scene, view, slot), visible)

    def test_unit_robot_hfov_boundary_and_tolerance_on_both_sides(self):
        limit = math.pi / 4
        view = _view("origin", 2, -1)
        scene = _scene(views=[view], hfov=2 * limit, max_range=10)
        for sign in (-1, 1):
            for delta, visible in ((-2e-9, True), (0, True), (0.5e-9, True), (2e-9, False)):
                with self.subTest(sign=sign, delta=delta):
                    angle = sign * (limit + delta)
                    pos = (2 + 4 * math.cos(angle), -1 + 4 * math.sin(angle), 1)
                    slot = _slot("view edge", pos)
                    scene["slots"] = [slot]
                    self.assertIs(self.tool.robot_can_see(scene, view, slot), visible)

    def test_unit_robot_wraps_angle_across_pi_in_both_directions(self):
        for sign in (-1, 1):
            for turns in (0, 3, -3):
                yaw = sign * (math.pi - 0.02) + turns * 2 * math.pi
                view = _view("wrap", 0, 0, yaw)
                scene = _scene(views=[view], hfov=0.12)
                for offset, visible in ((0.02, True), (0.08, False)):
                    with self.subTest(sign=sign, turns=turns, offset=offset):
                        bearing = -sign * (math.pi - offset)
                        slot = _slot("across", (math.cos(bearing), math.sin(bearing), 1))
                        scene["slots"] = [slot]
                        self.assertIs(self.tool.robot_can_see(scene, view, slot), visible)

    def test_unit_robot_vertical_targets_ignore_yaw_but_still_check_range(self):
        view = _view("vertical", -2, 1, math.pi)
        scene = _scene(views=[view], eye_height=4, hfov=0.01, max_range=2)
        for z, visible in ((3, True), (4, True), (6, True), (7, False)):
            with self.subTest(z=z):
                slot = _slot("vertical item", (-2, 1, z))
                scene["slots"] = [slot]
                self.assertIs(self.tool.robot_can_see(scene, view, slot), visible)

    def test_unit_robot_requires_clear_segment_even_for_vertical_targets(self):
        view = _view("origin", 0, 0)
        for target, box in (
            ((2, 0, 1), _box((1, 0, 1), (1, 1, 2))),
            ((0, 0, 3), _box((0, 0, 2), (1, 1, 2))),
        ):
            with self.subTest(target=target):
                slot = _slot("blocked", target)
                scene = _scene([slot], [box], [view])
                self.assertIs(self.tool.robot_can_see(scene, view, slot), False)
                scene["occluders"] = []
                self.assertIs(self.tool.robot_can_see(scene, view, slot), True)


class FacingTests(StopsTestCase):
    def test_a_viewpoint_behind_the_slot_cannot_see_it(self):
        scene = {"slots": [{"id": "a", "sku": "x", "pos": [2, 0, 1]}], "occluders": [], "camera": {"pos": [0, 0, 1]},
                 "viewpoints": [{"id": "v", "x": 0, "y": 0, "yaw": 0}],
                 "robot": {"start": [0, 0], "eye_height": 1, "hfov": 2, "max_range": 5}}
        for facing, seen in ((None, True), (math.pi, True), (2, True), (0, False), (1, False), (math.pi / 2 - .01, False)):
            with self.subTest(facing=facing):
                slot = dict(scene["slots"][0], **({} if facing is None else {"facing": facing}))
                self.assertEqual(self.tool.robot_can_see(scene, scene["viewpoints"][0], slot), seen)
        with self.assertRaises(self.tool.SceneError):
            self.tool.validate_scene({**scene, "slots": [dict(scene["slots"][0], facing="east")]})


class WorkflowTests(StopsTestCase):
    def test_unit_slot_ids_preserve_whitespace_as_written(self):
        ids = ["棚", " 棚 ", " "]
        scene = _scene([_slot(slot_id, (1, 0, 1)) for slot_id in ids])
        self.assertIsNone(self.tool.validate_scene(scene))
        self.assertEqual(self.tool.plan(scene, [" 棚 "])["unreachable"], [" 棚 "])

    def test_unit_plan_accepts_iterables_and_rejects_bad_slot_ids(self):
        scene = _scene([_slot("a", (1, 0, 1))])
        self.assertEqual(self.tool.plan(scene, iter(["a"]))["unreachable"], ["a"])
        for bad in (["b"], [1], None):
            with self.subTest(bad=bad), self.assertRaises(self.tool.SceneError):
                self.tool.plan(scene, bad)

    def test_unit_plan_maximizes_new_coverage_before_distance_and_deduplicates(self):
        slots = [_slot(name, (x, 0, 1)) for name, x in (
            ("商品 二", 0), ("a space", 1), ("-overlap", 2), ("late id", 3),
            ("失敗", 100), ("-lost", -100), ("skip", 1.5),
        )]
        views = [_view("近い 視点", 2, 0), _view("-wide", 0, 0)]
        scene = _scene(slots, views=views, start=(2, 0), max_range=2.05)
        requested = [slot["id"] for slot in reversed(slots[:-1])] + ["late id"] * 7
        self.assertEqual(self.tool.plan(scene, requested), {
            "stops": [{"viewpoint": "-wide", "slots": ["-overlap", "a space", "商品 二"]},
                      {"viewpoint": "近い 視点", "slots": ["late id"]}],
            "unreachable": ["-lost", "失敗"],
        })

    def test_unit_plan_recomputes_distance_from_previous_stop(self):
        slots = [_slot("first B", (11, 0, 1)), _slot("first A", (12, 0, 1)),
                 _slot("remaining", (5, 0, 1))]
        views = [_view("-near start", 2, 0), _view("近い 停止点", 7, 0, math.pi),
                 _view("first stop", 10, 0)]
        scene = _scene(slots, views=views, max_range=3)
        self.assertEqual(self.tool.plan(scene, ["remaining", "first B", "first A"]), {
            "stops": [{"viewpoint": "first stop", "slots": ["first A", "first B"]},
                      {"viewpoint": "近い 停止点", "slots": ["remaining"]}],
            "unreachable": [],
        })

    def test_unit_plan_uses_straight_line_distance_from_robot_start(self):
        slots = [_slot("item", (13, 12, 1))]
        views = [_view("-axis", 13, 10, math.pi / 2), _view("diagonal", 12, 12)]
        scene = _scene(slots, views=views, camera=(13, 10, 1), start=(10, 10), max_range=3)
        self.assertEqual(self.tool.plan(scene, ["item"]), {
            "stops": [{"viewpoint": "diagonal", "slots": ["item"]}], "unreachable": [],
        })

    def test_unit_plan_breaks_exact_distance_ties_by_viewpoint_id(self):
        slots = [_slot("item", (0, 0, 1))]
        views = [_view("a entrance", -1, 0), _view("-入口", 1, 0, math.pi)]
        scene = _scene(slots, views=views)
        self.assertEqual(self.tool.plan(scene, ["item"]), {
            "stops": [{"viewpoint": "-入口", "slots": ["item"]}], "unreachable": [],
        })

    def test_unit_plan_handles_no_viewpoints_no_coverage_and_no_requested_slots(self):
        slots = [_slot("最後", (20, 0, 1)), _slot("-first", (0, 0, 1))]
        scene = _scene(slots)
        self.assertEqual(self.tool.plan(scene, ["最後", "-first", "最後"]), {
            "stops": [], "unreachable": ["-first", "最後"],
        })
        scene["viewpoints"] = [_view("outside", 100, 0)]
        self.assertEqual(self.tool.plan(scene, ["最後", "-first"]), {
            "stops": [], "unreachable": ["-first", "最後"],
        })
        scene["viewpoints"] = [_view("origin", 0, 0)]
        self.assertEqual(self.tool.plan(scene, []), {"stops": [], "unreachable": []})

    def test_unit_plan_excludes_occluded_slots_from_coverage(self):
        slots = [_slot("blocked", (2, 0, 1)), _slot("clear", (1, 1, 1))]
        scene = _scene(slots, [_box((1, 0, 1), (1, 0, 1))], [_view("origin", 0, 0)])
        self.assertEqual(self.tool.plan(scene, ["blocked", "clear"]), {
            "stops": [{"viewpoint": "origin", "slots": ["clear"]}], "unreachable": ["blocked"],
        })

class PropertyTests(StopsTestCase):
    def test_prop_permutations_preserve_the_plan(self):
        rng = random.Random(14013)
        for case in range(220):
            with self.subTest(case=case):
                scene = _random_scene(rng)
                requested = _random_request(rng, scene)
                shuffled = copy.deepcopy(scene)
                for field in ("slots", "occluders", "viewpoints"):
                    rng.shuffle(shuffled[field])
                self.assertEqual(self.tool.plan(scene, requested),
                                 self.tool.plan(shuffled, rng.sample(requested, len(requested))))

    def test_prop_functions_preserve_input_values_and_list_order(self):
        rng = random.Random(21103)
        for case in range(220):
            with self.subTest(case=case):
                scene = _random_scene(rng)
                if not scene["viewpoints"]:
                    scene["viewpoints"] = [_view("fallback", 0, 0)]
                requested = _random_request(rng, scene)
                slot = scene["slots"][0]
                a = scene["camera"]["pos"]
                b = slot["pos"]
                calls = [
                    (self.tool.validate_scene, (scene,)),
                    (self.tool.line_clear, (a, b, scene["occluders"])),
                    (self.tool.robot_can_see, (scene, scene["viewpoints"][0], slot)),
                    (self.tool.plan, (scene, requested)),
                ]
                for function, args in calls:
                    before = copy.deepcopy(args)
                    function(*args)
                    self.assertEqual(args, before, function.__name__)

    def test_prop_adding_occluders_cannot_create_visibility(self):
        rng = random.Random(8251)
        for case in range(220):
            with self.subTest(case=case):
                scene = _random_scene(rng)
                if not scene["viewpoints"]:
                    scene["viewpoints"] = [_view("fallback", 0, 0)]
                view = rng.choice(scene["viewpoints"])
                slot = rng.choice(scene["slots"])
                start, end = scene["camera"]["pos"], slot["pos"]
                rng_point = tuple(rng.randint(-4, 4) for _ in range(3))
                lower = tuple(coord - rng.randrange(5) for coord in rng_point)
                upper = tuple(coord + rng.randrange(5) for coord in rng_point)
                more_boxes = scene["occluders"] + [_box(lower, upper, "added")]
                # Putting a box on an endpoint guarantees a visibility loss when the path was clear.
                if case % 2 == 0:
                    more_boxes.append(_box(end, end, "on target"))
                with_more = dict(scene, occluders=more_boxes)
                clear_before = self.tool.line_clear(start, end, scene["occluders"])
                clear_after = self.tool.line_clear(start, end, more_boxes)
                self.assertTrue(clear_before or not clear_after)
                visible_before = self.tool.robot_can_see(scene, view, slot)
                visible_after = self.tool.robot_can_see(with_more, view, slot)
                self.assertTrue(visible_before or not visible_after)
                if case % 2 == 0:
                    self.assertFalse(clear_after)
                    self.assertFalse(visible_after)

    def test_prop_line_clear_is_symmetric_and_distributes_over_box_lists(self):
        rng = random.Random(17041)
        for case in range(220):
            with self.subTest(case=case):
                a = [rng.randint(-6, 6) for _ in range(3)]
                b = [rng.randint(-6, 6) for _ in range(3)]
                boxes = _random_scene(rng)["occluders"]
                clear = self.tool.line_clear(a, b, boxes)
                self.assertEqual(clear, self.tool.line_clear(b, a, boxes))
                self.assertEqual(clear, all(self.tool.line_clear(a, b, [box]) for box in boxes))

    def test_prop_duplicate_requests_do_not_change_the_plan(self):
        rng = random.Random(8513)
        for case in range(220):
            with self.subTest(case=case):
                scene = _random_scene(rng)
                ids = [slot["id"] for slot in scene["slots"]]
                requested = rng.sample(ids, rng.randint(1, len(ids)))
                self.assertEqual(self.tool.plan(scene, requested),
                                 self.tool.plan(scene, requested + [requested[-1]] * 5))


class DifferentialTests(StopsTestCase):
    def test_diff_line_clear_matches_rational_boundary_oracle(self):
        rng = random.Random(4303)
        for case in range(96):
            with self.subTest(case=case):
                scene = _random_scene(rng)
                a = scene["camera"]["pos"]
                b = rng.choice(scene["slots"])["pos"]
                if case % 3 == 0:
                    b = [b[0], a[1], a[2]]
                if case % 9 == 0:
                    a = b
                boxes = scene["occluders"]
                self.assertIs(self.tool.line_clear(a, b, boxes), _ref_clear(a, b, boxes))

    def test_diff_robot_visibility_matches_vector_angle_oracle(self):
        rng = random.Random(4441)
        for case in range(96):
            scene = _random_scene(rng)
            if not scene["viewpoints"]:
                scene["viewpoints"] = [_view("fallback", 0, 0, math.pi)]
            for view in scene["viewpoints"]:
                for slot in scene["slots"]:
                    with self.subTest(case=case, view=view["id"], slot=slot["id"]):
                        self.assertIs(self.tool.robot_can_see(scene, view, slot),
                                      _ref_visible(scene, view, slot))

    def test_diff_plan_matches_reference(self):
        rng = random.Random(4703)
        for case in range(96):
            with self.subTest(case=case):
                scene = _random_scene(rng)
                requested = _random_request(rng, scene)
                requested += requested[:1] + requested[-1:]
                self.assertEqual(self.tool.plan(scene, requested), _ref_plan(scene, requested))


if __name__ == "__main__":
    unittest.main()
