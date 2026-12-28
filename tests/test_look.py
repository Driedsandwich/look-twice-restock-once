"""Tests for shelf photography, camera coordinates, and colour decisions."""

from collections import Counter
from copy import deepcopy
import math
import random
import statistics
import unittest

import look


SIZE = (160, 90)
RED = (213, 46, 24)
GREEN = (22, 195, 39)
BLUE = (19, 43, 230)
BLACK = (0, 0, 0)


class FakeImage:
    """A small RGB image that rejects out-of-bounds access."""

    def __init__(self, size, pixel):
        self.size = size
        width, height = size
        self.rows = tuple(tuple(pixel(x, y) for x in range(width)) for y in range(height))

    def getpixel(self, position):
        x, y = position
        width, height = self.size
        if not (0 <= x < width and 0 <= y < height):
            raise AssertionError(f"Out-of-bounds pixel read: {position}")
        return self.rows[y][x]


def solid(rgb, size=SIZE):
    return FakeImage(size, lambda x, y: rgb)


def view(pos=(0, 0, 1.3), yaw=0, pitch=0, vfov=math.pi / 3, **extra):
    return dict(pos=list(pos), yaw=yaw, pitch=pitch, vfov=vfov, **extra)


def slot(identifier="target", pos=(2, 0, 1.3), size=(0.6, 0.55), facing=math.pi):
    return dict(id=identifier, sku=f"sku-{identifier}", pos=list(pos), size=list(size),
                facing=facing)


def colour(rgb):
    red, green, blue = (value / 255 for value in rgb[:3])
    total = red + green + blue
    return tuple(3 * value / (total + 1e-6) for value in (red, green, blue)) + (total / 6,)


def references(slots, product=RED, empty=GREEN):
    return {s["id"]: {"product": colour(product), "empty": colour(empty)} for s in slots}


def draw(photo_view, faces, boxes=(), size=SIZE, background=BLUE):
    """Trace each pixel to the nearest rectangular shelf face or closed box."""
    width, height = size
    ox, oy, oz = photo_view["pos"]
    pitch, yaw = photo_view["pitch"], photo_view["yaw"]
    roll = photo_view.get("roll", 0)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    cr, sr = math.cos(roll), math.sin(roll)
    forward = (cp * cy, cp * sy, sp)
    right = (sy, -cy, 0)
    up = (-sp * cy, -sp * sy, cp)
    focal = height / (2 * math.tan(photo_view["vfov"] / 2))

    planes = []
    for shelf, shade in faces:
        sx, sy, sz = shelf["pos"]
        nx, ny = math.cos(shelf["facing"]), math.sin(shelf["facing"])
        distance = (sx - ox) * nx + (sy - oy) * ny
        planes.append((sx, sy, sz, nx, ny, distance, *shelf["size"], shade))

    def trace(x, y):
        across = (x - width / 2) / focal
        rise = (height / 2 - y) / focal
        horizontal = across * cr + rise * sr
        vertical = rise * cr - across * sr
        dx, dy, dz = (ahead + horizontal * side + vertical * above
                      for ahead, side, above in zip(forward, right, up))
        nearest, rgb = math.inf, background
        for sx, sy, sz, nx, ny, distance, face_w, face_h, shade in planes:
            direction = dx * nx + dy * ny
            if abs(direction) < 1e-12:
                continue
            t = distance / direction
            if not 0 < t < nearest:
                continue
            px, py, pz = ox + t * dx, oy + t * dy, oz + t * dz
            if abs(-(px - sx) * ny + (py - sy) * nx) <= face_w / 2 and (
                abs(pz - sz) <= face_h / 2
            ):
                nearest = t
                rgb = shade(px, py, pz) if callable(shade) else shade

        for low, high, shade in boxes:
            enter, leave = 0, nearest
            for origin, direction, a, b in zip((ox, oy, oz), (dx, dy, dz), low, high):
                if abs(direction) < 1e-12:
                    if not a <= origin <= b:
                        break
                    continue
                first, last = sorted(((a - origin) / direction, (b - origin) / direction))
                enter, leave = max(enter, first), min(leave, last)
                if enter > leave:
                    break
            else:
                if enter <= leave:
                    nearest, rgb = enter, shade
        return rgb

    return FakeImage(size, trace)


def reference_projection_delta(photo_view, size, point):
    """Undo yaw, pitch and roll in order and project relative to the principal point."""
    x, y, z = (p - o for p, o in zip(point, photo_view["pos"]))
    yaw, pitch, roll = photo_view["yaw"], photo_view["pitch"], photo_view.get("roll", 0)

    def unrotate(a, b, angle):
        return (math.cos(angle) * a + math.sin(angle) * b,
                math.cos(angle) * b - math.sin(angle) * a)

    x, y = unrotate(x, y, yaw)
    depth, z = unrotate(x, z, pitch)
    if depth < 0.05:
        return None
    y, z = unrotate(y, z, roll)
    pixels_per_metre = size[1] / (2 * depth * math.tan(photo_view["vfov"] / 2))
    return -y * pixels_per_metre, -z * pixels_per_metre


def reference_samples(image, photo_view, shelf, centre, n=15):
    """Reference samples for test cases away from half-pixel ties."""
    sx, sy, sz = shelf["pos"]
    width, height = shelf["size"]
    facing = shelf["facing"]
    samples = []
    for row in range(n):
        for column in range(n):
            across = width * (0.7 * column / (n - 1) - 0.35)
            up = height * (0.7 * row / (n - 1) - 0.35)
            offsets = reference_projection_delta(
                photo_view, image.size,
                (sx - math.sin(facing) * across, sy + math.cos(facing) * across, sz + up),
            )
            if offsets is None:
                return None
            x, y = (round(c + d) for c, d in zip(centre, offsets))
            if not (0 <= x < image.size[0] and 0 <= y < image.size[1]):
                return None
            samples.append(colour(image.getpixel((x, y))))
    return samples


def reference_read(image, photo_view, shelf, refs, centre, wobble):
    decisions = set()
    original_yaw = photo_view["yaw"]
    for offset in (-wobble, 0, wobble) if wobble else (0,):
        samples = reference_samples(image, dict(photo_view, yaw=original_yaw + offset),
                                    shelf, centre)
        votes = Counter()
        for sample in samples or ():
            dp = math.dist(sample, refs["product"])
            de = math.dist(sample, refs["empty"])
            if min(dp, de) < 0.45:
                votes["empty" if de <= dp else "product"] += 1
        decisions.add(next((label for label in ("product", "empty") if votes[label] >= 135),
                           "blocked"))
    return decisions.pop() if len(decisions) == 1 else "blocked"


def grid_paint(shelf, palette):
    """Give each of the central 15-by-15 sample cells an independent colour."""
    _, origin_y, origin_z = shelf["pos"]
    width, height = shelf["size"]

    def paint(x, y, z):
        col = min(14, max(0, round(7 + 20 * (y - origin_y) / width)))
        row = min(14, max(0, round(7 + 20 * (z - origin_z) / height)))
        return palette[15 * row + col]

    return paint


class LookTest(unittest.TestCase):
    def assert_colour_close(self, actual, expected):
        self.assertEqual(len(actual), 4)
        for observed, wanted in zip(actual, expected):
            self.assertAlmostEqual(observed, wanted, delta=1e-10)

    def principal_point(self, size=SIZE):
        centre = look.project(view(), size, (2, 0, 1.3))
        width, height = size
        allowed = ((width / 2, height / 2), ((width - 1) / 2, (height - 1) / 2))
        self.assertTrue(any(math.dist(centre, candidate) < 1e-10 for candidate in allowed),
                        centre)
        return centre

    def test_unit_project_axes_vertical_fov_and_square_pixels(self):
        centre = self.principal_point()
        camera = view(vfov=math.pi / 2)
        for point, horizontal, vertical in (
            ((2, 1, 1.3), -22.5, 0), ((2, -1, 1.3), 22.5, 0),
            ((2, 0, 2.3), 0, -22.5), ((2, 0, 0.3), 0, 22.5),
            ((2, 5, 1.3), -112.5, 0),
        ):
            with self.subTest(point=point):
                px, py = look.project(camera, SIZE, point)
                self.assertAlmostEqual(px, centre[0] + horizontal)
                self.assertAlmostEqual(py, centre[1] + vertical)
        self.assertLess(look.project(view(yaw=-0.2), SIZE, (2, 0, 1.3))[0], centre[0])
        self.assertGreater(look.project(view(pitch=0.2), SIZE, (2, 0, 1.3))[1], centre[1])
        px, py = look.project(view(roll=math.pi / 2), SIZE, (2, -1, 1.3))
        self.assertAlmostEqual(px, centre[0])
        self.assertLess(py, centre[1])

    def test_unit_project_depth_cutoff_uses_the_camera_plane(self):
        camera = view(pos=(0, 0, 0))
        for depth in (-1, 0, math.nextafter(0.05, 0)):
            with self.subTest(depth=depth):
                self.assertIsNone(look.project(camera, SIZE, (depth, 4, 3)))
        for depth in (0.05, math.nextafter(0.05, math.inf)):
            with self.subTest(depth=depth):
                answer = look.project(camera, SIZE, (depth, 4, 3))
                self.assertIsNotNone(answer)
                self.assertTrue(all(isinstance(coordinate, float) for coordinate in answer))
        self.assertIsNone(look.project(view(yaw=math.pi / 2), SIZE, (4, 0.03, 1.3)))

    def test_unit_sample_uses_nearest_pixel_at_all_four_edges(self):
        centre = self.principal_point()
        camera = view(vfov=math.pi / 2)
        image = FakeImage(SIZE, lambda x, y: (x, y, 113))
        depth = 2
        metres_per_pixel = 2 * depth / SIZE[1]
        for axis, length in enumerate(SIZE):
            for coordinate, rounded in ((-0.44, 0), (-0.56, None), (length - 0.56, length - 1),
                                        (length - 0.44, None), (17.40, 17), (17.60, 18)):
                with self.subTest(axis=axis, coordinate=coordinate):
                    coords = [30.20, 30.20]
                    coords[axis] = coordinate
                    pos = (depth, (centre[0] - coords[0]) * metres_per_pixel,
                           1.3 + (centre[1] - coords[1]) * metres_per_pixel)
                    samples = look.sample(image, camera, slot(pos=pos, size=(0.003, 0.003)), n=2)
                    if rounded is None:
                        self.assertIsNone(samples)
                    else:
                        pixel = [30, 30]
                        pixel[axis] = rounded
                        self.assertEqual(len(samples), 4)
                        for sample in samples:
                            self.assert_colour_close(sample, colour(image.getpixel(pixel)))

    def test_unit_sample_rejects_one_outside_or_unprojectable_grid_point(self):
        centre = self.principal_point()
        image = solid(RED)
        camera = view(vfov=math.pi / 2)
        # Roll gives the rightmost corner a unique x, 0.58 pixels past its neighbour.
        angle = 0.25
        width, height = 0.28, 0.30
        scale = SIZE[1] / 4
        span = 0.35 * scale * (width * math.cos(angle) + height * math.sin(angle))
        y = (centre[0] + span - (SIZE[0] - 0.40)) / (scale * math.cos(angle))
        oblique = slot(pos=(2, y, 1.3), size=(width, height))
        self.assertIsNone(look.sample(image, dict(camera, roll=-angle), oblique, n=3))
        near = slot(pos=(0.09, -0.001, 1.3), size=(0.15, 0.002), facing=math.pi / 2)
        self.assertIsNone(look.sample(image, camera, near, n=3))

    def test_unit_sample_exact_grid_extent_count_and_slot_facing(self):
        centre = self.principal_point()
        camera = view(yaw=0.13, pitch=-0.07, roll=0.09)
        image = FakeImage(SIZE, lambda x, y: (x, 2 * y, (x + y) % 256, 57))
        for facing in (math.pi, 2.3, 3.8):
            shelf = slot(pos=(2.1, 0.21, 1.43), size=(0.93, 0.61), facing=facing)
            for n in (2, 4, 7, 15):
                with self.subTest(facing=facing, n=n):
                    expected = reference_samples(image, camera, shelf, centre, n)
                    actual = (look.sample(image, camera, shelf) if n == 15
                              else look.sample(image, camera, shelf, n=n))
                    self.assertIsInstance(actual, list)
                    self.assertEqual(len(actual), n * n)
                    self.assertEqual([tuple(round(v, 9) for v in c) for c in actual],
                                     [tuple(round(v, 9) for v in c) for c in expected])

    def test_unit_sample_normalizes_rgb_and_uses_brightness(self):
        for rgb in ((0, 0, 0), (0.00001, 0.00002, 0.00003), (60, 80, 120, 7),
                    (255, 255, 255), (255, 0, 0)):
            with self.subTest(rgb=rgb):
                samples = look.sample(solid(rgb), view(), slot(), n=3)
                self.assertEqual(len(samples), 9)
                for sample in samples:
                    self.assert_colour_close(sample, colour(rgb))

    def test_the_back_of_a_slot_is_never_read(self):
        shelf = slot()
        behind = view(pos=(4, 0, 1.3), yaw=math.pi)
        self.assertEqual(look.read(solid(GREEN), view(), [shelf], references([shelf])), {"target": "empty"})
        self.assertEqual(look.read(solid(GREEN), behind, [shelf], references([shelf])), {"target": "blocked"})

    def test_a_bad_wobble_is_refused_with_and_without_slots(self):
        for wobble in (-1, "3", None, True, math.nan, math.inf, 10 ** 400):
            for slots in ([], [slot()]):
                with self.subTest(wobble=wobble, slots=len(slots)), self.assertRaises(ValueError):
                    look.learn(solid(RED), solid(GREEN), view(), slots, wobble=wobble)
            with self.subTest(wobble=wobble), self.assertRaises(ValueError):
                look.read(solid(RED), view(), [slot()], references([slot()]), wobble=wobble)

    def test_learn_reads_each_photo_from_where_it_was_taken(self):
        shelf, moved = slot("a"), view(pos=(.3, .5, 1.3))
        full, empty = draw(view(), [(shelf, RED)]), draw(moved, [(shelf, GREEN)])
        learned = look.learn(full, empty, view(), [shelf], moved)
        self.assert_colour_close(learned["a"]["product"], colour(RED))
        self.assert_colour_close(learned["a"]["empty"], colour(GREEN))
        wrong = look.learn(full, empty, view(), [shelf])
        self.assertGreater(math.dist(wrong["a"]["empty"], colour(GREEN)), 0.15)

    def test_learn_leaves_out_a_slot_that_a_small_aiming_error_would_miss(self):
        # Seen from the side the face is a few pixels wide, with the background right beside it.
        side = view(pos=(1.7, 3, 1.3), yaw=-math.pi / 2)
        shelf = slot("edge")
        full, empty = draw(side, [(shelf, RED)]), draw(side, [(shelf, GREEN)])
        self.assertEqual(look.learn(full, empty, side, [shelf]), {})
        self.assertEqual(set(look.learn(full, empty, side, [shelf], wobble=0)), {"edge"})

    def test_unit_learn_component_medians_and_skips_unsampled_faces(self):
        shelf = slot("median", size=(1.85, 1.55))
        outside = slot("outside", pos=(2, 3, 1.3))
        dark_red, mid_green, bright_blue = (60, 0, 0), (0, 120, 0), (0, 0, 240)
        palette = (dark_red, mid_green, bright_blue) * 75
        full = draw(view(), [(shelf, grid_paint(shelf, palette))])
        empty = draw(view(), [(shelf, GREEN)])
        learned = look.learn(full, empty, view(), [outside, shelf])
        self.assertEqual(set(learned), {"median"})
        self.assertEqual(set(learned["median"]), {"product", "empty"})
        median = [statistics.median(values) for values in zip(*(colour(rgb) for rgb in palette))]
        self.assert_colour_close(learned["median"]["product"], median)
        self.assert_colour_close(learned["median"]["empty"], colour(GREEN))
        narrow = solid(GREEN, (12, 90))
        for first, second in ((full, narrow), (narrow, empty)):
            self.assertEqual(look.learn(first, second, view(), [shelf]), {})

    def test_unit_learn_rejects_just_below_colour_separation_and_names_slot(self):
        shelf = slot("separation-check")
        self.assertTrue(issubclass(look.LookError, ValueError))
        # Pure red near black gives a controllable chromatic distance with the epsilon.
        below, above = 0.15 - 1e-7, 0.15 + 1e-7
        exact_red = 1.3421052631578922e-05
        self.assertEqual(math.dist(colour((exact_red, 0, 0)), colour(BLACK)), 0.15)
        for red, rejected in ((255e-6 * below / (3 - below), True), (exact_red, False),
                              (255e-6 * above / (3 - above), False)):
            rgb = (red, 0, 0)
            distance = math.dist(colour(rgb), colour(BLACK))
            self.assertEqual(distance < 0.15, rejected)
            with self.subTest(distance=distance):
                if rejected:
                    with self.assertRaisesRegex(look.LookError, "separation-check"):
                        look.learn(solid(rgb), solid(BLACK), view(), [shelf])
                else:
                    learned = look.learn(solid(rgb), solid(BLACK), view(), [shelf])
                    self.assert_colour_close(learned["separation-check"]["product"], colour(rgb))
        # The component changes are about +0.1 and -0.1, with Euclidean length below 0.15.
        with self.assertRaisesRegex(look.LookError, "separation-check"):
            look.learn(solid((110, 90, 100)), solid((100, 100, 100)), view(), [shelf])

    def test_unit_read_distance_cutoff_and_empty_wins_exact_ties(self):
        shelf = slot()
        image = solid(BLACK)
        distant = colour(RED)
        for label in ("product", "empty"):
            for distance in (0.45 - 1e-7, 0.45, 0.45 + 1e-7):
                with self.subTest(label=label, distance=distance):
                    ref = dict.fromkeys(("product", "empty"), distant)
                    ref[label] = (0, 0, 0, distance)
                    expected = label if distance < 0.45 else "blocked"
                    self.assertEqual(look.read(image, view(), [shelf], {"target": ref}, wobble=0),
                                     {"target": expected})
        for distance, expected in ((0.3, "empty"), (0.45, "blocked")):
            with self.subTest(tie=distance):
                ref = {"product": (distance, 0, 0, 0), "empty": (0, distance, 0, 0)}
                self.assertEqual(look.read(image, view(), [shelf], {"target": ref}, wobble=0),
                                 {"target": expected})
        ref = {"product": (0.30, 0.30, 0, 0), "empty": distant}
        self.assertEqual(look.read(image, view(), [shelf], {"target": ref}, wobble=0),
                         {"target": "product"})

    def test_unit_read_vote_count_uses_all_points_and_includes_exactly_sixty_percent(self):
        shelf = slot(size=(1.85, 1.55))
        refs = references([shelf])
        for label, rgb, minority in (("product", RED, GREEN), ("empty", GREEN, RED)):
            for count in (134, 135, 136):
                with self.subTest(label=label, count=count):
                    palette = [rgb] * count + [minority] * 14 + [BLUE] * (211 - count)
                    random.Random(456).shuffle(palette)
                    image = draw(view(), [(shelf, grid_paint(shelf, palette))])
                    expected = "blocked" if count == 134 else label
                    self.assertEqual(look.read(image, view(), [shelf], refs, wobble=0),
                                     {"target": expected})

    def test_unit_read_omits_both_unmatched_ids_and_blocks_unsampleable_faces(self):
        seen = slot("seen")
        clipped = slot("clipped", pos=(2, -4, 1.3))
        behind = slot("behind", pos=(-2, 0, 1.3))
        other = slot("without-reference")
        refs = references([seen, clipped, behind, slot("without-slot")])
        image = draw(view(), [(seen, RED)])
        self.assertEqual(look.read(image, view(), [other, clipped, behind, seen], refs),
                         {"seen": "product", "clipped": "blocked", "behind": "blocked"})
        self.assertEqual(look.read(image, view(), [seen], {}), {})
        self.assertEqual(look.read(image, view(), [], refs), {})

    def test_unit_read_tests_both_yaw_extremes_and_requires_unanimity(self):
        shelf = slot(size=(0.20, 0.55))
        camera = view()
        refs = references([shelf])
        wobble = math.radians(3)
        for side in (-1, 1):
            with self.subTest(side=side):
                neighbour = slot("neighbour", pos=(2, side * 0.15, 1.3), size=(0.10, 0.55))
                image = draw(camera, [(shelf, RED), (neighbour, RED)])
                readings = [
                    look.read(image, dict(camera, yaw=yaw), [shelf], refs, wobble=0)["target"]
                    for yaw in (-side * wobble, 0, side * wobble)
                ]
                self.assertEqual(readings, ["product", "product", "blocked"])
                self.assertEqual(look.read(image, camera, [shelf], refs), {"target": "blocked"})
                self.assertEqual(look.read(image, camera, [shelf], refs, wobble=wobble / 10),
                                 {"target": "product"})

    def test_unit_read_blocks_disagreement_between_product_and_empty(self):
        shelf = slot(size=(0.20, 0.55))
        left = slot("left", pos=(2, 0.19, 1.3), size=(0.18, 0.55))
        right = slot("right", pos=(2, -0.19, 1.3), size=(0.18, 0.55))
        camera = view()
        refs = references([shelf])
        image = draw(camera, [(shelf, lambda x, y, z: RED if y > -0.04 else GREEN),
                              (left, RED), (right, GREEN)])
        wobble = math.radians(3)
        readings = [look.read(image, dict(camera, yaw=yaw), [shelf], refs, wobble=0)["target"]
                    for yaw in (-wobble, 0, wobble)]
        self.assertEqual(readings, ["product", "product", "empty"])
        self.assertEqual(look.read(image, camera, [shelf], refs), {"target": "blocked"})

    def test_unit_same_colour_clutter_known_limit_hides_an_empty_face(self):
        shelf = slot()
        camera = view()
        refs = look.learn(draw(camera, [(shelf, RED)]), draw(camera, [(shelf, GREEN)]),
                          camera, [shelf])
        empty_face = [(shelf, GREEN)]
        low, high = (0.9, -0.23, 1.08), (1.1, 0.23, 1.52)
        self.assertEqual(look.read(draw(camera, empty_face), camera, [shelf], refs),
                         {"target": "empty"})
        self.assertEqual(look.read(draw(camera, empty_face, [(low, high, BLUE)]),
                                   camera, [shelf], refs), {"target": "blocked"})
        self.assertEqual(look.read(draw(camera, empty_face, [(low, high, RED)]),
                                   camera, [shelf], refs), {"target": "product"})

    def test_unit_small_reported_pose_error_preserves_clear_read_and_blocks_uncertain_read(self):
        actual = view()
        reported = view(pos=(0.02, -0.018, 1.31), yaw=math.radians(1.4),
                        pitch=math.radians(0.35), roll=math.radians(1))
        for width, expected in ((0.75, "product"), (0.24, "blocked")):
            with self.subTest(width=width):
                shelf = slot(size=(width, 0.60))
                refs = references([shelf])
                image = draw(actual, [(shelf, RED)])
                self.assertEqual(look.read(image, actual, [shelf], refs, wobble=0),
                                 {"target": "product"})
                self.assertEqual(look.read(image, reported, [shelf], refs, wobble=0),
                                 {"target": "product"})
                self.assertEqual(look.read(image, reported, [shelf], refs), {"target": expected})

    def test_unit_large_reported_pose_error_can_put_a_visible_slot_behind_camera(self):
        camera = view()
        shelf = slot()
        refs = references([shelf])
        image = draw(camera, [(shelf, RED)])
        self.assertEqual(look.read(image, camera, [shelf], refs), {"target": "product"})
        wrong_pose = view(pos=(0.35, 0.20, 1.10), yaw=math.pi / 2 + 0.50)
        self.assertEqual(look.read(image, wrong_pose, [shelf], refs), {"target": "blocked"})

    def test_unit_look_calls_preserve_views_slots_refs_and_pixels(self):
        camera = view(yaw=0.04)
        shelves = [slot("b", pos=(2, 0.5, 1.3)), slot("a", pos=(2, -0.5, 1.3))]
        refs = references(shelves)
        full, empty = solid(RED), solid(GREEN)
        inputs = deepcopy((camera, shelves, refs, full.size, full.rows, empty.size, empty.rows))
        look.project(camera, full.size, shelves[0]["pos"])
        look.sample(full, camera, shelves[0])
        look.learn(full, empty, camera, shelves)
        look.read(full, camera, shelves, refs)
        self.assertEqual((camera, shelves, refs, full.size, full.rows, empty.size, empty.rows),
                         inputs)

    def test_prop_projection_invariant_under_translation_and_radial_scaling(self):
        rng = random.Random(649991)
        for case in range(220):
            with self.subTest(case=case):
                origin = [rng.uniform(-4, 4) for _ in range(3)]
                camera = view(origin, rng.uniform(-0.5, 0.5), rng.uniform(-0.4, 0.4),
                              vfov=rng.uniform(0.4, 2.5), roll=rng.uniform(-1, 1))
                offset = (rng.uniform(1, 6), rng.uniform(-0.4, 0.4), rng.uniform(-0.4, 0.4))
                point = tuple(a + b for a, b in zip(origin, offset))
                move = [rng.uniform(-5, 5) for _ in range(3)]
                shifted = dict(camera, pos=[a + b for a, b in zip(origin, move)])
                scale = rng.uniform(0.25, 3)
                translated_scaled = tuple(a + scale * b for a, b in zip(shifted["pos"], offset))
                original = look.project(camera, SIZE, point)
                result = look.project(shifted, SIZE, translated_scaled)
                self.assertIsNotNone(original)
                self.assertIsNotNone(result)
                self.assertLess(math.dist(original, result), 1e-8)

    def test_diff_projection_matches_inverse_rotations_and_pinhole(self):
        rng = random.Random(71954)
        for case in range(100):
            with self.subTest(case=case):
                size = (rng.randint(85, 160), rng.randint(51, 90))
                centre = self.principal_point(size)
                camera = view([rng.uniform(-3, 3) for _ in range(3)],
                              rng.uniform(-math.pi, math.pi), rng.uniform(-1.15, 1.15),
                              rng.uniform(0.4, 2.6), roll=rng.uniform(-1.4, 1.4))
                point = [a + rng.uniform(-3, 3) for a in camera["pos"]]
                expected = reference_projection_delta(camera, size, point)
                actual = look.project(camera, size, point)
                if expected is None:
                    self.assertIsNone(actual)
                else:
                    self.assertIsNotNone(actual)
                    self.assertLess(math.dist(actual, [a + b for a, b in zip(centre, expected)]),
                                    1e-8)

    def test_diff_read_matches_reference_grid_and_votes(self):
        rng = random.Random(58229)
        centre = self.principal_point()
        camera = view()
        shelf = slot(size=(1.63, 1.27))
        images = []
        for rgb in (RED, GREEN, BLUE):
            other = [value for value in (RED, GREEN, BLUE) if value != rgb]
            images.append(FakeImage(SIZE, lambda x, y: rgb if rng.random() < 0.72
                                    else rng.choice(other)))
        refs = references([shelf])
        for case in range(72):
            photo_view = dict(camera, yaw=rng.uniform(-0.38, 0.38),
                              pitch=rng.uniform(-0.33, 0.33), roll=rng.uniform(-0.15, 0.15))
            wobble = rng.choice((0, 0.015, 0.05, 0.1))
            image = images[case % len(images)]
            expected = reference_read(image, photo_view, shelf, refs["target"], centre, wobble)
            with self.subTest(case=case, expected=expected):
                self.assertEqual(look.read(image, photo_view, [shelf], refs, wobble=wobble),
                                 {"target": expected})
