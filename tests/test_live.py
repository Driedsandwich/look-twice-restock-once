import itertools
import math
import unittest
from types import SimpleNamespace

import live
import look

EYE = {"forward": 0.3, "up": 0.1, "pitch": 0.0, "vfov": 1.0}
SPOT = {"id": "left", "x": 2.0, "y": 1.0, "yaw": 0.5}


def quaternion(yaw=0.0, pitch=0.0, roll=0.0):
    """Turn by yaw, then nose up by pitch, then right side down by roll."""
    def times(a, b):
        (w, x, y, z), (p, q, r, s) = a, b
        return (w*p - x*q - y*r - z*s, w*q + x*p + y*s - z*r, w*r - x*s + y*p + z*q, w*s + x*r - y*q + z*p)
    turn = (math.cos(yaw / 2), 0, 0, math.sin(yaw / 2))
    nose = (math.cos(pitch / 2), 0, -math.sin(pitch / 2), 0)
    lean = (math.cos(roll / 2), math.sin(roll / 2), 0, 0)
    return dict(zip("wxyz", times(times(turn, nose), lean)))


def pose(x, y, **angles):
    return {"position": {"x": x, "y": y, "z": 0.3}, "rotation": quaternion(**angles)}


class Dog:
    """Walks through the given poses, one per clock tick of `step` seconds."""

    def __init__(self, poses, image="photo", step=1.0):
        self.poses, self.image, self.step, self.now, self.sent, self.asked = poses, image, step, 0.0, [], set()
        self.locomotion = SimpleNamespace(stop=lambda: self.sent.append("stop"))

    def publish_command(self, name, data):
        self.sent.append(name)

    def get_pose(self):
        return self.poses[min(int(self.now / self.step), len(self.poses) - 1)]

    def sleep(self, seconds):
        self.now += seconds


class Walker(Dog):
    """Moves as the simulated Go2 did: about 30 degrees or 0.17 m each second.

    When it turns "on the spot" it walks an arc with the radius creep.
    """

    def __init__(self, x, y, yaw, creep=.13):
        super().__init__([])
        self.creep = creep
        self.x, self.y, self.yaw, self.moving = x, y, yaw, None
        self.locomotion = SimpleNamespace(stop=lambda: setattr(self, "moving", None))

    def publish_command(self, name, data):
        self.sent.append(name)
        self.moving = name

    def get_pose(self):
        return pose(self.x, self.y, yaw=self.yaw)

    def sleep(self, seconds):
        super().sleep(seconds)
        turn = {"turn_left": 1, "turn_right": -1}.get(self.moving, 0)
        speed = 0.17 if self.moving == "move_forward" else self.creep * math.radians(31) * abs(turn)
        self.yaw += turn * math.radians(31) * seconds
        self.x += speed * math.cos(self.yaw) * seconds
        self.y += speed * math.sin(self.yaw) * seconds


class LateWalker(Walker):
    """Moves as the simulated Go2 did when it was measured more closely.

    It obeys each command, also "stop", lag seconds late. When it stands, a turn that is
    stopped within 0.3 seconds does not move it at all.
    """

    def __init__(self, x, y, yaw, lag):
        super().__init__(x, y, yaw)
        self.lag, self.waiting = lag, []
        self.locomotion = SimpleNamespace(stop=lambda: self.waiting.append((self.now + self.lag, None)))

    def publish_command(self, name, data):
        self.sent.append(name)
        self.waiting.append((self.now + self.lag, name))

    def sleep(self, seconds):
        for _ in range(round(seconds / .05)):
            while self.waiting and self.waiting[0][0] <= self.now:
                since, name = self.waiting.pop(0)
                until = next((at for at, other in self.waiting if other != name), math.inf)
                if self.moving or until - since > .3:
                    self.moving = name
            super().sleep(.05)


def world(dog, numbers=None, **options):
    numbers = numbers or itertools.count()

    def photograph(twin, sensor, *, timeout):
        dog.asked.add((twin, sensor))
        image = "ceiling" if twin == "camera" else dog.image
        return None if image is None else (image, next(numbers))
    return live.LiveWorld(dog, "camera", {"v": 1}, photograph, EYE,
                          clock=lambda: dog.now, sleep=dog.sleep, **options)


class EyeViewTests(unittest.TestCase):
    def test_angles_come_back(self):
        for yaw, pitch, roll in ((0, 0, 0), (3, 0, 0), (-2, .2, 0), (.5, -.3, .4), (1, .1, -.2)):
            with self.subTest(yaw=yaw, pitch=pitch, roll=roll):
                seen = live.eye_view(pose(1, 2, yaw=yaw, pitch=pitch, roll=roll), EYE)
                for key, value in (("yaw", yaw), ("pitch", pitch), ("roll", roll)):
                    self.assertAlmostEqual(seen[key], value)

    def test_the_camera_sits_ahead_of_the_body(self):
        seen = live.eye_view(pose(1, 2, yaw=math.pi / 2), EYE)
        for got, want in zip(seen["pos"], (1, 2.3, 0.4)):
            self.assertAlmostEqual(got, want)

    def test_mount_pitch_adds_to_body_pitch(self):
        self.assertAlmostEqual(live.eye_view(pose(0, 0, pitch=.1), {**EYE, "pitch": .2})["pitch"], .3)

    def test_look_agrees_on_the_directions(self):
        level = {**EYE, "forward": 0, "up": 0}
        centre = look.project(live.eye_view(pose(0, 0), level), (101, 101), (4, 0, .3))
        self.assertAlmostEqual(centre[0], 50)
        self.assertAlmostEqual(centre[1], 50)
        # Turning left moves things right; nose up moves them down; right side down lifts the right.
        self.assertGreater(look.project(live.eye_view(pose(0, 0, yaw=.1), level), (101, 101), (4, 0, .3))[0], 50)
        self.assertGreater(look.project(live.eye_view(pose(0, 0, pitch=.1), level), (101, 101), (4, 0, .3))[1], 50)
        self.assertLess(look.project(live.eye_view(pose(0, 0, roll=.1), level), (101, 101), (4, -1, .3))[1], 50)

    def test_scaled_quaternion_is_accepted_and_zero_is_not(self):
        twice = pose(0, 0, yaw=.4)
        twice["rotation"] = {key: 2 * value for key, value in twice["rotation"].items()}
        self.assertAlmostEqual(live.eye_view(twice, EYE)["yaw"], .4)
        with self.assertRaises(ValueError):
            live.eye_view({"position": twice["position"], "rotation": dict.fromkeys("wxyz", 0)}, EYE)


class VisitTests(unittest.TestCase):
    def test_photo_uses_the_pose_the_robot_really_had(self):
        dog = Dog([None, pose(0, 0), pose(1, .5), pose(2.1, 1.1, yaw=.55)])
        image, view = world(dog).visit(SPOT)
        self.assertEqual((image, dog.asked), ("photo", {(dog, "front_camera")}))
        self.assertEqual(dog.sent[-1], "stop")
        self.assertAlmostEqual(view["yaw"], .55)
        self.assertAlmostEqual(view["pos"][0], 2.1 + .3 * math.cos(.55))

    def test_too_far_or_facing_away_is_not_an_arrival(self):
        for there in (pose(1.4, 1, yaw=.5), pose(2, 1, yaw=1.2), None):
            with self.subTest(pose=there):
                self.assertIsNone(world(Dog([there])).visit(SPOT))

    def test_facing_is_compared_across_the_back(self):
        dog = Dog([pose(2, 1, yaw=-3.1)])
        self.assertIsNotNone(world(dog).visit({**SPOT, "yaw": 3.1}))

    def test_waits_until_the_robot_stands_still(self):
        for moving in ([pose(1.8 + i / 40, 1, yaw=.5) for i in range(8)], [pose(2, 1, yaw=.3 + i / 40) for i in range(8)]):
            dog = Dog(moving)
            _, view = world(dog).visit(SPOT)
            self.assertAlmostEqual(view["yaw"], moving[-1] and live.eye_view(moving[-1], EYE)["yaw"])
            self.assertGreaterEqual(dog.now, 7)

    def test_arriving_without_a_photo_is_an_error_not_a_missed_stop(self):
        with self.assertRaisesRegex(RuntimeError, "left"):
            world(Dog([pose(2, 1, yaw=.5)], image=None)).visit(SPOT)

    def test_a_place_farther_off_will_do_only_when_time_is_short(self):
        there, live_world = pose(2.4, 1, yaw=.5), world(Dog([]))
        for late, arrived in ((False, False), (True, True)):
            command, near = live_world._next_command(there, SPOT, 0, False, late, 0)
            self.assertEqual((command is None, near), (arrived, arrived))

    def test_a_photo_from_an_earlier_run_is_not_used(self):
        # Cyberwave has a second, faster count (401), and keeps the last photo of an earlier run (18).
        for first in ([401, 108, 111], [108, 401, 111], [108, 111, 18], [401, 401, 401], [5, 5, 6], [5, 6, 6], [None, 1, 2]):
            with self.subTest(first=first):
                dog = Dog([pose(2, 1, yaw=.5)])
                self.assertIsNotNone(world(dog, iter(first + [113, 115, 117])).visit(SPOT))
                self.assertEqual(dog.now, 6)
        for forever in (7, None):
            with self.subTest(forever=forever), self.assertRaisesRegex(RuntimeError, "steady"):
                world(Dog([pose(2, 1, yaw=.5)]), itertools.repeat(forever)).visit(SPOT)

    def test_gives_up_near_the_time_limit(self):
        dog = Dog([pose(0, 0)])
        world(dog, timeout=10).visit(SPOT)
        self.assertLessEqual(dog.now, 12)


class WalkTests(unittest.TestCase):
    def test_walks_there_from_any_side_and_faces_the_right_way(self):
        starts = (2, 2.4, -1.6), (3.2, .2, 0), (.9, 1, 3.1)
        for (x, y, yaw), creep in itertools.product(starts, (.08, .13, .2, .3)):
            with self.subTest(start=(x, y, yaw), creep=creep):
                dog = Walker(x, y, yaw, creep)
                photo = world(dog).visit(SPOT)
                self.assertIsNotNone(photo)
                self.assertLessEqual(math.hypot(dog.x - 2, dog.y - 1), .25)
                self.assertLess(dog.now, 45)
                self.assertLessEqual(abs(math.remainder(dog.yaw - .5, math.tau)), math.radians(8))
                self.assertIsNone(dog.moving)

    def test_turning_near_the_viewpoint_may_leave_it_a_little_off(self):
        # From this close, the arc of a turn is as wide as the way to go.
        for (x, y, yaw), creep in itertools.product(((2, 1, -2.6), (2.35, 1, .5), (2, .7, .5)), (.08, .13, .2)):
            with self.subTest(start=(x, y, yaw), creep=creep):
                dog = Walker(x, y, yaw, creep)
                self.assertIsNotNone(world(dog).visit(SPOT))
                self.assertLessEqual(math.hypot(dog.x - 2, dog.y - 1), .5)

    def test_a_robot_that_obeys_late_does_not_swing_from_side_to_side(self):
        for yaw, lag in itertools.product((-2.6, -1, .1, 1.2, 3), (.2, .35, .45)):
            with self.subTest(yaw=yaw, lag=lag):
                dog = LateWalker(.5, 1.3, yaw, lag)
                self.assertIsNotNone(world(dog).visit(SPOT))
                self.assertLess(dog.now, 45)
                self.assertLessEqual(math.hypot(dog.x - 2, dog.y - 1), .25)

    def test_already_there_does_not_walk(self):
        dog = Walker(2.2, 1, .4)
        self.assertIsNotNone(world(dog).visit(SPOT))
        self.assertEqual(dog.sent, [])

    def test_turns_the_short_way(self):
        for yaw, first in ((.5 + 1, "turn_right"), (.5 - 1, "turn_left"), (.5 + 4, "turn_left")):
            dog = Walker(2, 1, yaw)
            world(dog).visit(SPOT)
            self.assertEqual(dog.sent[0], first)

    def test_the_robot_is_stopped_when_its_pose_is_lost(self):
        dog = Walker(0, 1, 0)
        get = dog.get_pose

        def lost():
            if dog.moving:
                raise OSError("pose lost")
            return get()
        dog.get_pose = lost
        with self.assertRaisesRegex(OSError, "pose lost"):
            world(dog).visit(SPOT)
        self.assertEqual((dog.sent, dog.moving), (["move_forward"], None))

    def test_a_blocked_robot_is_stopped_and_reported_as_not_arrived(self):
        dog = Walker(0, 1, 0)
        dog.sleep = lambda seconds: setattr(dog, "now", dog.now + seconds)
        self.assertIsNone(world(dog).visit(SPOT))
        self.assertIsNone(dog.moving)


class CameraTests(unittest.TestCase):
    def test_fixed_camera(self):
        fixed = world(Dog([None]))
        self.assertEqual(fixed.camera_photo(), ("ceiling", {"v": 1}))
        for numbers in (itertools.repeat(272), itertools.repeat(None)):
            with self.assertRaisesRegex(RuntimeError, "no new photo"):
                world(Dog([None]), numbers).camera_photo()


if __name__ == "__main__":
    unittest.main()
