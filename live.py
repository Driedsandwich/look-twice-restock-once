"""Let patrol.run use a Cyberwave simulation: one fixed camera and one walking robot."""

import math
import time


def _rotate(quaternion, vector):
    w, x, y, z = quaternion
    a, b, c = vector
    return (
        (1 - 2 * (y * y + z * z)) * a + 2 * (x * y - w * z) * b + 2 * (x * z + w * y) * c,
        2 * (x * y + w * z) * a + (1 - 2 * (x * x + z * z)) * b + 2 * (y * z - w * x) * c,
        2 * (x * z - w * y) * a + 2 * (y * z + w * x) * b + (1 - 2 * (x * x + y * y)) * c,
    )


def eye_view(pose, eye):
    """Return the camera view for a robot pose.

    eye describes the robot's camera: forward and up (metres from the body centre),
    pitch (radians, up is positive) and vfov (radians).
    """
    rotation = [pose["rotation"][key] for key in "wxyz"]
    length = math.hypot(*rotation)
    if length < 1e-6:
        raise ValueError("The pose has no usable rotation.")
    rotation = [value / length for value in rotation]
    offset = _rotate(rotation, (eye["forward"], 0, eye["up"]))
    sine, cosine = math.sin(eye["pitch"]), math.cos(eye["pitch"])
    ahead = _rotate(rotation, (cosine, 0, sine))
    left = _rotate(rotation, (0, 1, 0))
    top = _rotate(rotation, (-sine, 0, cosine))
    return {
        "pos": [pose["position"][key] + shift for key, shift in zip("xyz", offset)],
        "yaw": math.atan2(ahead[1], ahead[0]),
        "pitch": math.asin(max(-1.0, min(1.0, ahead[2]))),
        "roll": math.atan2(left[2], top[2]),
        "vfov": eye["vfov"],
    }


def _moved(before, after):
    """Return how far (metres) and how much (radians) the robot moved between two poses."""
    distance = math.dist([before["position"][k] for k in "xyz"], [after["position"][k] for k in "xyz"])
    a, b = ([pose["rotation"][k] for k in "wxyz"] for pose in (before, after))
    dot = abs(sum(p * q for p, q in zip(a, b))) / (math.hypot(*a) * math.hypot(*b))
    return distance, 2 * math.acos(min(1.0, dot))


# The Go2's front camera in the Cyberwave catalogue, measured from the body centre.
GO2_EYE = {"forward": 0.33, "up": 0.04, "pitch": 0.0, "vfov": 1.5447}


class LiveWorld:
    """Take the photos patrol.run asks for.

    reach (metres) and turn (radians) say how close to a viewpoint counts as arrived. The robot
    walks there again if it stopped farther away. When half of timeout is gone, twice the reach
    is accepted: a photo from a worse place is better than none, because it is always read with
    the pose the robot really had. creep is the radius of the arc the robot makes when it turns
    "on the spot". settle is how long it must stand still before a photo. The robot walks straight
    at a viewpoint: it does not plan a way around things.

    photograph(twin, sensor, timeout=seconds) returns the newest photo and its number, or None.
    Cyberwave can return a cached photo with an old number. A photo counts only if its number
    lies between the numbers of the photos requested before and after it.
    """

    def __init__(self, dog, camera, camera_view, photograph, eye=GO2_EYE, *, sensor="front_camera", reach=0.25,
                 turn=math.radians(8), coast=math.radians(15), creep=0.2,
                 settle=2.0, timeout=90.0, clock=time.monotonic, sleep=time.sleep):
        self.dog, self.camera, self.camera_view, self.eye = dog, camera, camera_view, eye
        self.sensor, self.reach, self.turn, self.coast, self.creep = sensor, reach, turn, coast, creep
        self.settle, self.timeout, self.clock, self.sleep = settle, timeout, clock, sleep
        self.photograph = photograph

    def camera_photo(self):
        deadline = self.clock() + self.timeout
        while self.clock() < deadline:
            image = self._new_photo(self.camera, None, deadline)
            if image is not None and self.clock() < deadline:
                return image, self.camera_view
        raise RuntimeError("The fixed camera gave no new photo.")

    def _new_photo(self, twin, sensor, deadline):
        """Return a photo made during this call, or None."""
        shots = []
        for pause in (self.settle, self.settle / 2, 0):
            remaining = deadline - self.clock()
            if remaining <= 0:
                return None
            shots.append(self.photograph(twin, sensor, timeout=remaining))
            remaining = deadline - self.clock()
            if remaining <= 0:
                return None
            if pause:
                self.sleep(min(pause, remaining))
        if None in shots or None in [number for _, number in shots]:
            return None
        (_, before), (image, number), (_, after) = shots
        return image if before < number < after else None

    def _aim(self, x, y, viewpoint):
        """Return the spot to walk to, so that the last turn carries the robot to the viewpoint."""
        heading = math.atan2(viewpoint["y"] - y, viewpoint["x"] - x)
        side = math.copysign(self.creep, math.remainder(viewpoint["yaw"] - heading, math.tau))
        return (viewpoint["x"] - side * (math.sin(viewpoint["yaw"]) - math.sin(heading)),
                viewpoint["y"] - side * (math.cos(heading) - math.cos(viewpoint["yaw"])))

    def _next_command(self, pose, viewpoint, walking, facing, late, turning):
        """Return the command that brings the robot closer, or None if it is there.

        walking says what the robot has done since it last stood still: 0 nothing, 1 turned,
        2 stepped forward. facing says it reached the place and is turning to look the right way.
        turning counts the turn commands since it last did something else.
        """
        x, y = pose["position"]["x"], pose["position"]["y"]
        yaw = eye_view(pose, {"forward": 0, "up": 0, "pitch": 0, "vfov": 1})["yaw"]
        place = viewpoint["x"], viewpoint["y"]
        goal = place if late else self._aim(x, y, viewpoint)
        heading, left = math.atan2(goal[1] - y, goal[0] - x), math.dist((x, y), goal)
        if facing:
            near = True
        elif walking:
            # Close by, a goal that is no longer ahead has been passed. Turning back would circle it.
            passed = walking == 2 and left <= self.reach and abs(math.remainder(heading - yaw, math.tau)) > math.pi / 3
            near = passed or left <= self.reach * (1 if late else 0.5)
        else:
            near = math.dist((x, y), place) <= self.reach * (2 if late else 1)
        error = math.remainder((viewpoint["yaw"] if near else heading) - yaw, math.tau)
        # The robot turns on for a moment after a command ends, so stop a turn early. A standing
        # robot does not move for a single command, so give it at least two.
        early = turning and (walking == 2 or turning > 1)
        if abs(error) > (self.coast if early else self.turn * (0.5 if walking else 1)):
            return ("turn_left" if error > 0 else "turn_right", {"linear_x": 0.0, "angular_z": 0.8}), near
        return (None if near else ("move_forward", {"linear_x": 0.3, "angular_z": 0.0})), near

    def visit(self, viewpoint):
        """Walk to the viewpoint and photograph it. Return None if the robot does not arrive."""
        deadline = self.clock() + self.timeout
        walking, facing, arrived, turning = 0, False, False, 0
        try:
            while self.clock() < deadline:
                before = self.dog.get_pose()
                if self.clock() >= deadline:
                    break
                if not before and walking:
                    self.dog.locomotion.stop()
                    walking, facing, turning = 0, False, 0
                if before:
                    late = self.clock() > deadline - self.timeout / 2
                    command, facing = self._next_command(before, viewpoint, walking, facing, late, turning)
                if not before or command:
                    if before:
                        walking = 2 if command[0] == "move_forward" else walking or 1
                        turning = 0 if command[0] == "move_forward" else turning + 1
                        self.dog.publish_command(*command)
                    self.sleep(0.2)
                    continue
                if walking:
                    # Turning moves the robot a little, so look again at where it stands.
                    self.dog.locomotion.stop()
                    walking, facing, turning = 0, False, 0
                    self.sleep(0.5)
                    continue
                facing, arrived = False, True
                image = self._new_photo(self.dog, self.sensor, deadline)
                if image is None:
                    continue
                if self.clock() >= deadline:
                    break
                after = self.dog.get_pose()
                if self.clock() >= deadline:
                    break
                if not after:
                    continue
                # A photo taken on the move would be read with the wrong pose.
                distance, angle = _moved(before, after)
                if distance <= 0.02 and angle <= math.radians(1):
                    return image, eye_view(after, self.eye)
        finally:
            if walking:
                self.dog.locomotion.stop()
        if arrived:
            raise RuntimeError(f"The robot reached {viewpoint['id']} but gave no steady photo.")
        return None
