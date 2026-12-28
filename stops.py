"""Check a shelf scene and choose where a robot should stand to see its slots."""

from fractions import Fraction
import math


_TOLERANCE = 1e-9


class SceneError(ValueError):
    """Invalid scene data or slot reference."""


def _object(value, field):
    if not isinstance(value, dict):
        raise SceneError(f"{field} must be an object.")
    return value


def _list(value, field):
    if not isinstance(value, list):
        raise SceneError(f"{field} must be a list.")
    return value


def _number(value, field):
    if type(value) in (int, float):
        try:
            if math.isfinite(value):
                return value
        except OverflowError:  # an int too large for a float
            pass
    raise SceneError(f"{field} must be a finite number.")


def _vector(value, size, field):
    if not isinstance(value, list) or len(value) != size:
        raise SceneError(f"{field} must be a list of {size} numbers.")
    for index, coordinate in enumerate(value):
        _number(coordinate, f"{field}[{index}]")


def _record(value, field):
    record = _object(value, field)
    identifier = record.get("id")
    if not isinstance(identifier, str) or not identifier:
        raise SceneError(f"{field}.id must be a non-empty string.")
    return record


def _slot(value, field):
    slot = _record(value, field)
    if not isinstance(slot.get("sku"), str):
        raise SceneError(f"{field}.sku must be a string.")
    _vector(slot.get("pos"), 3, f"{field}.pos")
    if "facing" in slot:
        _number(slot["facing"], f"{field}.facing")
    return slot


def _viewpoint(value, field):
    viewpoint = _record(value, field)
    for key in ("x", "y", "yaw"):
        _number(viewpoint.get(key), f"{field}.{key}")
    return viewpoint


def _occluder(value, field):
    box = _record(value, field)
    _vector(box.get("min"), 3, f"{field}.min")
    _vector(box.get("max"), 3, f"{field}.max")
    if any(low > high for low, high in zip(box["min"], box["max"])):
        raise SceneError(f"{field}.min must be at or below max on every axis.")
    return box


def validate_scene(scene):
    """Raise SceneError if any required scene field is invalid."""
    _object(scene, "scene")
    for field, validate in (("slots", _slot), ("occluders", _occluder),
                            ("viewpoints", _viewpoint)):
        records = _list(scene.get(field), field)
        if field == "slots" and not records:
            raise SceneError("slots must not be empty.")
        ids = set()
        for index, record in enumerate(records):
            path = f"{field}[{index}]"
            identifier = validate(record, path)["id"]
            if identifier in ids:
                raise SceneError(f"{path}.id is duplicated: {identifier!r}.")
            ids.add(identifier)

    camera = _object(scene.get("camera"), "camera")
    _vector(camera.get("pos"), 3, "camera.pos")

    robot = _object(scene.get("robot"), "robot")
    _vector(robot.get("start"), 2, "robot.start")
    for field in ("eye_height", "max_range"):
        if _number(robot.get(field), f"robot.{field}") <= 0:
            raise SceneError(f"robot.{field} must be greater than zero.")
    if not 0 < _number(robot.get("hfov"), "robot.hfov") <= math.pi:
        raise SceneError("robot.hfov must be greater than zero and at most pi.")


def line_clear(a, b, occluders):
    """Return whether the closed segment misses every closed box."""
    for box in occluders:
        enter, leave = 0, 1
        for start, end, low, high in zip(a, b, box["min"], box["max"]):
            if max(start, end) < low or min(start, end) > high:
                break
            if start == end:
                continue

            # Intersect the segment parameter intervals using exact endpoints.
            origin = Fraction(start)
            delta = Fraction(end) - origin
            first = (Fraction(low) - origin) / delta
            last = (Fraction(high) - origin) / delta
            enter = max(enter, min(first, last))
            leave = min(leave, max(first, last))
            if enter > leave:
                break
        else:
            return False
    return True


def _offset(a, b):
    return tuple(Fraction(end) - Fraction(start) for start, end in zip(a, b))


def _squared_length(vector):
    return sum(coordinate * coordinate for coordinate in vector)


def _heading(yaw):
    return math.remainder(yaw, math.tau)


def _robot_can_see(scene, viewpoint, slot):
    robot = scene["robot"]
    eye = (viewpoint["x"], viewpoint["y"], robot["eye_height"])
    target = slot["pos"]
    offset = _offset(eye, target)
    limit = Fraction(robot["max_range"]) + Fraction(_TOLERANCE)
    if _squared_length(offset) > limit * limit:
        return False

    dx, dy, _ = offset
    if "facing" in slot and dx * Fraction(math.cos(slot["facing"])) + dy * Fraction(math.sin(slot["facing"])) >= 0:
        return False  # the viewpoint is behind the slot's front
    if dx or dy:
        scale = max(abs(dx), abs(dy))
        bearing = math.atan2(dy / scale, dx / scale)
        difference = math.remainder(bearing - _heading(viewpoint["yaw"]), math.tau)
        if abs(difference) > robot["hfov"] / 2 + _TOLERANCE:
            return False
    return line_clear(eye, target, scene["occluders"])


def robot_can_see(scene, viewpoint, slot):
    """Return whether the given viewpoint can see the slot."""
    validate_scene(scene)
    return _robot_can_see(scene, _viewpoint(viewpoint, "viewpoint"), _slot(slot, "slot"))


def _slots_by_id(scene):
    return {slot["id"]: slot for slot in sorted(scene["slots"], key=lambda slot: slot["id"])}


def _known_id(identifier, records, field):
    if not isinstance(identifier, str):
        raise SceneError(f"{field} must be a string ID.")
    if identifier not in records:
        raise SceneError(f"{field} contains an unknown ID: {identifier!r}.")
    return identifier


def _slot_ids(values, slots, field):
    try:
        iterator = iter(values)
    except TypeError as error:
        raise SceneError(f"{field} must be an iterable of slot IDs.") from error
    return {_known_id(value, slots, field) for value in iterator}


def _plan(scene, slots, remaining):
    locations = {}
    coverage = {}
    for view in scene["viewpoints"]:
        identifier = view["id"]
        locations[identifier] = (view["x"], view["y"])
        coverage[identifier] = {
            slot_id for slot_id in remaining if _robot_can_see(scene, view, slots[slot_id])
        }

    stops = []
    current = scene["robot"]["start"]
    while remaining:
        candidates = []
        for identifier, visible in coverage.items():
            newly_covered = visible & remaining
            if newly_covered:
                distance = _squared_length(_offset(current, locations[identifier]))
                candidates.append((-len(newly_covered), distance, identifier, newly_covered))
        if not candidates:
            break
        _, _, chosen, covered = min(candidates)
        stops.append({"viewpoint": chosen, "slots": sorted(covered)})
        remaining.difference_update(covered)
        current = locations[chosen]
    return {"stops": stops, "unreachable": sorted(remaining)}


def plan(scene, slot_ids):
    """Choose stops greedily by new coverage, travel distance, and viewpoint ID."""
    validate_scene(scene)
    slots = _slots_by_id(scene)
    requested = _slot_ids(slot_ids, slots, "slot_ids")
    return _plan(scene, slots, requested)
