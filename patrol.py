"""Send a robot to look at the shelf slots that the fixed camera cannot read."""

import sys

import look
import stops


def validate(scene):
    """Raise SceneError if the scene cannot be patrolled."""
    stops.validate_scene(scene)

    def number(value):
        return type(value) in (int, float) and abs(value) <= sys.float_info.max

    for index, slot in enumerate(scene["slots"]):
        size = slot.get("size")
        if not (isinstance(size, list) and len(size) == 2 and all(number(v) and v > 0 for v in size)):
            raise stops.SceneError(f"slots[{index}].size must be two numbers greater than zero.")
        if not number(slot.get("facing")):
            raise stops.SceneError(f"slots[{index}].facing must be a finite number.")


def _next_stop(scene, start, tried, todo):
    """Return the viewpoint to try next, or None when nothing new can be seen."""
    remaining = {
        **scene,
        "viewpoints": [view for view in scene["viewpoints"] if view["id"] not in tried],
        "robot": {**scene["robot"], "start": start},
    }
    planned = stops.plan(remaining, todo)["stops"]
    return planned[0]["viewpoint"] if planned else None


def run(scene, refs, world, max_stops=10):
    """Read the shelf, visit what the camera cannot read, and report what to restock."""
    validate(scene)
    if type(max_stops) is not int or max_stops < 0:
        raise ValueError("max_stops must be an integer of at least 0.")

    slots = {slot["id"]: slot for slot in sorted(scene["slots"], key=lambda slot: slot["id"])}
    status = dict.fromkeys(slots, "unknown")
    evidence = dict.fromkeys(slots)
    todo = set(slots)

    def settle(photo, known, source, stocked, **options):
        """Record every to-do slot this photo answers and return their ids."""
        image, view = photo
        found = look.read(image, view, [slots[name] for name in sorted(todo)], known, **options)
        settled = sorted(name for name, seen in found.items() if seen != "blocked")
        for name in settled:
            status[name] = stocked if found[name] == "product" else "empty"
            evidence[name] = source
        todo.difference_update(settled)
        return settled

    # The fixed camera has not moved since its colours were learned, so its aim needs no slack.
    settle(world.camera_photo(), refs["camera"], "camera", "present", wobble=0)

    viewpoints = {view["id"]: view for view in scene["viewpoints"]}
    start, visits, tried = scene["robot"]["start"], [], set()
    while todo and len(visits) < max_stops:
        stop = _next_stop(scene, start, tried, todo)
        if stop is None:
            break
        tried.add(stop)
        photo = world.visit(viewpoints[stop])
        settled = []
        if photo is not None:
            start = [viewpoints[stop]["x"], viewpoints[stop]["y"]]
            settled = settle(photo, refs["views"].get(stop, {}), stop, "hidden")
        visits.append({"viewpoint": stop, "arrived": photo is not None, "settled": settled})

    def having(value):
        return [name for name in slots if status[name] == value]

    return {
        "slots": status,
        "evidence": evidence,
        "restock": [{"slot": name, "sku": slots[name]["sku"]} for name in having("empty")],
        "false_alarms_avoided": having("hidden"),
        "unknown": having("unknown"),
        "visits": visits,
        "camera_only_alerts": [name for name in slots if status[name] != "present"],
    }
