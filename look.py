"""Read shelf slots from a photo by comparing each slot with its stocked and empty colours."""

import math
import sys
from statistics import median

NEAR = 0.05           # metres; closer points cannot be projected
CENTRAL = 0.70        # share of the slot face that is sampled
MATCH = 0.45          # a point farther than this from both colours votes for neither
AGREE = 0.60          # share of points needed to name what is in the slot
SEPARATION = 0.15     # the stocked and empty colours must differ by at least this


class LookError(ValueError):
    """A slot cannot be read by colour."""


def _axes(view):
    """Return the camera's forward, right and up directions in the world."""
    yaw, pitch, roll = view["yaw"], view["pitch"], view.get("roll", 0)
    forward = (math.cos(pitch) * math.cos(yaw), math.cos(pitch) * math.sin(yaw), math.sin(pitch))
    level_right = (math.sin(yaw), -math.cos(yaw), 0.0)
    level_up = (-math.sin(pitch) * math.cos(yaw), -math.sin(pitch) * math.sin(yaw), math.cos(pitch))
    cos, sin = math.cos(roll), math.sin(roll)
    right = tuple(cos * r - sin * u for r, u in zip(level_right, level_up))
    up = tuple(sin * r + cos * u for r, u in zip(level_right, level_up))
    return forward, right, up


def _projector(view, size):
    forward, right, up = _axes(view)
    width, height = size
    focal = height / (2 * math.tan(view["vfov"] / 2))
    origin = view["pos"]

    def project_point(point):
        offset = [p - o for p, o in zip(point, origin)]
        depth = sum(a * b for a, b in zip(offset, forward))
        if depth < NEAR:
            return None
        across = sum(a * b for a, b in zip(offset, right))
        rise = sum(a * b for a, b in zip(offset, up))
        return (width - 1) / 2 + focal * across / depth, (height - 1) / 2 - focal * rise / depth

    return project_point


def project(view, size, point):
    """Return the pixel position of a world point, or None if it is not in front."""
    return _projector(view, size)(point)


def _colour(pixel):
    """Split a pixel into hue-like shares and a half-weight brightness, to tolerate shadow."""
    red, green, blue = (value / 255 for value in pixel[:3])
    total = red + green + blue
    scale = 3 / (total + 1e-6)
    return red * scale, green * scale, blue * scale, total / 6


def _face(slot, n):
    """Yield an n by n grid over the central part of the slot's front face."""
    x, y, z = slot["pos"]
    width, height = slot["size"]
    side_x, side_y = -math.sin(slot["facing"]), math.cos(slot["facing"])
    steps = [CENTRAL * (index / (n - 1) - 0.5) for index in range(n)]
    for rise in steps:
        for across in steps:
            yield x + side_x * across * width, y + side_y * across * width, z + rise * height


def in_front(slot, place):
    """Return whether the place is on the side that the slot's front faces."""
    x, y = place[0] - slot["pos"][0], place[1] - slot["pos"][1]
    return x * math.cos(slot["facing"]) + y * math.sin(slot["facing"]) > 0


def sample(image, view, slot, n=15):
    """Return the colours on the slot face, or None if the photo does not show all of it."""
    if type(n) is not int or n < 2:
        raise ValueError("n must be an integer of at least 2.")
    if not in_front(slot, view["pos"]):
        return None
    width, height = image.size
    locate = _projector(view, image.size)
    colours = []
    for point in _face(slot, n):
        spot = locate(point)
        if spot is None:
            return None
        x, y = round(spot[0]), round(spot[1])
        if not (0 <= x < width and 0 <= y < height):
            return None
        colours.append(_colour(image.getpixel((x, y))))
    return colours


def _turned(view, wobble):
    """Return the view aimed a little right, as given, and a little left."""
    if type(wobble) not in (int, float) or not 0 <= wobble <= sys.float_info.max:
        raise ValueError("wobble must be a finite number of at least 0.")
    return [{**view, "yaw": view["yaw"] + turn} for turn in ((-wobble, 0, wobble) if wobble else (0,))]


def _steady_colour(image, views, slot):
    """Return the slot's median colour, or None if a small aiming error would change it."""
    samples = [sample(image, view, slot) for view in views]
    if None in samples:
        return None
    colours = [tuple(map(median, zip(*colours))) for colours in samples]
    middle = colours[len(colours) // 2]
    return middle if all(math.dist(colour, middle) < MATCH for colour in colours) else None


def learn(full_image, empty_image, view, slots, empty_view=None, wobble=math.radians(3)):
    """Learn each slot's stocked and empty colour from one photo of each.

    empty_view is where the empty shelf was photographed from, if not from view: a robot does
    not stop at exactly the same place twice. A slot whose colour a small aiming error would
    change is left out, so that the wall beside a shelf is never learned as an empty slot.
    """
    full_views, empty_views = _turned(view, wobble), _turned(empty_view or view, wobble)
    refs = {}
    for slot in slots:
        product = _steady_colour(full_image, full_views, slot)
        bare = _steady_colour(empty_image, empty_views, slot)
        if product is None or bare is None:
            continue
        if math.dist(product, bare) < SEPARATION:
            raise LookError(f"Slot {slot['id']!r} looks the same stocked and empty.")
        refs[slot["id"]] = {"product": product, "empty": bare}
    return refs


def check_refs(refs):
    """Raise LookError unless every slot has two colours that can be told apart."""
    if not isinstance(refs, dict):
        raise LookError("The colours of a photo must be an object.")
    for name, ref in refs.items():
        colours = [ref.get(key) if isinstance(ref, dict) else None for key in ("product", "empty")]
        if not all(isinstance(colour, (list, tuple)) and len(colour) == 4
                   and all(type(v) in (int, float) and abs(v) <= sys.float_info.max for v in colour)
                   for colour in colours):
            raise LookError(f"Slot {name!r} needs a product and an empty colour of four numbers each.")
        if math.dist(*colours) < SEPARATION:
            raise LookError(f"Slot {name!r} looks the same stocked and empty.")


def _read_once(image, view, slot, ref):
    colours = sample(image, view, slot)
    if colours is None:
        return "blocked"
    votes = {"product": 0, "empty": 0}
    for colour in colours:
        to_product, to_empty = math.dist(colour, ref["product"]), math.dist(colour, ref["empty"])
        if min(to_product, to_empty) < MATCH:
            votes["product" if to_product < to_empty else "empty"] += 1
    return next((name for name, count in votes.items() if count >= AGREE * len(colours)), "blocked")


def read(image, view, slots, refs, wobble=math.radians(3)):
    """Name what each slot shows. An answer that a small aiming error would change is "blocked"."""
    views = _turned(view, wobble)
    answers = {}
    for slot in slots:
        if slot["id"] in refs:
            readings = {_read_once(image, turned, slot, refs[slot["id"]]) for turned in views}
            answers[slot["id"]] = readings.pop() if len(readings) == 1 else "blocked"
    return answers
