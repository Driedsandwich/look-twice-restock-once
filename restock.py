"""Check a shelf from saved photos and print what to restock as JSON.

    python restock.py examples/three-doubts

Exit codes: 0 every slot was read, 3 some slots are unknown, 2 the input is wrong.
"""

import argparse
import json
import math
import pathlib
import re
import sys

import look
import patrol
import stops


def with_stock(shelf, stock):
    """Return the scene: the shelf's geometry joined with the list of what belongs in each slot."""
    stops._object(shelf, "shelf")
    stops._object(stock, "stock")
    slots = [stops._record(slot, f"slots[{i}]") for i, slot in enumerate(stops._list(shelf.get("slots"), "slots"))]
    names = {slot["id"] for slot in slots}
    if names != set(stock):
        raise stops.SceneError(f"The shelf and the stock list disagree about: {sorted(names ^ set(stock))}.")
    return {**shelf, "slots": [{**slot, "sku": stock[slot["id"]]} for slot in slots]}


def check_view(view):
    """Raise SceneError unless the view says where a camera is and how it is aimed."""
    stops._vector(stops._object(view, "The camera view").get("pos"), 3, "The camera view's pos")
    for key in ("yaw", "pitch", "vfov"):
        stops._number(view.get(key), f"The camera view's {key}")
    stops._number(view.get("roll", 0), "The camera view's roll")
    if not 0 < view["vfov"] < math.pi:
        raise stops.SceneError("The camera view's vfov must be between zero and pi.")


def load(folder):
    """Read shelf.json, stock.json and colours.json. Return the scene and the colours, checked."""
    shelf, stock, colours = (json.loads((folder / f"{name}.json").read_text(encoding="utf-8"))
                             for name in ("shelf", "stock", "colours"))
    scene = with_stock(shelf, stock)
    patrol.validate(scene)
    check_view(scene["camera"])
    # Each photo is saved under its viewpoint's id, next to the fixed camera's photo.
    names = [viewpoint["id"].lower() for viewpoint in scene["viewpoints"]]
    if "camera" in names or len(set(names)) < len(names) or not all(re.fullmatch(r"[\w-]+", name) for name in names):
        raise stops.SceneError("Viewpoint ids must be different words of letters, digits, _ and -, and not 'camera'.")
    stops._object(colours, "colours")
    look.check_refs(colours.get("camera"))
    for refs in stops._object(colours.get("views"), "colours.views").values():
        look.check_refs(refs)
    return scene, colours


class SavedWorld:
    """Answer patrol.run with photos saved from an earlier run."""

    def __init__(self, folder, photos):
        self.folder, self.photos = folder, photos

    def _photo(self, name):
        from PIL import Image

        entry = self.photos[name]
        check_view(entry["view"])
        if pathlib.Path(entry["file"]).name != entry["file"] or (self.folder / entry["file"]).is_symlink():
            raise ValueError(f"The photo of {name!r} must be a file in the same folder.")
        with Image.open(self.folder / entry["file"]) as image:
            return image.convert("RGB"), entry["view"]

    def camera_photo(self):
        return self._photo("camera")

    def visit(self, viewpoint):
        if viewpoint["id"] not in self.photos:
            return None
        return self._photo(viewpoint["id"])


def replay(folder):
    """Run the whole check on a folder of saved photos."""
    folder = pathlib.Path(folder)
    scene, colours = load(folder)
    photos = json.loads((folder / "photos.json").read_text(encoding="utf-8"))
    return patrol.run(scene, colours, SavedWorld(folder, stops._object(photos, "photos")))


def main(argv=None):
    parser = argparse.ArgumentParser(description="Check a shelf from saved photos and print JSON.")
    parser.add_argument("folder", help="folder with shelf.json, stock.json, colours.json, photos.json and the photos")
    folder = parser.parse_args(argv).folder
    try:
        result = replay(folder)
    except Exception as error:  # whatever is wrong with the files, the caller gets one JSON object
        print(json.dumps({"error": f"{type(error).__name__}: {error}"}))
        return 2
    print(json.dumps(result, indent=2))
    return 3 if result["unknown"] else 0


if __name__ == "__main__":
    sys.exit(main())
