"""Check a shelf in a Cyberwave MuJoCo simulation, and keep the photos.

    python simulate.py examples/three-doubts ENVIRONMENT_ID saved-run --spend-credits

The environment needs a Unitree Go2 named "dog" and a camera named "ceiling-cam". The key is read
from CYBERWAVE_API_KEY. A simulation uses Cyberwave credits. The program tries to stop it at the end, also
after an error, and asks Cyberwave to end it after --limit seconds in any case. If the robot does
not stand up, after a confirmed stop it is started once more, with the same limit. Run restock.py
on the saved folder to repeat the check without a robot.
"""

import argparse
import functools
import io
import json
import os
import pathlib
import shutil
import signal
import sys
import time

from PIL import Image

import live
import patrol
import restock


HTTP_TIMEOUT = 10


class NotStanding(RuntimeError):
    """The robot did not stand up after the simulation started."""


class Recorder:
    """Save every photo that patrol.run asks for, in the form restock.py reads."""

    def __init__(self, world, folder):
        self.world, self.folder, self.photos = world, folder, {}

    def _keep(self, name, photo):
        if photo is not None:
            image, view = photo[0].convert("RGB"), photo[1]
            photo = image, {key: view[key] for key in ("pos", "yaw", "pitch", "roll", "vfov") if key in view}
            image.save(self.folder / f"{name}.png")
            photos = {**self.photos, name: {"file": f"{name}.png", "view": photo[1]}}
            pending = self.folder / "photos.json.tmp"
            pending.write_text(json.dumps(photos, indent=1) + "\n", encoding="utf-8")
            pending.replace(self.folder / "photos.json")
            self.photos = photos
        return photo

    def camera_photo(self):
        return self._keep("camera", self.world.camera_photo())

    def visit(self, viewpoint):
        return self._keep(viewpoint["id"], self.world.visit(viewpoint))


def wake(dog, limit=140, clock=time.monotonic, sleep=time.sleep):
    """Attach the walking policy and wait until the robot stands."""
    deadline = clock() + limit
    while clock() < deadline:
        dog.policy.ensure_attached()
        for _ in range(20):
            if clock() >= deadline:
                break
            sleep(2)
            pose = dog.get_pose()
            if pose and pose["position"]["z"] > 0.2:
                return
    raise NotStanding("The robot did not stand up.")


STOP_WARNING = "The simulation may still be running and using credits. Stop it in Cyberwave."


def stop(simulation, tries=3, sleep=time.sleep):
    """Return whether the server reported a terminal state."""
    confirmed = False
    errors = []
    try:
        for _ in range(tries):
            try:
                simulation.stop()
            except Exception as error:
                errors.append(f"Stop request failed: {type(error).__name__}")
            sleep(2)
            try:
                status = simulation.refresh()
                # SDK 0.7.8 can set status to "stopped" when neither endpoint knows the run.
                if status.is_terminal and status.raw.get("status") == status.status:
                    confirmed = True
                    break
            except Exception as error:
                errors.append(f"Stop status check failed: {type(error).__name__}")
        return confirmed
    finally:
        if not confirmed:
            for error in errors:
                print(error, file=sys.stderr)
            print(STOP_WARNING, file=sys.stderr)


def photograph(client, twin, sensor, *, timeout=HTTP_TIMEOUT):
    """Return the newest photo from the twin's camera and the number the simulation gave it, or None."""
    try:
        data, about = client.twins.get_latest_frame(
            twin.uuid, sensor_id=sensor, source_type="sim", return_headers=True,
            _request_timeout=min(timeout, HTTP_TIMEOUT))
    except Exception:  # no photo yet, or the service did not answer
        return None
    return Image.open(io.BytesIO(data)).convert("RGB"), about["generation"]


def simulate(client, environment, folder, out, limit=400, pause=30, sleep=time.sleep):
    """Start the simulation, run the check, stop the simulation, and return the result."""
    scene, colours = restock.load(folder)
    dog = client.twin("unitree/go2", environment_id=environment, name="dog")
    camera = client.twin("cyberwave/standard-cam", environment_id=environment, name="ceiling-cam")
    out.mkdir(parents=True)
    for name in ("shelf", "stock", "colours"):
        shutil.copy(folder / f"{name}.json", out)
    for last_try in (False, True):
        simulation, confirmed = None, False
        try:
            simulation = client.environments.simulations.start(environment, backend="mujoco", duration=limit)
            simulation.wait_until_active(timeout=120)
            client.mqtt.connect()
            wake(dog)
            world = live.LiveWorld(dog, camera, scene["camera"], functools.partial(photograph, client))
            return patrol.run(scene, colours, Recorder(world, out))
        except NotStanding:
            if last_try:
                raise
        finally:
            if simulation is None:
                # The server may have accepted start before we lost the reply.
                print(STOP_WARNING, file=sys.stderr)
            else:
                confirmed = stop(simulation, sleep=sleep)
        if not confirmed:
            raise RuntimeError("Cannot safely restart the simulation.")
        sleep(pause)


def main(argv=None):
    parser = argparse.ArgumentParser(description="Check a shelf in a Cyberwave MuJoCo simulation.")
    parser.add_argument("folder", type=pathlib.Path, help="folder with shelf.json, stock.json and colours.json")
    parser.add_argument("environment", help="ID of the Cyberwave environment")
    parser.add_argument("out", type=pathlib.Path, help="new folder for the photos")
    parser.add_argument("--limit", type=int, default=400, help="longest run in seconds (default 400)")
    parser.add_argument("--spend-credits", action="store_true", required=True, help="agree to use credits")
    options = parser.parse_args(argv)
    if options.limit < 1:
        parser.error("--limit must be at least 1.")
    if options.out.exists():
        parser.error(f"{options.out} already exists.")
    if not os.environ.get("CYBERWAVE_API_KEY"):
        parser.error("CYBERWAVE_API_KEY is not set.")
    try:
        restock.load(options.folder)
    except Exception as error:
        print(json.dumps({"error": f"{type(error).__name__}: {error}"}))
        return 2
    from cyberwave import Cyberwave

    # Ending the process politely must also stop the simulation.
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(143))
    # Use the simulation transport without affect("simulation"), which can start another run.
    client = Cyberwave(api_key=os.environ["CYBERWAVE_API_KEY"], mode="playground", source_type="sim", timeout=HTTP_TIMEOUT)
    try:
        result = simulate(client, options.environment, options.folder, options.out, options.limit)
    finally:
        client.disconnect()
    print(json.dumps(result, indent=2))
    return 3 if result["unknown"] else 0


if __name__ == "__main__":
    sys.exit(main())
