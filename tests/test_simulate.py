import contextlib
import io
import json
import os
import pathlib
import subprocess
import sys
import tempfile
import unittest
from types import SimpleNamespace
from unittest import mock

from PIL import Image

import restock
import simulate

EXAMPLE = pathlib.Path(__file__).resolve().parent.parent / "examples/three-doubts"
STANDING = {"position": {"x": 0, "y": 0, "z": .3}}


class Client:
    """Stands in for the Cyberwave client. No network."""

    def __init__(self):
        self.log = []
        terminal = SimpleNamespace(is_terminal=True, status="stopped", raw={"status": "stopped"})
        run = SimpleNamespace(wait_until_active=lambda timeout: None, stop=lambda: self.log.append("stop"),
                              refresh=lambda: terminal)
        self.environments = SimpleNamespace(simulations=SimpleNamespace(start=lambda *a, **k: self.log.append(k) or run))
        self.mqtt = SimpleNamespace(connect=lambda: None)

    def twin(self, asset, environment_id, name):
        return name

    def affect(self, *args, **kwargs):
        pass


class SimulateTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.out, self.client = pathlib.Path(temporary.name) / "run", Client()

    def run_with(self, world, wake=lambda dog: None):
        with mock.patch.object(simulate, "wake", wake), mock.patch("live.LiveWorld", lambda *args, **options: world):
            return simulate.simulate(self.client, "env", EXAMPLE, self.out, 60, sleep=lambda s: s == 2 or self.client.log.append(s))

    def test_saved_run_repeats_the_same_answer(self):
        saved = restock.SavedWorld(EXAMPLE, json.loads((EXAMPLE / "photos.json").read_text()))
        result = self.run_with(saved)
        self.assertEqual(result, restock.replay(EXAMPLE))
        self.assertEqual(restock.replay(self.out), result)
        self.assertEqual(self.client.log, [{"backend": "mujoco", "duration": 60}, "stop"])

    def test_the_simulation_is_stopped_when_something_fails(self):
        def fall(dog):
            raise RuntimeError("fell")
        with self.assertRaisesRegex(RuntimeError, "fell"):
            self.run_with(None, wake=fall)
        self.assertEqual(self.client.log[-1], "stop")

    def test_a_robot_that_does_not_stand_gets_one_more_try(self):
        saved = restock.SavedWorld(EXAMPLE, json.loads((EXAMPLE / "photos.json").read_text()))
        start = {"backend": "mujoco", "duration": 60}
        tries = iter([simulate.NotStanding("down"), None])

        def wake(dog):
            error = next(tries)
            if error:
                raise error
        self.assertEqual(self.run_with(saved, wake=wake), restock.replay(EXAMPLE))
        self.assertEqual(self.client.log, [start, "stop", 30, start, "stop"])

    def test_two_failed_tries_are_an_error(self):
        def wake(dog):
            raise simulate.NotStanding("down")
        with self.assertRaises(simulate.NotStanding):
            self.run_with(None, wake=wake)
        self.assertEqual(self.client.log.count("stop"), 2)

    def test_a_failed_stop_is_repeated_and_reported(self):
        for ended_after, stops, warned in ((1, 1, False), (3, 3, False), (99, 3, True)):
            for refuses in (False, True):
                with self.subTest(ended_after=ended_after, refuses=refuses):
                    calls, err = [], io.StringIO()

                    def stop():
                        calls.append(1)
                        if refuses and len(calls) < ended_after:
                            raise TimeoutError("busy")
                    def refresh():
                        terminal = len(calls) >= ended_after
                        status = "stopped" if terminal else "running"
                        return SimpleNamespace(is_terminal=terminal, status=status, raw={"status": status})

                    run = SimpleNamespace(stop=stop, refresh=refresh)
                    with contextlib.redirect_stderr(err):
                        simulate.stop(run, sleep=lambda s: None)
                    self.assertEqual((len(calls), "may still be running" in err.getvalue()), (stops, warned))

    def test_ending_the_process_stops_the_simulation(self):
        code = """if True:
            import signal, sys
            from types import SimpleNamespace as NS
            import simulate
            from test_simulate import Client, EXAMPLE
            client = Client()
            client.disconnect = lambda: print(client.log[-1])
            sys.modules["cyberwave"] = NS(Cyberwave=lambda **k: client)
            simulate.wake = lambda dog: signal.raise_signal(signal.SIGTERM)
            simulate.main([str(EXAMPLE), "env", sys.argv[1], "--spend-credits"])"""
        done = subprocess.run([sys.executable, "-c", code, str(self.out)], capture_output=True, text=True,
                              env={**os.environ, "CYBERWAVE_API_KEY": "test"})
        self.assertEqual((done.returncode, done.stdout), (143, "stop\n"), done.stderr)

    def test_bad_files_are_reported_before_anything_starts(self):
        out = io.StringIO()
        with mock.patch.dict(os.environ, CYBERWAVE_API_KEY="test"), contextlib.redirect_stdout(out):
            code = simulate.main([str(self.out / "absent"), "env", str(self.out), "--spend-credits"])
        self.assertEqual((code, list(json.loads(out.getvalue()))), (2, ["error"]))

    def test_the_judged_photo_is_the_saved_photo(self):
        self.out.mkdir()
        world = SimpleNamespace(camera_photo=lambda: (Image.new("L", (2, 2), 255), {"pos": [0, 0, 1], "api_key": "x"}))
        recorder = simulate.Recorder(world, self.out)
        image, view = recorder.camera_photo()
        self.assertEqual((image.getpixel((0, 0)), view), ((255, 255, 255), {"pos": [0, 0, 1]}))
        self.assertNotIn("api_key", (self.out / "photos.json").read_text())

    def test_a_photo_comes_with_its_number_or_not_at_all(self):
        data = io.BytesIO()
        Image.new("L", (3, 2), 9).save(data, "PNG")
        answers = iter([(data.getvalue(), {"generation": 7}), TimeoutError()])
        requests = []

        def frame(uuid, **options):
            requests.append((uuid, options))
            answer = next(answers)
            if isinstance(answer, Exception):
                raise answer
            return answer
        client = SimpleNamespace(twins=SimpleNamespace(get_latest_frame=frame))
        image, number = simulate.photograph(client, SimpleNamespace(uuid="u"), "s", timeout=1.5)
        self.assertEqual((image.mode, image.size, number), ("RGB", (3, 2), 7))
        self.assertIsNone(simulate.photograph(client, SimpleNamespace(uuid="u"), "s", timeout=30))
        expected = {"sensor_id": "s", "source_type": "sim", "return_headers": True}
        self.assertEqual(requests, [
            ("u", dict(expected, _request_timeout=1.5)),
            ("u", dict(expected, _request_timeout=10)),
        ])

    def test_a_lying_robot_is_not_awake(self):
        low = {"position": {"z": .05}}
        for poses, stands in (([low] * 500, False), ([low] * 5 + [STANDING], True)):
            now, left = [0.0], iter(poses)
            dog = SimpleNamespace(policy=SimpleNamespace(ensure_attached=lambda: None), get_pose=lambda: next(left))
            options = {"clock": lambda: now[0], "sleep": lambda s: now.__setitem__(0, now[0] + s)}
            if stands:
                simulate.wake(dog, **options)
                self.assertEqual(now[0], 12)
            else:
                with self.assertRaises(simulate.NotStanding):
                    simulate.wake(dog, **options)
                self.assertLessEqual(now[0], 142)

    def test_wake_attaches_again_and_gives_up(self):
        for poses, stands in (([None] * 25 + [STANDING], True), ([None] * 100, False)):
            now, calls, left = [0.0], [], iter(poses)
            dog = SimpleNamespace(policy=SimpleNamespace(ensure_attached=lambda: calls.append(1)), get_pose=lambda: next(left))
            options = {"clock": lambda: now[0], "sleep": lambda s: now.__setitem__(0, now[0] + s)}
            if stands:
                simulate.wake(dog, **options)
                self.assertEqual(len(calls), 2)
            else:
                with self.assertRaises(RuntimeError):
                    simulate.wake(dog, **options)

    def test_will_not_run_without_agreeing_to_spend(self):
        with mock.patch("sys.stderr"), self.assertRaises(SystemExit) as stopped:
            simulate.main([str(EXAMPLE), "env", str(self.out)])
        self.assertEqual(stopped.exception.code, 2)
        self.assertFalse(self.out.exists())


if __name__ == "__main__":
    unittest.main()
