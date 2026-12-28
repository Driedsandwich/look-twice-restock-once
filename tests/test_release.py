"""Offline release checks using copied photos, a fake SDK and a virtual clock."""

import contextlib
import io
import json
import pathlib
import shutil
import tempfile
import unittest
from unittest.mock import Mock, patch

import look
import live
import restock
import simulate
from test_live import Dog, SPOT, pose, world
from test_look import RED, slot, solid, view
from test_restock import EXAMPLE, call
from test_simulate import Client


class ReleaseTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = pathlib.Path(tmp.name) / "case"
        shutil.copytree(EXAMPLE, self.folder)
        self.out = self.folder.parent / "run"
        self.client = Client()
        self.run_handle = Mock()
        self.run_handle.refresh.return_value.is_terminal = True
        self.run_handle.refresh.return_value.status = "stopped"
        self.run_handle.refresh.return_value.raw = {"status": "stopped"}
        self.start = Mock(return_value=self.run_handle)
        self.client.environments.simulations.start = self.start

    def read(self, name):
        return json.loads((self.folder / name).read_text())

    def write(self, name, value):
        (self.folder / name).write_text(json.dumps(value))

    def test_missing_camera_entry_and_corrupt_photos(self):
        for name in ("camera.png", "left.png", "mid.png", "right.png"):
            with self.subTest(name=name):
                path = self.folder / name
                path.write_bytes(path.read_bytes()[:50])
                code, result = call(self.folder)
                self.assertEqual((code, list(result)), (2, ["error"]))
                shutil.copy(EXAMPLE / name, path)
        self.write("photos.json", {})
        code, result = call(self.folder)
        self.assertEqual(code, 2)
        self.assertIn("camera", result["error"])

    def test_missing_extra_and_zero_slots(self):
        shelf = self.read("shelf.json")
        for key in shelf:
            with self.subTest(missing=key):
                self.write("shelf.json", {k: v for k, v in shelf.items() if k != key})
                self.assertEqual(call(self.folder)[0], 2)
        self.write("shelf.json", dict(shelf, note="extra field"))
        self.assertEqual(call(self.folder)[1], restock.replay(EXAMPLE))
        for slots in (shelf["slots"][1:], shelf["slots"] + [dict(shelf["slots"][0], id="Z9")]):
            self.write("shelf.json", dict(shelf, slots=slots))
            self.assertIn("disagree", call(self.folder)[1]["error"])
        self.write("shelf.json", dict(shelf, slots=[]))
        self.write("stock.json", {})
        code, result = call(self.folder)
        self.assertEqual(code, 2)
        self.assertIn("must not be empty", result["error"])

    def test_zero_or_one_viewpoint(self):
        shelf = self.read("shelf.json")
        for count in (0, 1):
            self.write("shelf.json", dict(shelf, viewpoints=shelf["viewpoints"][:count]))
            code, result = call(self.folder)
            self.assertEqual((code, len(result["visits"])), (3, count))
            self.assertEqual(result["unknown"], ["A1", "A2"] if count else ["A1", "A2", "A3"])
            self.assertEqual([t["slot"] for t in result["restock"]], ["A3"] if count else [])

    def test_similar_products_are_not_sku_identification(self):
        face = slot()
        similar = solid((211, 47, 25))
        with self.assertRaises(look.LookError):
            look.learn(solid(RED), similar, view(), [face])
        refs = look.learn(solid(RED), solid((200, 200, 200)), view(), [face])
        self.assertEqual(look.read(similar, view(), [face], refs), {"target": "product"})

    def test_opposite_readings_keep_first_evidence_in_both_directions(self):
        original = (self.folder / "colours.json").read_text()
        for flip, first, second in (("mid", "empty", "product"), ("left", "product", "empty")):
            refs = json.loads(original)
            ref = refs["views"][flip]["A3"]
            ref["empty"], ref["product"] = ref["product"], ref["empty"]
            self.write("colours.json", refs)
            scene, _ = restock.load(self.folder)
            saved = restock.SavedWorld(self.folder, self.read("photos.json"))
            for name, expected in (("left", first), ("mid", second)):
                photo = saved.visit({"id": name})
                self.assertEqual(look.read(*photo, scene["slots"], refs["views"][name])["A3"], expected)
            result = restock.replay(self.folder)
            self.assertEqual(result["evidence"]["A3"], "left")
            self.assertEqual(result["slots"]["A3"], "empty" if first == "empty" else "hidden")
            self.assertEqual(bool(result["restock"]), first == "empty")

    def simulate_offline(self, wake=None):
        saved = restock.SavedWorld(self.folder, self.read("photos.json"))
        with patch("simulate.wake", side_effect=wake), patch("live.LiveWorld", return_value=saved):
            return simulate.simulate(self.client, "env", self.folder, self.out, sleep=lambda _: None)

    def test_interrupted_manifest_keeps_last_complete_photos(self):
        write = pathlib.Path.write_text

        def interrupt(path, text, **options):
            if "mid.png" in text:
                write(path, text[:1], **options)
                raise OSError("disk full")
            return write(path, text, **options)

        with patch.object(pathlib.Path, "write_text", interrupt), self.assertRaisesRegex(OSError, "disk full"):
            self.simulate_offline()
        self.run_handle.stop.assert_called_once()
        code, result = call(self.out)
        self.assertEqual(code, 3, result)
        self.assertEqual(result["unknown"], ["A1", "A2"])
        self.assertEqual(result["restock"], [{"slot": "A3", "sku": "green-box"}])
        self.assertEqual([v["arrived"] for v in result["visits"]], [True, False, False])

    def test_failed_manifest_write_does_not_commit_a_photo_later(self):
        self.out.mkdir()
        saved = restock.SavedWorld(self.folder, self.read("photos.json"))
        recorder = simulate.Recorder(saved, self.out)
        recorder.camera_photo()
        with patch.object(pathlib.Path, "write_text", side_effect=OSError("disk full")):
            with self.assertRaisesRegex(OSError, "disk full"):
                recorder.visit({"id": "left"})
        recorder.visit({"id": "mid"})
        manifest = json.loads((self.out / "photos.json").read_text())
        self.assertEqual(set(manifest), {"camera", "mid"})

    def test_no_implicit_paid_start(self):
        self.client.affect = Mock()
        self.simulate_offline()
        self.start.assert_called_once_with("env", backend="mujoco", duration=400)
        self.client.affect.assert_not_called()
        self.run_handle.stop.assert_called_once()

    def test_no_restart_after_unconfirmed_stop(self):
        self.run_handle.refresh.side_effect = TimeoutError()
        with contextlib.redirect_stderr(io.StringIO()) as err, self.assertRaises(RuntimeError):
            self.simulate_offline(simulate.NotStanding("down"))
        self.assertIn("may still be running", err.getvalue())
        self.start.assert_called_once()
        self.assertEqual(self.run_handle.stop.call_count, 3)

    def test_sdk_inferred_stop_does_not_authorize_restart(self):
        # SDK 0.7.8 refresh() can set status without receiving a status from the server.
        self.run_handle.simulation_id = "first"
        self.run_handle.refresh.return_value = self.run_handle
        self.run_handle.status = "stopped"
        self.run_handle.raw = {"simulation_id": "first", "status": "loading"}
        with contextlib.redirect_stderr(io.StringIO()) as err, self.assertRaisesRegex(
            RuntimeError, "Cannot safely restart"
        ):
            self.simulate_offline(simulate.NotStanding("down"))
        self.start.assert_called_once()
        self.assertIn(simulate.STOP_WARNING, err.getvalue())

    def test_refresh_confirms_stop_even_when_stop_reply_was_lost(self):
        self.run_handle.stop.side_effect = TimeoutError()
        self.run_handle.simulation_id = "first"
        self.run_handle.refresh.return_value = self.run_handle
        self.run_handle.status = "completed"
        self.run_handle.raw = {"simulation_id": "first", "status": "completed"}
        with contextlib.redirect_stderr(io.StringIO()) as err:
            self.assertTrue(simulate.stop(self.run_handle, sleep=lambda _: None))
        self.run_handle.stop.assert_called_once()
        self.run_handle.refresh.assert_called_once()
        self.assertEqual(err.getvalue(), "")

    def test_start_reply_lost_warns_without_retry(self):
        self.start.side_effect = TimeoutError()
        with contextlib.redirect_stderr(io.StringIO()) as err, self.assertRaises(TimeoutError):
            self.simulate_offline()
        self.assertIn("may still be running", err.getvalue())
        self.start.assert_called_once()
        self.run_handle.stop.assert_not_called()

    def test_interrupted_stop_warns_and_propagates(self):
        self.run_handle.stop.side_effect = KeyboardInterrupt()
        with contextlib.redirect_stderr(io.StringIO()) as err, self.assertRaises(KeyboardInterrupt):
            self.simulate_offline()
        self.assertIn("may still be running", err.getvalue())

    def test_activation_and_mqtt_errors_stop_run(self):
        for activation in (True, False):
            with self.subTest(activation=activation):
                self.run_handle.reset_mock()
                self.run_handle.wait_until_active.side_effect = TimeoutError() if activation else None
                self.client.mqtt.connect = Mock(side_effect=TimeoutError())
                with self.assertRaises(TimeoutError):
                    self.simulate_offline()
                self.run_handle.stop.assert_called_once()
                shutil.rmtree(self.out)

    def test_photo_deadline_includes_settling(self):
        for fixed in (True, False):
            dog = Dog([pose(2, 1, yaw=.5)])
            live_world = world(dog, timeout=1)
            with self.assertRaises(RuntimeError):
                live_world.camera_photo() if fixed else live_world.visit(SPOT)
            self.assertLessEqual(dog.now, 1)

    def test_frame_request_gets_only_the_remaining_time(self):
        for fixed in (True, False):
            with self.subTest(fixed=fixed):
                dog = Dog([pose(2, 1, yaw=.5)])
                budgets = []

                def photograph(twin, sensor, *, timeout=10):
                    budgets.append(timeout)
                    if len(budgets) == 2:
                        dog.sleep(timeout)
                    return None

                live_world = live.LiveWorld(
                    dog, "camera", {}, photograph, timeout=3,
                    clock=lambda: dog.now, sleep=dog.sleep,
                )
                with self.assertRaises(RuntimeError):
                    live_world.camera_photo() if fixed else live_world.visit(SPOT)
                self.assertEqual(budgets, [3, 1])
                self.assertEqual(dog.now, 3)

    def test_pose_gap_stops_motion_before_polling_again(self):
        dog = Dog([pose(0, 1), None, None], step=.2)
        get_pose = dog.get_pose

        def read_pose():
            if dog.now >= .4:
                self.assertEqual(dog.sent[-1], "stop")
            return get_pose()

        dog.get_pose = read_pose
        self.assertIsNone(world(dog, timeout=1).visit(SPOT))

    def test_stop_warning_does_not_discard_a_completed_check(self):
        self.run_handle.stop.side_effect = TimeoutError()
        self.run_handle.refresh.return_value.is_terminal = False
        with contextlib.redirect_stderr(io.StringIO()) as err:
            result = self.simulate_offline()
        self.assertEqual(result, restock.replay(self.out))
        self.assertIn("may still be running", err.getvalue())
        self.start.assert_called_once()

    def test_cli_selects_sim_transport_and_disconnects_on_failure(self):
        client = Mock()
        with patch.dict("sys.modules", cyberwave=client), patch("signal.signal"), \
                patch.dict("os.environ", CYBERWAVE_API_KEY="test"), \
                patch("simulate.simulate", side_effect=RuntimeError("offline")), \
                self.assertRaisesRegex(RuntimeError, "offline"):
            simulate.main([str(self.folder), "env", str(self.out), "--spend-credits"])
        options = client.Cyberwave.call_args.kwargs
        self.assertEqual((options["mode"], options.get("source_type")), ("playground", "sim"))
        self.assertGreater(options["timeout"], 0)
        client.Cyberwave.return_value.disconnect.assert_called_once()
