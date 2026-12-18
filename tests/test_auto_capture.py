"""CLI separation and synthetic transport checks. No devices or network required."""
from contextlib import ExitStack, contextmanager, redirect_stdout, redirect_stderr
from io import StringIO
import hashlib
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from bayhack import auto_capture as auto
from bayhack.calibration_plan import EXAMPLE
from bayhack.rgbd import Camera
from bayhack.sequence_plan import load_site


PLAN = EXAMPLE.with_name("b601-virtual-teach-24.json")


class AutoCaptureTests(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        self.use = stack.enter_context
        self.temp = Path(self.use(tempfile.TemporaryDirectory()))
        self.site = self.temp / "config" / "local.json"
        self.site.parent.mkdir()
        self.out = self.temp / "samples.json"
        self.draft = self.temp / "candidate.json"
        self.use(patch.object(auto, "SITE_PLAN", self.site))
        self.use(patch.object(auto, "operator_lock", ExitStack))
        self.use(patch.object(auto, "require_unlocked"))
        self.driver = self.use(patch.object(auto, "Driver", side_effect=AssertionError))
        self.camera = self.use(patch.object(auto, "RgbdCamera", side_effect=AssertionError))
        self.port = self.use(patch.object(auto, "ActionPort", side_effect=AssertionError))
        self.output = self.use(redirect_stdout(StringIO()))
        self.errors = self.use(redirect_stderr(StringIO()))
        self.args = ["run", "--channel", "can2", "--execute", "--out", str(self.out)]

    def draft_plan(self):
        self.assertEqual(auto.main(["draft", "--plan", str(PLAN), "--channel", "can2",
                                    "--camera-serial", "Test-01", "--official-fold",
                                    "--out", str(self.draft)]), 0)
        return json.loads(self.draft.read_text(encoding="utf-8"))

    def test_virtual_files_and_uncommissioned_drafts_cannot_open_devices(self):
        draft = self.draft_plan()
        self.assertFalse(draft["commissioned"])
        for path in (PLAN, self.draft):
            self.site.write_bytes(path.read_bytes())
            self.assertEqual(auto.main(self.args), 1)
        self.camera.assert_not_called()
        self.driver.assert_not_called()
        self.port.assert_not_called()
        self.assertFalse(self.out.exists())

    def test_register_needs_a_local_confirmation_and_does_not_move(self):
        draft = self.draft_plan()
        args = ["register", "--channel", "can2", "--draft", str(self.draft)]
        self.use(patch.object(auto.sys.stdin, "isatty", return_value=True))
        self.use(patch.object(auto.sys.stderr, "isatty", return_value=True))
        with patch("builtins.input", return_value=""):
            self.assertEqual(auto.main(args), 1)
            self.assertFalse(self.site.exists())
        token = "ACCEPT-" + hashlib.sha256(json.dumps(draft, sort_keys=True).encode()).hexdigest()[:12]
        with patch("builtins.input", return_value=token):
            self.assertEqual(auto.main(args), 0)
            self.assertEqual(auto.main(args), 1)
        self.assertEqual(len(load_site(self.site, "can2").all_points), 141)
        self.assertFalse(json.loads(self.draft.read_text(encoding="utf-8"))["commissioned"])
        self.assertFalse(self.camera.called or self.driver.called or self.port.called)

    def test_editing_a_registered_duration_or_changing_only_the_flag_blocks_live_use(self):
        draft = self.draft_plan()
        draft["commissioned"] = True
        auto.save_json(self.site, draft)
        self.assertEqual(auto.main(self.args), 1)
        draft["accepted_sha256"] = auto.draft_digest(draft)
        draft["points"][0]["seconds"] += 1
        auto.save_json(self.site, draft, replace=True)
        self.assertEqual(auto.main(self.args), 1)
        self.assertIn("内容与现场登记不符", self.errors.getvalue())
        self.assertFalse(self.camera.called or self.driver.called or self.port.called)

    def test_existing_site_upgrade_keeps_verified_tail_and_original_backup(self):
        source = self.draft_plan()
        original = {**source, "commissioned": True, "accepted_sha256": auto.draft_digest(source)}
        auto.save_json(self.site, original)
        candidate = self.temp / "expanded.json"
        generate = ["add-approach", "--channel", "can2", "--out", str(candidate)]
        self.assertEqual(auto.main(generate), 0)
        base = json.loads(candidate.read_text(encoding="utf-8"))
        self.assertEqual({k: v for k, v in base.items() if k != "approach"}, source)
        self.assertEqual(len(base["approach"]), 19)
        self.use(patch.object(auto.sys.stdin, "isatty", return_value=True))
        self.use(patch.object(auto.sys.stderr, "isatty", return_value=True))
        register = ["register", "--channel", "can2", "--draft", str(candidate)]
        self.assertEqual(auto.main(register), 1)
        args = [*register, "--upgrade"]
        with patch("builtins.input", return_value=""):
            self.assertEqual(auto.main(args), 1)
        self.assertEqual(json.loads(self.site.read_text(encoding="utf-8")), original)
        modified = dict(base, camera_serial="Test-02")
        auto.save_json(candidate, modified, replace=True)
        with patch("builtins.input", side_effect=AssertionError):
            self.assertEqual(auto.main(args), 1)
        self.assertIn("不能更改", self.errors.getvalue())
        auto.save_json(candidate, base, replace=True)
        with patch("builtins.input", return_value="ACCEPT-"+auto.draft_digest(base)[:12]):
            self.assertEqual(auto.main(args), 0)
            self.assertEqual(auto.main(args), 1)
        self.assertEqual(load_site(self.site, "can2").sample_start, 19)
        backup = self.site.with_suffix(".before-approach.json")
        self.assertEqual(json.loads(backup.read_text(encoding="utf-8")), original)
        self.assertFalse(self.camera.called or self.driver.called or self.port.called)

    def test_simulation_snaps_only_initial_valid_clicks_and_real_camera_keeps_exact_pixel(self):
        route = auto.simulated_route(auto.load_plan(PLAN, 18), 18)
        sim = auto.Simulator(route.all_points, tracking_count=route.fold_start)
        frame = sim.read()
        (x, y), (u, v) = frame.centers
        seq = auto.CaptureSequence(route, sim.camera, sim.profile, self.out, synthetic=True)
        window = auto.Window(seq)
        with patch.object(auto.cv2, "imshow"):
            window.display(frame, frame.timestamp, frame.centers)
        click = auto.cv2.EVENT_LBUTTONDOWN
        window.click(click, x+12, y)
        self.assertEqual(seq.tips, [])
        window.click(click, x, y-4)
        window.click(click, x+1, y+1)
        self.assertEqual(seq.tips, [(x, y)])
        window.click(click, u, v)
        self.assertEqual(seq.tips, list(frame.centers))
        seq = auto.CaptureSequence(route, sim.camera, {}, self.out)
        window = auto.Window(seq)
        with patch.object(auto.cv2, "imshow"):
            window.display(frame, frame.timestamp, frame.centers)
        window.click(click, x, y-4)
        self.assertEqual(seq.tips, [(x, y-4)])

    def test_require_execute_and_no_headless_start_or_arbitrary_plan(self):
        for args in (self.args[:3]+self.args[4:], self.args+["--check"],
                     self.args+["--plan", str(PLAN)], self.args+["--gravity-assist", "can2"],
                     ["preflight", "--channel", "can2", "--execute"]):
            with self.assertRaises(SystemExit):
                auto.main(args)
        self.assertFalse(self.camera.called or self.driver.called or self.port.called)

    def test_existing_report_or_samples_block_new_run(self):
        auto.save_json(self.out, {})
        self.assertEqual(auto.main(self.args), 1)
        self.assertIn("已存在", self.errors.getvalue())
        auto.save_json(self.temp/"more-calibration.json", {})
        self.assertEqual(auto.main(self.args[:-1]+[str(self.temp/"more.json")]), 1)
        self.assertFalse(self.camera.called)

    def observation_rig(self):
        # A plain object can only be passed to the observer, never used to send
        # a goal or call a service by the CLI itself.
        self.driver.side_effect = None
        self.reader = object()
        self.driver.return_value.__enter__.return_value = self.reader
        for name in ("operator_lock", "require_unlocked", "RobotTF", "SequenceArm", "LatestRgbdFrames", "Window"):
            self.use(patch.object(auto, name, side_effect=AssertionError(name)))
        self.observation = {"motion_authorized": False}
        self.observe = self.use(patch.object(auto, "observe_fold", return_value=self.observation))
        self.format_observation = self.use(patch.object(auto, "format_observation", return_value="只读观察结果"))

    def test_observe_fold_without_site_or_output_reads_only_driver_and_defaults_to_five_seconds(self):
        self.observation_rig()
        self.assertEqual(auto.main(["observe-fold", "--channel", "can3"]), 0)
        self.observe.assert_called_once_with(self.reader, "can3", 5, None)
        self.driver.return_value.__exit__.assert_called_once()
        self.format_observation.assert_called_once_with(self.observation)
        self.assertIn("只读观察结果", self.output.getvalue())
        self.camera.assert_not_called()
        self.port.assert_not_called()
        self.assertEqual(list(self.temp.iterdir()), [self.site.parent])
        self.assertEqual(list(self.site.parent.iterdir()), [])

    def test_observe_fold_compares_registered_route_and_only_writes_requested_report(self):
        draft = auto.with_approach(self.draft_plan())
        auto.save_json(self.site, {**draft, "commissioned": True, "accepted_sha256": auto.draft_digest(draft)})
        original = self.site.read_bytes()
        route = load_site(self.site, "can2")
        self.observation_rig()
        args = ["observe-fold", "--channel", "can2", "--seconds", "30", "--out", str(self.out)]
        self.assertEqual(auto.main(args), 0)
        self.observe.assert_called_once_with(self.reader, "can2", 30, route)
        self.format_observation.assert_called_once_with(self.observation)
        self.assertEqual(json.loads(self.out.read_text(encoding="utf-8")), self.observation)
        self.assertEqual(self.site.read_bytes(), original)
        self.camera.assert_not_called()
        self.port.assert_not_called()

    def test_observe_fold_rejects_execution_and_invalid_duration_before_driver(self):
        args = ["observe-fold", "--channel", "can2"]
        for extra in (["--execute"], ["--seconds", "0"], ["--seconds", "31"], ["--seconds", "1.5"]):
            with self.subTest(extra=extra):
                with self.assertRaises(SystemExit) as error:
                    auto.main(args + extra)
                self.assertEqual(error.exception.code, 2)
        self.driver.assert_not_called()
        self.observation_rig()
        self.assertEqual(auto.main(args + ["--seconds", "1"]), 0)
        self.observe.assert_called_once_with(self.reader, "can2", 1, None)

    def test_observe_fold_does_not_overwrite_reports_or_create_a_site(self):
        self.observation_rig()
        self.out.write_bytes(b"existing report")
        for path in (self.out, self.site, self.site.parent / "other.json"):
            with self.subTest(path=path):
                self.assertEqual(auto.main(["observe-fold", "--channel", "can2", "--out", str(path)]), 1)
        self.assertEqual(self.out.read_bytes(), b"existing report")
        self.assertEqual(list(self.site.parent.iterdir()), [])
        self.driver.assert_not_called()
        self.observe.assert_not_called()

    def test_observe_fold_feedback_failure_closes_driver_without_saving_a_report(self):
        self.observation_rig()
        self.observe.side_effect = ValueError("joint2 反馈中断")
        self.assertEqual(auto.main(["observe-fold", "--channel", "can2", "--out", str(self.out)]), 1)
        self.assertIn("joint2 反馈中断", self.errors.getvalue())
        self.driver.return_value.__exit__.assert_called_once()
        self.format_observation.assert_not_called()
        self.assertFalse(self.out.exists())
        self.assertFalse(self.site.exists())

    def rig(self, from_fold=False):
        self.use(patch.object(auto.sys.stdin, "isatty", return_value=True))
        self.use(patch.object(auto.sys.stderr, "isatty", return_value=True))
        self.use(patch.object(auto, "interrupts", ExitStack))
        draft = self.draft_plan()
        if from_fold:
            draft = auto.with_approach(draft)
        auto.save_json(self.site, {**draft, "commissioned": True, "accepted_sha256": auto.draft_digest(draft)})
        self.closed = []
        self.devices = {}

        @contextmanager
        def resource(name):
            try:
                yield self.devices[name]
            finally:
                self.closed.append(name)

        for name in ("RgbdCamera", "LatestRgbdFrames", "Driver", "RobotTF", "SequenceArm", "Window"):
            self.devices[name] = Mock()
            self.use(patch.object(auto, name, side_effect=lambda *a, name=name, **kw: resource(name)))
        self.devices["RgbdCamera"].profile = {"serial": "Test-01"}
        self.devices["LatestRgbdFrames"].read.return_value = SimpleNamespace(host_epoch_s=20.)
        self.devices["RobotTF"].lookup.return_value = (20_000_000_000, auto.fk(draft["points"][0]["q"]))

    def test_live_preflight_creates_no_action_client_or_output(self):
        self.rig()
        self.assertEqual(auto.main(["preflight", "--channel", "can2"]), 0)
        self.port.assert_not_called()
        self.devices["SequenceArm"].arm.assert_not_called()
        self.devices["SequenceArm"].send_next.assert_not_called()
        self.assertFalse(self.out.exists())

    def test_preflight_with_approach_checks_folded_tf_without_requesting_motion(self):
        self.rig(from_fold=True)
        poses = iter([auto.fk([0.]*7)])
        self.devices["RobotTF"].lookup.side_effect = lambda t: (20_000_000_000, next(poses))
        self.assertEqual(auto.main(["preflight", "--channel", "can2"]), 0)
        self.port.assert_not_called()
        self.devices["SequenceArm"].arm.assert_not_called()
        self.devices["SequenceArm"].send_next.assert_not_called()
        self.assertFalse(self.out.exists())

    def test_wrong_camera_rejected_before_driver_or_actions(self):
        self.rig()
        self.devices["RgbdCamera"].profile = {"serial": "other"}
        self.assertEqual(auto.main(self.args), 1)
        self.assertEqual(self.closed, ["RgbdCamera"])
        self.port.assert_not_called()

    def test_cancel_before_s_and_priority_over_camera_teardown(self):
        self.rig()
        self.port.side_effect = None
        self.devices["Window"].key.side_effect = KeyboardInterrupt
        self.assertEqual(auto.main(self.args), 130)
        self.assertEqual(self.closed[0], "SequenceArm")
        self.devices["SequenceArm"].arm.assert_not_called()
        self.devices["SequenceArm"].send_next.assert_not_called()
        self.assertFalse(self.out.exists())

    def test_queued_cancel_beats_next_motion(self):
        self.rig()
        self.port.side_effect = None
        with patch.object(auto, "CaptureSequence") as cls:
            seq = cls.return_value
            seq.state, seq.step.return_value = "sample", 1
            self.devices["Window"].key.side_effect = [255, KeyboardInterrupt]
            self.assertEqual(auto.main(self.args), 130)
            self.devices["SequenceArm"].send_next.assert_not_called()
            self.assertEqual(self.closed[0], "SequenceArm")

    def test_expired_image_and_disk_io_deadline_prevent_dispatch(self):
        frame = SimpleNamespace(received_at=1.)
        with self.assertRaisesRegex(ValueError, "图像"):
            auto.check_dispatch(1.22, 1.14, 11., frame, False)
        with self.assertRaisesRegex(ValueError, "10 秒"):
            auto.check_dispatch(1.1, 1.05, 1.08, frame, False)
        auto.check_dispatch(1.1, 1.05, 11., None, True)

    def test_s_runs_one_whole_route_with_a_single_pair_of_clicks(self):
        self.whole_route(from_fold=False)

    def test_a_unfolds_then_s_starts_sampling_after_user_selection(self):
        self.whole_route(from_fold=True)

    def whole_route(self, *, from_fold):
        self.rig(from_fold)
        self.port.side_effect = None
        route = load_site(self.site, "can2")
        path = route.all_points
        arm, window = self.devices["SequenceArm"], self.devices["Window"]
        arm.poll.return_value = arm.holding = True
        arm.finish.return_value = path[-1].q
        self.devices["RgbdCamera"].camera = Camera(128, 96, np.array(
            [[480., 0, 64.], [0, 480., 48.], [0, 0, 1.]]), np.zeros(5))
        image = np.random.default_rng(42).integers(0, 256, (96, 128, 3), dtype=np.uint8)
        depth = np.full((96, 128), .8)
        clock = SimpleNamespace(now=0.)
        self.use(patch.object(auto, "time", SimpleNamespace(monotonic=lambda: clock.now)))
        sequences = []
        original = auto.CaptureSequence
        def capture(*args):
            sequences.append(original(*args))
            return sequences[0]
        self.use(patch.object(auto, "CaptureSequence", side_effect=capture))

        def read():
            clock.now += .08
            self.assertLess(clock.now, 50)
            return auto.Frame(image, depth, round(clock.now*1e6), clock.now, clock.now)

        self.devices["LatestRgbdFrames"].read.side_effect = read
        self.devices["RobotTF"].lookup.side_effect = lambda t: (
            round(t*1e9), auto.fk(path[arm.send_next.call_count].q))
        def press():
            seq = sequences[0]
            if seq.state == "parked":
                self.assertFalse(arm.send_next.called)
                return ord("a")
            if seq.state == "approach":
                self.assertFalse(arm.begin_sampling.called)
                self.assertFalse(seq.samples)
                return ord("s")  # ignored during approach
            if seq.state == "select":
                self.assertEqual(arm.send_next.call_count, route.sample_start)
                self.assertFalse(arm.begin_sampling.called)
                seq.click((40, 48))
                seq.click((80, 48))
                return 255
            if seq.state == "ready":
                return ord("s")
            return 255
        window.key.side_effect = press
        args = SimpleNamespace(command="run", channel="can2", out=self.out, execute=True)
        seq = auto.live(args)
        arm.arm.assert_called_once()
        self.assertEqual(arm.begin_sampling.call_count, int(from_fold))
        arm.finish.assert_called_once()
        self.assertEqual([call.args[0] for call in arm.send_next.call_args_list], list(range(1, len(path))))
        self.assertEqual([s["name"] for s in seq.samples], [p.name for p in route.points])
        self.assertEqual([s["split"] for s in seq.samples], ["fit"]*18+["validation"]*6)
        self.assertTrue(json.loads(self.out.read_text(encoding="utf-8"))["sequence_complete"])
