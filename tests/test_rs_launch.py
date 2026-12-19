"""Transport setup never resets CAN or changes the official MIT/protection settings."""
from contextlib import nullcontext
import copy
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from bayhack import rs_launch as launch


def link(queue=10):
    return {"ifindex": 12, "flags": ["UP", "LOWER_UP"], "txqlen": queue,
            "linkinfo": {"info_kind": "can", "info_data": {
                "state": "ERROR-ACTIVE", "bittiming": {"bitrate": 1_000_000, "sample_point": .75}}}}


class ProfileTests(unittest.TestCase):
    def test_only_rs_rate_changes_without_mutating_the_installed_configuration(self):
        official = {"default_model": "dm", "models": {
            "dm": {"overrides": {"rate": 500}},
            "rs": {"sdk_config": "rebotarm_rs.yaml", "overrides": {
                "rate": 500, "control": {"arm_control_mode": "mit", "mit_kp": [50, 150, 150, 50, 50, 50]},
                "gripper": {"position_limits": {"open": 5., "close": 0.}},
                "temperature_guard": {"enabled": True, "feedback_timeout": 1.}}}}}
        before = copy.deepcopy(official)
        result = launch.low_load_profile(official)
        self.assertEqual(result["models"]["rs"]["overrides"]["rate"], 100)
        result["models"]["rs"]["overrides"]["rate"] = 500
        self.assertEqual(result, before)
        self.assertEqual(official, before)

    def test_malformed_official_configuration_is_not_replaced_with_defaults(self):
        for data in ({}, {"models": {}}, {"models": {"rs": {}}}, None):
            with self.subTest(data=data), self.assertRaises(ValueError):
                launch.low_load_profile(data)

    def test_generated_profile_roundtrips_and_preserves_its_source(self):
        try:
            import yaml
        except ImportError:
            self.skipTest("PyYAML unavailable; install python3-yaml on Jetson")
        contents = "models:\n  rs:\n    sdk_config: rebotarm_rs.yaml\n    overrides:\n      rate: 500\n      control:\n        arm_control_mode: mit\n"
        with tempfile.TemporaryDirectory() as folder:
            source, output = Path(folder)/"official.yaml", Path(folder)/"bayhack/hardware.json"
            source.write_text(contents, encoding="utf-8")
            self.assertEqual(launch.write_profile(source, output), output)
            profile = json.loads(output.read_text(encoding="utf-8"))
            self.assertEqual(profile["models"]["rs"]["overrides"]["rate"], 100)
            self.assertEqual(yaml.safe_load(output.read_text(encoding="utf-8")), profile)
            self.assertEqual(source.read_text(encoding="utf-8"), contents)


class TransportTests(unittest.TestCase):
    def test_can_inspection_uses_json_and_rejects_non_can_interfaces(self):
        with patch.object(launch.can_diag, "command", return_value=json.dumps([link()])) as command:
            self.assertEqual(launch.can_info("can2")["txqlen"], 10)
        command.assert_called_once_with("ip", "-details", "-statistics", "-json", "link", "show", "dev", "can2")
        for channel in ("can2;reboot", "vcan0", "../../can2"):
            with self.subTest(channel=channel), self.assertRaises(ValueError):
                launch.can_info(channel)
        wrong = link()
        wrong["linkinfo"]["info_kind"] = "vcan"
        with patch.object(launch.can_diag, "command", return_value=json.dumps([wrong])), self.assertRaises(ValueError):
            launch.can_info("can2")

    def test_start_requires_a_ready_link_and_a_queue_that_can_absorb_bursts(self):
        with patch.object(launch, "can_info", return_value=link(10)), self.assertRaisesRegex(ValueError, "ENOBUFS.*停妥"):
            launch.check_transport("can2")
        with patch.object(launch, "can_info", return_value=link(128)):
            self.assertEqual(launch.check_transport("can2")["txqlen"], 128)
        for section, key, value in (("flags", None, []), ("can", "state", "BUS-OFF"),
                                    ("bitrate", "bitrate", 500000)):
            info = link(128)
            if section == "flags":
                info["flags"] = value
            elif section == "can":
                info["linkinfo"]["info_data"][key] = value
            else:
                info["linkinfo"]["info_data"]["bittiming"][key] = value
            with self.subTest(section=section), patch.object(launch, "can_info", return_value=info), self.assertRaises(ValueError):
                launch.check_transport("can2")

    def test_queue_setup_requires_privilege_and_a_stopped_controller(self):
        with patch.object(launch.sys, "platform", "linux"), patch.object(launch.os, "geteuid", return_value=1000, create=True), \
                patch.object(launch.can_diag, "command") as command:
            with self.assertRaisesRegex(ValueError, "sudo"):
                launch.prepare_can("can2")
            command.assert_not_called()
        with patch.object(launch.sys, "platform", "linux"), patch.object(launch.os, "geteuid", return_value=0, create=True), \
                patch.object(launch, "stopped_slot", return_value=nullcontext()), \
                patch.object(launch.can_diag, "controller_processes", return_value=["57443"]), \
                patch.object(launch.can_diag, "command") as command:
            with self.assertRaisesRegex(ValueError, "仍有 Seeed 控制器进程"):
                launch.prepare_can("can2")
            command.assert_not_called()

    def prepare(self, before, after):
        with patch.object(launch.sys, "platform", "linux"), patch.object(launch.os, "geteuid", return_value=0, create=True), \
                patch.object(launch, "stopped_slot", return_value=nullcontext()), \
                patch.object(launch.can_diag, "controller_processes", return_value=[]), \
                patch.object(launch, "can_info", side_effect=[before, after]), \
                patch.object(launch.can_diag, "command") as command:
            result = launch.prepare_can("can2")
        return result, command

    def test_queue_setup_changes_only_txqueuelen_and_checks_the_result(self):
        report, command = self.prepare(link(), link(128))
        self.assertTrue(report["bitrate_unchanged"])
        self.assertFalse(report["movement_requested"])
        self.assertEqual(report["txqueuelen"], 128)
        command.assert_called_once_with("ip", "link", "set", "dev", "can2", "txqueuelen", "128")
        report, command = self.prepare(link(1000), link(1000))
        self.assertEqual(report["txqueuelen"], 1000)
        command.assert_not_called()

    def test_failed_setup_or_changed_interface_is_not_reported_as_success(self):
        for after in (link(), {**link(128), "ifindex": 99}):
            with self.subTest(after=after), self.assertRaises(ValueError):
                self.prepare(link(), after)
        after = link(128)
        after["linkinfo"]["info_data"]["bittiming"]["bitrate"] = 500000
        with self.assertRaisesRegex(ValueError, "位时序"):
            self.prepare(link(), after)

    def test_busy_launch_slot_prevents_configuration_even_before_a_node_exists(self):
        fake = SimpleNamespace(LOCK_EX=2, LOCK_NB=4, flock=Mock(side_effect=BlockingIOError))
        with tempfile.TemporaryDirectory() as folder:
            slot = Path(folder)/"controller.lock"
            slot.touch()
            with patch.object(launch, "controller_slot", return_value=slot), patch.dict(sys.modules, {"fcntl": fake}):
                with self.assertRaisesRegex(ValueError, "启动器仍在运行"), launch.stopped_slot():
                    self.fail("occupied slot was entered")
