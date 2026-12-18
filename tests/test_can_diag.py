from contextlib import ExitStack, redirect_stdout
from io import StringIO
import json
import os
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from bayhack import can_diag


def ip_link(*, up=True, bitrate=1_000_000, rx=10, tx=20, rx_berr=0, tx_berr=0):
    flags = ["NOARP", "ECHO"]
    if up:
        flags.extend(["UP", "LOWER_UP"])
    return json.dumps([{
        "ifindex": 11, "flags": flags,
        "linkinfo": {"info_kind": "can", "info_data": {
            "state": "ERROR-ACTIVE" if up else "STOPPED",
            "bittiming": {"bitrate": bitrate}, "berr_counter": {"rx": rx_berr, "tx": tx_berr},
        }},
        "stats64": {"rx": {"packets": rx, "errors": 0}, "tx": {"packets": tx, "errors": 0}},
    }])


class CanDiagTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.sys = self.root / "sys"
        self.proc = self.root / "proc"
        stack = ExitStack()
        self.addCleanup(stack.close)
        stack.enter_context(patch.multiple(can_diag, SYS=self.sys, PROC=self.proc))
        self.command = stack.enter_context(patch("bayhack.can_diag.command"))
        self.privileged = stack.enter_context(patch("bayhack.can_diag.privileged"))
        self.ros = stack.enter_context(patch("bayhack.can_diag.check_ros", return_value=True))
        stack.enter_context(patch("bayhack.can_diag.operator_lock"))
        stack.enter_context(patch("bayhack.can_diag.time.sleep"))

    def pcan(self, channel="can2", *, port="1-2.1", number="8"):
        usb = self.sys / "bus/usb/devices" / port
        usb.mkdir(parents=True)
        for field, value in (("idVendor", "0c72"), ("idProduct", "000c"), ("devnum", number)):
            (usb / field).write_text(value, encoding="ascii")
        if channel is not None:
            self.bind(channel, port)

    def bind(self, channel, port="1-2.1"):
        # Windows filesystems reject the colon in a real sysfs interface directory.
        interface = port if os.name == "nt" else f"{port}:1.0"
        net = self.sys / "bus/usb/drivers/peak_usb" / interface / "net" / channel
        net.mkdir(parents=True)
        (net / "ifindex").write_text("11", encoding="ascii")

    def diagnose(self, *, recover=False, channel=None, module=None):
        out = StringIO()
        with redirect_stdout(out):
            status = can_diag.diagnose(SimpleNamespace(recover=recover, channel=channel, module=module))
        return status, out.getvalue()

    def test_up_link_checks_ros_without_privileged_calls(self):
        self.pcan()
        self.command.side_effect = [ip_link(), ip_link(rx=17, tx=28)]
        status, out = self.diagnose()
        self.assertEqual(status, 0)
        self.assertIn("ERROR-ACTIVE", out)
        self.assertIn("RX +7，TX +8", out)
        self.ros.assert_called_once_with("can2", 7, 8)
        self.privileged.assert_not_called()

    def test_missing_usb_suggests_replug_before_recovery(self):
        status, out = self.diagnose(recover=True)
        self.assertEqual(status, 1)
        self.assertIn("重新拔插 PCAN-USB", out)
        self.command.assert_not_called()
        self.privileged.assert_not_called()

    def test_unregistered_driver_reports_module_location(self):
        self.pcan(channel=None)
        self.command.return_value = "/lib/modules/5.15.148-tegra/peak_usb.ko"
        status, out = self.diagnose()
        self.assertEqual(status, 1)
        self.assertIn("已安装但未注册", out)
        self.privileged.assert_not_called()

    def test_recover_can_use_module_autoload_to_find_new_interface(self):
        self.pcan(channel=None)

        def loaded(*args):
            if args == ("modprobe", "peak_usb"):
                self.bind("can3")

        self.privileged.side_effect = loaded
        self.command.side_effect = ["/lib/modules/5.15.148-tegra/peak_usb.ko",
                                    ip_link(up=False), ip_link(up=False), ip_link()]
        status, out = self.diagnose(recover=True)
        self.assertEqual(status, 0)
        self.assertIn("channel:=can3", out)
        self.assertEqual([call.args for call in self.privileged.call_args_list], [
            ("modprobe", "peak_usb"), ("ip", "link", "set", "dev", "can3", "up", "type", "can", "bitrate", "1000000"),
        ])
        self.ros.assert_not_called()

    def test_down_link_refuses_recovery_while_seeed_controller_runs(self):
        self.pcan()
        process = self.proc / "5320"
        process.mkdir(parents=True)
        (process / "cmdline").write_bytes(b"/usr/bin/python3\0/opt/ros/lib/reBotArmController\0")
        self.command.return_value = ip_link(up=False)
        with self.assertRaisesRegex(ValueError, "5320"):
            self.diagnose(recover=True)
        self.privileged.assert_not_called()

    def test_wrong_bitrate_on_an_up_interface_does_not_cycle_it(self):
        self.pcan()
        self.command.return_value = ip_link(bitrate=500_000)
        status, out = self.diagnose(recover=True)
        self.assertEqual(status, 1)
        self.assertIn("已 UP 的接口保持原样", out)
        self.privileged.assert_not_called()

    def test_requested_stale_name_does_not_activate_renamed_interface(self):
        self.pcan("can3")
        with self.assertRaisesRegex(ValueError, "实际接口 can3"):
            self.diagnose(recover=True, channel="can2")
        self.privileged.assert_not_called()

    def test_multiple_usb_adapters_require_selection_even_if_only_one_is_bound(self):
        self.pcan()
        self.pcan(channel=None, port="1-2.2", number="9")
        with self.assertRaisesRegex(ValueError, "多个 PCAN-USB"):
            self.diagnose(recover=True)
        self.privileged.assert_not_called()

    def test_mismatched_module_is_never_loaded(self):
        module = self.root / "peak_usb.ko"
        module.touch()
        self.command.side_effect = ["peak_usb", "5.15.148-other SMP"]
        with patch("bayhack.can_diag.platform.release", return_value="5.15.148-tegra"), \
                self.assertRaisesRegex(ValueError, "vermagic"):
            can_diag.load_peak(module)
        self.privileged.assert_not_called()

    def test_rising_bus_error_counter_points_to_physical_checks(self):
        self.pcan()
        self.command.side_effect = [ip_link(), ip_link(tx=25, tx_berr=8)]
        status, out = self.diagnose()
        self.assertEqual(status, 1)
        self.assertIn("终端电阻", out)
        self.ros.assert_not_called()


class CanRosDiagTests(unittest.TestCase):
    @patch("bayhack.can_diag.Driver")
    def test_no_ros_controller_does_not_prompt_usb_replug(self, driver_class):
        driver = driver_class.return_value.__enter__.return_value
        driver.controller_parameters.side_effect = ValueError("当前 ROS 域未发现 /reBotArmController")
        with redirect_stdout(StringIO()) as out:
            self.assertFalse(can_diag.check_ros("can2", rx=15, tx=10))
        self.assertIn("当前 ROS 域未发现", out.getvalue())
        self.assertNotIn("重新拔插", out.getvalue())

    @patch("bayhack.can_diag.Driver")
    def test_reports_controller_configured_for_old_interface(self, driver_class):
        driver = driver_class.return_value.__enter__.return_value
        driver.controller_parameters.return_value = ("rs", "can0", "rebotarm")
        with redirect_stdout(StringIO()) as out:
            self.assertFalse(can_diag.check_ros("can2", rx=15, tx=10))
        self.assertIn("channel:=can2", out.getvalue())
        driver.await_feedback.assert_not_called()

    @patch("bayhack.can_diag.Driver")
    def test_tracks_missing_feedback_with_tx_only_after_channel_matches(self, driver_class):
        driver = driver_class.return_value.__enter__.return_value
        driver.controller_parameters.return_value = ("rs", "can2", "rebotarm")
        driver.await_feedback.side_effect = ValueError("缺少 /rebotarm/joints/joint1/state")
        with redirect_stdout(StringIO()) as out:
            self.assertFalse(can_diag.check_ros("can2", rx=0, tx=10))
        self.assertIn("缺少 /rebotarm/joints/joint1/state", out.getvalue())
        self.assertIn("重新拔插 PCAN-USB", out.getvalue())
