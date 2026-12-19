"""Use real listener threads with a local queue in place of ROS transport."""
from contextlib import ExitStack, redirect_stdout
from io import StringIO
from queue import Empty, Queue
import sys
from threading import Thread
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

from bayhack import rehab_stop as stop


class StopTests(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        use = stack.enter_context
        use(redirect_stdout(StringIO()))
        self.queue = Queue()
        self.closed = []
        self.node = Mock()
        self.node.destroy_node.side_effect = lambda: self.closed.append("node")
        self.ros = Mock()
        self.ros.create_node.return_value = self.node
        self.ros.ok.return_value = True
        self.ros.try_shutdown.side_effect = lambda: self.closed.append("ros")
        self.executor = Mock()
        self.executor.add_node.return_value = True
        self.executor.spin_once.side_effect = self.spin
        self.executor.shutdown.side_effect = lambda: self.closed.append("executor")
        use(patch.dict(sys.modules, {
            "rclpy": self.ros,
            "rclpy.signals": NS(SignalHandlerOptions=NS(NO="no-signals")),
            "rclpy.executors": NS(SingleThreadedExecutor=lambda: self.executor),
            "rclpy.qos": NS(QoSProfile=NS, ReliabilityPolicy=NS(RELIABLE="reliable"),
                            DurabilityPolicy=NS(VOLATILE="volatile")),
            "std_msgs.msg": NS(String=NS),
        }))
        use(patch.object(stop, "Thread", side_effect=self.thread))

    def thread(self, **kwargs):
        self.worker = Thread(**kwargs)
        return self.worker

    def spin(self, timeout_sec):
        try:
            data = self.queue.get(timeout=timeout_sec)
        except Empty:
            return
        callback = self.node.create_subscription.call_args.args[2]
        callback(NS(data=data))

    def test_exact_stop_is_sticky_and_other_text_never_triggers(self):
        signal = stop.StopInput()
        for data in ("开始", "下一步", "不要停止", "", "stopped"):
            signal.receive(NS(data=data))
            signal.check()
        signal.receive(NS(data="  停止\n"))
        for data in ("开始", ""):
            signal.receive(NS(data=data))
            with self.assertRaises(stop.StopRequested):
                signal.check()

    def test_listener_receives_stop_and_preserves_existing_driver_context(self):
        with self.assertRaises(stop.StopRequested), stop.listen() as signal:
            message, topic, _, qos = self.node.create_subscription.call_args.args
            self.assertIs(message, NS)
            self.assertEqual(topic, "/bayhack/voice_text")
            self.assertEqual(vars(qos), dict(depth=32, reliability="reliable", durability="volatile"))
            self.executor.add_node.assert_called_once_with(self.node)
            self.queue.put("暂停")
            self.queue.put("停止")
            self.assertTrue(signal.stopped.wait(2.))
            signal.check()
        self.assertFalse(self.worker.is_alive())
        self.assertEqual(self.closed, ["executor", "node"])
        self.ros.init.assert_not_called()
        self.ros.try_shutdown.assert_not_called()

    def test_owned_ros_is_closed_on_normal_exit_and_keyboard_interrupt(self):
        for interrupt in (False, True):
            with self.subTest(interrupt=interrupt):
                self.closed.clear()
                try:
                    with stop.listen(own_ros=True) as signal:
                        self.ros.init.assert_called_with(args=[], signal_handler_options="no-signals")
                        signal.check()
                        if interrupt:
                            raise KeyboardInterrupt
                except KeyboardInterrupt:
                    if not interrupt:
                        raise
                else:
                    self.assertFalse(interrupt)
                self.assertFalse(self.worker.is_alive())
                self.assertEqual(self.closed, ["executor", "node", "ros"])

    def test_ros_shutdown_and_executor_failure_propagate_to_control_thread(self):
        for online, reason in ((False, "ROS 已关闭"), (True, "transport failed")):
            with self.subTest(online=online):
                self.ros.ok.return_value = online
                self.executor.spin_once.side_effect = RuntimeError("transport failed")
                with stop.listen() as signal:
                    self.worker.join(timeout=2.)
                    self.assertFalse(self.worker.is_alive())
                    with self.assertRaisesRegex(RuntimeError, reason):
                        signal.check()

    def test_subscription_failure_unwinds_before_worker_starts(self):
        self.node.create_subscription.side_effect = RuntimeError("subscription failed")
        with self.assertRaisesRegex(RuntimeError, "subscription failed"), stop.listen(own_ros=True):
            self.fail()
        self.assertFalse(hasattr(self, "worker"))
        self.assertEqual(self.closed, ["node", "ros"])

    def test_executor_rejection_aborts_before_entering_session(self):
        self.executor.add_node.return_value = False
        with self.assertRaisesRegex(ValueError, "无法将语音订阅"), stop.listen(own_ros=True):
            self.fail()
        self.assertFalse(hasattr(self, "worker"))
        self.assertEqual(self.closed, ["executor", "node", "ros"])

    def test_stdout_failure_does_not_leave_a_listener_thread_running(self):
        with patch("builtins.print", side_effect=BrokenPipeError), self.assertRaises(BrokenPipeError), \
                stop.listen(own_ros=True):
            self.fail()
        self.assertFalse(self.worker.is_alive())
        self.assertEqual(self.closed, ["executor", "node", "ros"])

    def test_unconfirmed_worker_shutdown_cannot_report_success(self):
        with patch.object(stop, "Thread") as thread:
            thread.return_value.is_alive.return_value = True
            with self.assertRaisesRegex(ValueError, "未确认语音监听退出"), stop.listen():
                pass
            thread.return_value.join.assert_called_once_with(timeout=1)
        self.assertEqual(self.closed, ["executor", "node"])
