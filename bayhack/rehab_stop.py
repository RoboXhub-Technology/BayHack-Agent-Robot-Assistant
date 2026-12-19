"""An independent ROS executor for stop-only voice input."""
from contextlib import contextmanager, ExitStack
import os
from threading import Event, Thread

from .rs import require

TOPIC = "/bayhack/voice_text"


class StopRequested(KeyboardInterrupt):
    pass


class StopInput:
    def __init__(self):
        self.stopped = Event()
        self.failure = None

    def receive(self, msg):
        if msg.data.strip() == "停止":
            self.stopped.set()

    def check(self):
        if self.failure:
            raise RuntimeError(f"语音监听意外退出，{self.failure}") from self.failure
        if self.stopped.is_set():
            raise StopRequested("收到语音停止指令")


@contextmanager
def listen(*, own_ros=False):
    """Use a separate node. Driver.wait can be busy with discovery or a goal."""
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from std_msgs.msg import String

    signal = StopInput()
    closing = Event()
    with ExitStack() as stack:
        if own_ros:
            from rclpy.signals import SignalHandlerOptions
            rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
            stack.callback(rclpy.try_shutdown)
        node = rclpy.create_node(f"bayhack_rehab_stop_{os.getpid()}", use_global_arguments=False)
        stack.callback(node.destroy_node)
        qos = QoSProfile(depth=32, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
        node.create_subscription(String, TOPIC, signal.receive, qos)
        executor = SingleThreadedExecutor()
        stack.callback(executor.shutdown)
        require(executor.add_node(node), "无法将语音订阅加入 ROS 执行器")

        def watch():
            try:
                while not closing.is_set() and not signal.stopped.is_set():
                    require(rclpy.ok(), "ROS 已关闭")
                    executor.spin_once(timeout_sec=.015)
            except Exception as exc:
                signal.failure = exc

        worker = Thread(target=watch, daemon=True, name="rehab-stop")
        worker.start()
        try:
            print(f"监听 {TOPIC}，std_msgs/msg/String，可靠传输。收到“停止”退出。", flush=True)
            yield signal
        finally:
            closing.set()
            worker.join(timeout=1)
            require(not worker.is_alive(), "未确认语音监听退出")
