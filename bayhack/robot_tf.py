"""Read-only base-to-tool transforms from a sourced ROS 2 workspace."""
import numpy as np


def transform_matrix(translation, quaternion_xyzw):
    q = np.asarray(quaternion_xyzw, dtype=float)
    if not np.isfinite(q).all() or abs(np.linalg.norm(q) - 1.0) > 0.01:
        raise ValueError("ROS TF 四元数无效")
    x, y, z, w = q / np.linalg.norm(q)
    matrix = np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w), translation[0]],
        [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w), translation[1]],
        [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y), translation[2]],
        [0, 0, 0, 1],
    ])
    if not np.isfinite(matrix).all():
        raise ValueError("ROS TF 平移无效")
    return matrix


class RobotTF:
    def __init__(self, base_frame, tool_frame, *, node=None):
        self.base_frame = base_frame
        self.tool_frame = tool_frame
        self.node = node
        self.owns_node = node is None

    def __enter__(self):
        try:
            import rclpy
            from rclpy.time import Time
            from tf2_ros import Buffer, TransformException, TransformListener
        except ImportError as error:
            raise ValueError("请先在当前终端加载 ROS 2 Humble 和 Seeed 工作区") from error
        self.ros, self.time, self.exception = rclpy, Time, TransformException
        if self.owns_node:
            self.ros.init(args=[])
        try:
            if self.owns_node:
                self.node = self.ros.create_node("bayhack_handeye_tf")
            self.buffer = Buffer()
            self.listener = TransformListener(self.buffer, self.node, spin_thread=False)
            return self
        except BaseException:
            if self.owns_node:
                if self.node is not None:
                    self.node.destroy_node()
                self.ros.try_shutdown()
            raise

    def __exit__(self, *_):
        try:
            self.listener.unregister()
        finally:
            if self.owns_node:
                self.node.destroy_node()
                self.ros.try_shutdown()

    def read(self, host_epoch_s=None):
        for _ in range(8):
            self.ros.spin_once(self.node, timeout_sec=0.0)
        return self.lookup(host_epoch_s)

    def lookup(self, host_epoch_s=None):
        """Read the buffer directly when the shared node has already been spun."""
        try:
            msg = self.buffer.lookup_transform(self.base_frame, self.tool_frame, self.time())
        except self.exception:
            return None
        stamp_ns = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        now_ns = self.node.get_clock().now().nanoseconds
        if stamp_ns <= 0 or not -0.02 <= (now_ns - stamp_ns)*1e-9 <= 0.2:
            return None
        if host_epoch_s is not None and abs(stamp_ns*1e-9 - host_epoch_s) > 0.15:
            return None
        v, q = msg.transform.translation, msg.transform.rotation
        return stamp_ns, transform_matrix((v.x, v.y, v.z), (q.x, q.y, q.z, q.w))
