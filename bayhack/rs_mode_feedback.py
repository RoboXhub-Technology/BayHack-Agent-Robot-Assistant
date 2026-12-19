"""Read RobStride mode/fault bits when the ROS driver publishes placeholder 0s.

No commands, temperature thresholds or statistical health windows. Only type-2
status replies prove the running mode; type-24 active reports are excluded.
See motorbridge/motorbridge@v0.6.1 motor_abi/src/state_ffi.rs and the Seeed
hardware_manager.py fallback in get_joint_status_codes().
"""
import time

from .rs import MOTORS, require
from .rs_can_feedback import PassiveCAN

MAX_AGE_S = .30


class ModeFeedback:
    def __init__(self, channel):
        self.channel = channel
        self.samples = {}
        self.reader = None

    def __enter__(self):
        self.reader = PassiveCAN(self.channel, status_only=True).__enter__()
        return self

    def __exit__(self, *exc):
        if self.reader is not None:
            self.reader.__exit__(*exc)
            self.reader = None

    def poll(self):
        deadline = time.monotonic()+.003
        for _ in range(128):
            sample = self.reader.read(0.)
            if sample is None:
                break
            name = MOTORS[sample.motor_id-1]
            require(not sample.faults, f"{name} 实际 CAN 故障：{', '.join(sample.faults)}")
            self.samples[sample.motor_id] = sample
            if time.monotonic() >= deadline:
                break

    def ready(self):
        self.poll()
        now = time.monotonic()
        return (len(self.samples) == 7 and all(
            0 <= now-s.at <= MAX_AGE_S and s.mode == 2 for s in self.samples.values()))

    def diagnostic(self):
        now = time.monotonic()
        rows = []
        for motor, name in enumerate(MOTORS, 1):
            sample = self.samples.get(motor)
            if sample is None or not 0 <= now-sample.at <= MAX_AGE_S:
                rows.append(f"{name} 缺少新鲜类型 2 反馈")
            elif sample.mode != 2:
                mode = {0: "未使能/RESET", 1: "标定中"}.get(sample.mode, "未知模式")
                rows.append(f"{name} 实际模式 {sample.mode}（{mode}）")
        return "；".join(rows)

    def check(self):
        self.poll()
        message = self.diagnostic()
        require(not message, f"ROS 状态码为 0，CAN 复核未通过：{message}。请核对官方控制器使能状态。")
        return tuple(self.samples[i].mode for i in range(1, 8))
