"""Attended switching between Seeed gravity compensation and position hold."""
import sys

from .rs import ENABLED_CODES, LIMITS, TOLERANCE, check_gripper_feedback, require
from .rs_ros import CONTROLLER_MISSING, DRIVER, PREFIX, has_unique_controller

HOLDING = "IDLE"
GUIDING = "GRAVITY_COMP"
START = PREFIX + "gravity_compensation/start"
STOP = PREFIX + "gravity_compensation/stop"
GRIPPER_FEEDBACK_LIMITS = (-0.5, LIMITS[-1][1])
STILL_SPAN_RAD = (0.008,) * 6 + (0.01,)
STILL_DURATION_NS = 350_000_000


class StationaryPositions:
    """Check actual encoder travel over three or more fresh sets of joint samples."""
    def __init__(self):
        self.started = None
        self.latest = None

    def reset(self):
        self.started = None

    def update(self, positions, stamps):
        if self.latest is not None:
            require(all(current >= last for current, last in zip(stamps, self.latest)), "反馈时间戳倒退")
        self.latest = stamps
        if self.started is None:
            self.started = self.last_group = stamps
            self.low = self.high = positions
            self.groups = 1
            return False
        low = tuple(map(min, self.low, positions))
        high = tuple(map(max, self.high, positions))
        if any(b - a > limit for a, b, limit in zip(low, high, STILL_SPAN_RAD)):
            self.reset()
            return False
        self.low, self.high = low, high
        if all(current > last for current, last in zip(stamps, self.last_group)):
            self.last_group = stamps
            self.groups += 1
        return self.groups >= 3 and all(current - first >= STILL_DURATION_NS
                                        for current, first in zip(stamps, self.started))


class GravityAssist:
    def __init__(self, driver, channel):
        from std_srvs.srv import Trigger

        self.driver = driver
        self.channel = channel
        self.request_type = Trigger.Request
        self.mode = HOLDING
        self._check_channel()
        self.gripper_opening = driver.state().positions[6]
        self._state(HOLDING)
        self.clients = {name: driver.node.create_client(Trigger, name) for name in (START, STOP)}

    def _check_channel(self):
        require(self.driver.identity() == self.channel,
                f"官方 RS 控制器使用的通道与请求的 {self.channel} 不符")

    def _state(self, expected, state=None):
        if state is None:
            state = self.driver.state()
        state.check(ENABLED_CODES, expected_state=expected)
        require(state.mode == "mit", "RS 重力补偿采样需要 MIT 控制模式")
        check_gripper_feedback(state.positions[6], GRIPPER_FEEDBACK_LIMITS)
        require(abs(state.positions[6] - self.gripper_opening) <= TOLERANCE[6],
                "夹爪开度已偏离本次采样的初始开度")
        return state

    def _check_service(self, endpoint):
        node = self.driver.node
        nodes = node.get_node_names_and_namespaces()
        require(has_unique_controller(nodes), CONTROLLER_MISSING)
        providers = []
        for name, namespace in set(nodes):
            services = dict(node.get_service_names_and_types_by_node(name, namespace))
            if endpoint in services:
                providers.append((name, namespace, services[endpoint]))
        require(providers == [(DRIVER, "/", ["std_srvs/srv/Trigger"])],
                f"服务 {endpoint} 的提供者须为唯一的官方 RS 控制器")

    def _stationary(self, expected, target=None):
        window = StationaryPositions()
        state = None

        def ready():
            nonlocal state
            state = self._state(expected)
            if target is not None and any(abs(a - b) > tol for a, b, tol in zip(state.positions, target, TOLERANCE)):
                window.reset()
                return False
            return window.update(state.positions, self.driver.feedback_stamps())

        phase = "切换前" if target is None else "切换后"
        self.driver.wait(ready, 3, f"{phase}未确认 {expected} 下七路编码器位置连续静止 0.35 秒")
        return state

    def _change(self, endpoint, before, after):
        require(self.mode is not None, "上次切换状态未确认，请现场核对控制器后重新打开采样")
        require(self.mode == before, f"当前采样模式为 {self.mode}，无法执行此切换")
        self._check_channel()
        client = self.clients[endpoint]
        self.driver.wait(client.service_is_ready, 2, f"官方服务不可用 {endpoint}")
        settled = self._stationary(before)
        self._check_service(endpoint)
        previous_status = self.driver.status
        # A lost or rejected reply can follow a partial hardware transition.
        self.mode = None
        future = client.call_async(self.request_type())
        self.driver.wait(future.done, 4, "重力补偿切换超时，控制器状态未确认")
        response = future.result()
        require(response is not None and response.success,
                f"官方控制器未确认切换，{getattr(response, 'message', '无响应')}")
        self.driver.wait(lambda: self.driver.status is not previous_status
                         and self.driver.status.state_machine == after,
                         2, f"未收到官方控制器的 {after} 状态")
        self._stationary(after, target=settled.positions)
        self.mode = after

    def start(self):
        self._change(START, HOLDING, GUIDING)

    def hold(self):
        require(self.mode != HOLDING, "当前已处于位置保持。按 G 确认进入重力补偿后再手导。")
        self._change(STOP, GUIDING, HOLDING)

    def ready_to_sample(self):
        if self.mode != HOLDING:
            return False
        try:
            self._state(HOLDING)
        except ValueError:
            return False
        return True

    def report_exit(self):
        if self.mode != HOLDING:
            print("采样已退出，官方控制器的重力补偿可能仍在运行。"
                  "请现场核对状态，并按 Seeed 流程恢复位置保持。", file=sys.stderr, flush=True)
