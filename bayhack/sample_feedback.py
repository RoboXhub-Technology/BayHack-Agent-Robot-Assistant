"""Explain why a hand-eye sample is pending without issuing arm commands."""


class SampleFeedback:
    def __init__(self):
        self.reset()

    def reset(self):
        self.had_tip = False
        self.message = ""

    def _wait(self, prompt, message):
        self.message = message
        return None, prompt

    def evaluate(self, tips, camera, frame, tf, stable, recorded, *, ready=True):
        from .handeye_capture import Observation, new_pose

        def reject(prompt, message):
            stable.update(None)
            return self._wait(prompt, message)

        if not ready:
            return reject("Waiting for arm", "采样暂停，等待机械臂停稳并确认状态。")
        if frame is None:
            return reject("Waiting for RGB-D", "等待同步的彩色和深度图像。")
        if len(tips) == 0:
            if self.had_tip:
                return reject("Tips lost - reselect", "指尖跟踪丢失，请重新点选两处相同的纹理点。")
            return reject("Click both tips", "请依次点击两个夹爪指尖。")
        self.had_tip = True
        if len(tips) != 2:
            return reject("Click second tip", "请点击第二个夹爪指尖。")
        if tf is None:
            return reject("Waiting for fresh TF", "未收到与图像同步的有效 TF，请检查位姿发布和时间戳。")
        points = [camera.point(tip, frame.depth_m) for tip in tips]
        if all(point is None for point in points):
            return reject("Both depths invalid", "两处指尖深度均无效，请检查遮挡或重新点选。")
        for i, point in enumerate(points, 1):
            if point is None:
                return reject(f"Tip {i} depth invalid", f"第 {i} 个指尖深度无效，请检查遮挡或重新点选。")

        stamp, transform = tf
        observation = Observation(frame.received_at, stamp, frame.device_us, (points[0] + points[1]) * .5,
                                  transform, [list(map(float, p)) for p in tips])
        candidate = stable.update(observation)
        if candidate is None:
            window = stable.window
            if window[-1] is not observation:
                return self._wait("Waiting for new TF", "TF 时间戳重复，等待下一组位姿。")
            elapsed = window[-1].timestamp - window[0].timestamp
            if len(window) >= 6 and elapsed >= .35:
                return self._wait("Depth or pose unstable", "指尖深度或机械臂位姿仍在变化，等待稳定。")
            return self._wait(f"Checking {len(window)} poses  {elapsed:.2f}s",
                              f"已收到 {len(window)} 组位姿，跨度 {elapsed:.2f} 秒。需至少 6 组且跨度达到 0.35 秒。")
        if not new_pose(candidate.base_from_tool, recorded):
            return self._wait("Pose already recorded", "该姿态已采集，相近姿态不会重复保存。")
        self.message = "指尖深度和位姿已稳定。"
        return candidate, "Stable sample"
