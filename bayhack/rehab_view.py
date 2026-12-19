"""Local training display. Clicks are requests for the session to validate."""
import cv2
import numpy as np

from .rehab_guide import caption
from .rehab_vision import PRESETS, Scoring, target_circle


WINDOW = "BayHack | Palm Align"
_EXIT = (876, 14, 1004, 51)
_NEXT = (797, 492, 1004, 554)
# Difficulty controls stay outside the NEXT area, even across a phase change.
_DIFFICULTY = (
    ("instant", (20, 510, 132, 560), "1  即时", "1  Instant"),
    ("easy", (142, 510, 254, 560), "2  轻松", "2  Easy"),
    ("standard", (264, 510, 376, 560), "3  标准", "3  Standard"),
)
_BG = (33, 23, 15)
_PANEL = (54, 39, 27)
_LINE = (85, 68, 51)
_WHITE = (244, 249, 250)
_MUTED = (206, 189, 168)
_MINT = (189, 243, 88)
_GOLD = (85, 200, 255)
_CORAL = (91, 108, 255)
_AA = cv2.LINE_AA


def _label(canvas, text, x, y, size, color=_WHITE, weight=1):
    cv2.putText(canvas, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, size, color, weight, _AA)


def _block(canvas, rect, color, radius=9):
    x, y, u, v = rect
    r = radius
    cv2.rectangle(canvas, (x+r, y), (u-r, v), color, -1)
    cv2.rectangle(canvas, (x, y+r), (u, v-r), color, -1)
    for cx in (x+r, u-r):
        for cy in (y+r, v-r):
            cv2.circle(canvas, (cx, cy), r, color, -1, _AA)


def _video(canvas, sample, phase, progress, scoring, inside):
    image = sample.frame.bgr
    h, w = image.shape[:2]
    ratio = min(704/w, 396/h)
    width, height = round(w*ratio), round(h*ratio)
    x, y = 20 + (704-width)//2, 73 + (396-height)//2
    view = canvas[y:y+height, x:x+width]
    cv2.resize(image, (width, height), dst=view, interpolation=cv2.INTER_LINEAR)
    if phase != "align":
        return

    def pixel(xy):
        return (round((xy[0]+.5)*width/w-.5), round((xy[1]+.5)*height/h-.5))

    # Draw against the actual image, never the canvas or the optical principal point.
    center, radius = target_circle(w, h, scoring)
    u, v = pixel(center)
    r = round(radius*ratio)
    for color, thickness in ((_BG, 5), (_WHITE, 2)):
        cv2.circle(view, (u, v), r, color, thickness, _AA)
        cv2.line(view, (u-7, v), (u+7, v), color, thickness, _AA)
        cv2.line(view, (u, v-7), (u, v+7), color, thickness, _AA)
    obs = sample.observation
    if obs.valid and obs.palm is not None:
        if inside and progress > 0:
            cv2.ellipse(view, (u, v), (r+5, r+5), -90., 0., 360.*progress, _MINT, 4, _AA)
        point = pixel(obs.palm)
        cv2.circle(view, point, 8, _BG, -1, _AA)
        cv2.circle(view, point, 5, _GOLD, -1, _AA)


def _alignment_panel(canvas, scoring):
    if scoring in PRESETS.values():
        cn, en = "切换难度　点击或按数字键", "Difficulty   Click or press 1, 2 or 3"
    else:
        cn = f"自定义半径 {scoring.radius_percent:g}%　按数字键切换"
        en = f"Custom radius {scoring.radius_percent:g}%   Press 1, 2 or 3"
    caption(canvas, cn, en, 20, 481, 18, _MUTED, _BG, 356)
    for name, rect, cn, en in _DIFFICULTY:
        fg, bg = (_BG, _MINT) if scoring == PRESETS[name] else (_WHITE, _PANEL)
        _block(canvas, rect, bg)
        caption(canvas, cn, en, rect[0]+14, 525, 21, fg, bg, 86)
    cv2.line(canvas, (398, 486), (398, 555), _LINE, 1)
    caption(canvas, "请将掌心对准画面中心", "Align your palm with the center",
            422, 485, 28, _WHITE, _BG, 582)
    hold = scoring.hold_seconds
    condition = f"黄点在白圈内停留 {hold:g} 秒得分" if hold else "黄点进入白圈即得分"
    english = f"Hold the dot in the ring for {hold:g} s" if hold else "Enter the ring to score instantly"
    caption(canvas, condition+"。深度仅供参考。", english+". Depth is optional.",
            422, 526, 20, _MUTED, _BG, 582)


_PROMPTS = {
    "waiting": ("正在等待相机和手部检测", "Waiting for camera and hand tracking",
                "请保持运动区净空，等待检测结果更新。", "Keep clear until tracking is ready."),
    "depth": ("请将手撤出运动区", "Move your hands away",
              "正在等待彩色与深度图像恢复同步，暂时无法换姿。", "Waiting for synchronized depth before the next move."),
    "offline": ("正在连接电脑", "Connecting to PC",
                "正在等待康复训练服务连接。", "Waiting for the rehabilitation server. No moves queued."),
    "level": ("等待开始训练", "Waiting for a level",
              "已连接，请在电脑上开始关卡。", "Connected. Start a level on the PC."),
    "point": ("等待下一点", "Waiting for a point",
              "请将手撤出画面，等待电脑发送下一点。", "Move your hands away and wait for the next point."),
    "complete": ("本关已完成", "Level complete",
                 "请将手撤出画面，等待电脑指令。", "Move your hands away and wait for the PC."),
    "check": ("正在检查机械臂", "Checking the arm",
              "正在检查电机和位置，请保持运动区净空。", "Keep clear during the motor and position checks."),
    "clear": ("请将手撤出画面和运动区", "Move your hands away",
              "请保持运动区净空，等待检查完成。", "Keep the work area clear and wait for the check."),
    "auto_clear": ("请收手，准备自动换姿", "Retract your hands for automatic movement",
                   "请保持在运动区外，等待检查完成。", "Stay outside the work area while the arm is checked."),
    "auto_withdrawal": ("已得分，请将双手撤出画面", "Point scored. Move both hands out of view",
                        "连续 3 秒未检测到手后开始换姿。请保持在运动区外。",
                        "The arm changes pose after 3 hand-free seconds. Stay outside the work area."),
    "return_clear": ("训练已结束，请将双手撤出画面", "Training ended. Move both hands out of view",
                     "连续 3 秒未检测到手后开始回折叠位。请保持在运动区外。",
                     "The arm folds after 3 hand-free seconds. Stay outside the work area."),
    "auto_ready": ("正在核对换姿路径", "Checking the next path",
                   "请保持双手撤离和运动区净空。", "Keep hands away and the work area clear."),
    "ready": ("请确认运动区已净空", "All hands clear?",
              "现场确认所有人已撤离后，点击 NEXT 换姿。", "Click NEXT only when everyone is outside the work area."),
    "moving": ("机械臂正在换姿，请勿靠近", "Arm moving. Keep clear",
               "紧急情况请使用实体急停按钮。", "Use the physical E-stop to stop the arm."),
    "verifying": ("轨迹已结束，正在核验到位", "Trajectory finished. Checking position",
                  "请继续收手，看到白圈后再开始。", "Keep your hands out of view until the white circle appears."),
    "rearm": ("机械臂已到位，请先收手", "Arm in position. Retract your hands",
              "保持双手退出画面，白圈出现后再伸手。", "Move your hands out of view and wait for the white circle."),
}


def _draw(sample, live, phase, score, progress, target, scoring=Scoring()):
    canvas = np.full((576, 1024, 3), _BG, np.uint8)
    obs = sample.observation if sample and phase == "align" and sample.observation.valid else None
    inside = False
    if sample is not None:
        h, w = sample.frame.bgr.shape[:2]
        inside = obs is not None and obs.inside(w, h, scoring)
        _video(canvas, sample, phase, progress, scoring, inside)
    else:
        _label(canvas, "Connecting to Gemini 336L...", 177, 277, .8, _MUTED)
    cv2.circle(canvas, (37, 32), 14, _MINT, 3, _AA)
    cv2.circle(canvas, (37, 32), 5, _GOLD, -1, _AA)
    _label(canvas, "PALM ALIGN", 67, 41, .83, _WHITE, 2)
    _label(canvas, "BAYHACK   /   GEMINI 336L", 264, 39, .53, _MUTED)
    _block(canvas, (688, 14, 856, 51), _CORAL if live else _MINT)
    _label(canvas, "LIVE ARM" if live else "CAMERA ONLY", 728 if live else 707, 39, .55, _BG, 2)
    _block(canvas, _EXIT, _PANEL)
    _label(canvas, "Q / Esc  Exit", 889, 39, .47)

    _block(canvas, (743, 73, 1004, 468), _PANEL, 13)
    caption(canvas, "得分", "SCORE", 765, 91, 19, _MUTED, _PANEL, 217)
    _label(canvas, f"{score:02d}", 763, 177, 2.26, _MINT, 4)
    for y in (203, 293, 382):
        cv2.line(canvas, (765, y), (982, y), _LINE, 1)
    if target:
        caption(canvas, "目标点位", "TARGET", 765, 219, 18, _MUTED, _PANEL, 217)
        if not target.isascii() or cv2.getTextSize(target, cv2.FONT_HERSHEY_SIMPLEX, .7, 2)[0][0] > 220:
            target = "See terminal"
        _label(canvas, target, 765, 270, .7, _WHITE, 2)
    else:
        caption(canvas, "目标半径", "TARGET RADIUS", 765, 219, 18, _MUTED, _PANEL, 217)
        radius = target_circle(w, h, scoring)[1] if sample else None
        _label(canvas, "--" if radius is None else f"{radius:.1f} px", 765, 270, .86, _WHITE, 2)
    caption(canvas, "掌心偏差", "CENTER OFFSET", 765, 306, 18, _MUTED, _PANEL, 217)
    offset = "--" if not obs or obs.distance_px is None else f"{obs.distance_px:.1f} px"
    _label(canvas, offset, 765, 360, .86, _MINT if inside else _WHITE, 2)
    caption(canvas, "参考深度", "PALM DEPTH", 765, 395, 18, _MUTED, _PANEL, 217)
    depth = "--" if not obs or obs.palm_depth_mm is None else f"{obs.palm_depth_mm:.0f} mm"
    _label(canvas, depth, 765, 449, .86, _WHITE, 2)

    if phase == "align":
        _alignment_panel(canvas, scoring)
        return canvas
    title, title_en, detail, detail_en = _PROMPTS[phase]
    caution = phase in ("moving", "verifying", "rearm", "check", "clear",
                        "auto_clear", "auto_withdrawal", "return_clear", "auto_ready", "depth", "waiting")
    available = 750 if phase == "ready" else 980
    caption(canvas, title, title_en, 20, 485, 28, _GOLD if caution else _WHITE, _BG, available)
    caption(canvas, detail, detail_en, 20, 524, 20, _MUTED, _BG, available)
    if phase == "ready":
        _block(canvas, _NEXT, _MINT, 12)
        _label(canvas, "NEXT", 847, 532, .85, _BG, 2)
        cv2.arrowedLine(canvas, (936, 522), (962, 522), _BG, 3, _AA, tipLength=.35)
    if phase in ("clear", "auto_clear", "auto_withdrawal", "return_clear", "rearm"):
        cv2.line(canvas, (22, 561), (1002, 561), _LINE, 6, _AA)
        fill = round(980 * min(1., max(0., progress)))
        if fill:
            cv2.line(canvas, (22, 561), (22+fill, 561), _MINT, 6, _AA)
    return canvas


def _inside(rect, x, y):
    return rect[0] <= x <= rect[2] and rect[1] <= y <= rect[3]


class GameView:
    """Pump events on the main thread. A change of phase invalidates pending clicks."""

    def __init__(self, live: bool):
        self.live = live
        self._context = self._pending = self._press = None
        self._armed = self._exit = self._consumed = False

    def __enter__(self):
        cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL | cv2.WINDOW_GUI_NORMAL)
        try:
            cv2.resizeWindow(WINDOW, 768, 432)
            cv2.setMouseCallback(WINDOW, self._mouse)
        except BaseException:
            self.__exit__()
            raise
        return self

    def __exit__(self, *_):
        self._armed = False
        try:
            cv2.destroyWindow(WINDOW)
        except cv2.error:
            pass

    def _visible(self):
        try:
            if self._context and cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                raise KeyboardInterrupt
        except cv2.error as exc:
            raise KeyboardInterrupt from exc

    def _button(self, x, y):
        if self._context[3] is None:
            return None
        if self._context[0] == "align":
            for name, rect, _, _ in _DIFFICULTY:
                if _inside(rect, x, y):
                    return "difficulty", name
        if self._context[0] == "ready":
            # Stay inside the visible button, including its rounded corners.
            bounds = (_NEXT[0]+12, _NEXT[1], _NEXT[2]-12, _NEXT[3])
            if _inside(bounds, x, y):
                return "next", None
        return None

    def _mouse(self, event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and _inside(_EXIT, x, y):
            self._exit = True
        if not self._armed or self._pending or self._consumed:
            return
        button = self._button(x, y)
        if event == cv2.EVENT_LBUTTONDOWN:
            self._press = button
        elif button != self._press or event == cv2.EVENT_LBUTTONDBLCLK:
            self._press = None
        elif event == cv2.EVENT_LBUTTONUP and self._press:
            self._pending = self._press
            self._press = None
            self._consumed = button[0] == "next"

    def show(self, sample, phase, score, progress, target, scoring=Scoring()):
        self._visible()  # imshow would otherwise reopen a closed window.
        context = phase, score, target, sample.frame.bgr.shape[:2] if sample else None, scoring
        if context != self._context:
            self._armed = self._consumed = False
            self._press = self._pending = None
        cv2.imshow(WINDOW, _draw(sample, self.live, phase, score, progress, target, scoring))
        self._context = context

    def poll(self):
        key = cv2.waitKey(1) & 255
        self._visible()
        if self._exit or key in (27, ord("q"), ord("Q")):
            raise KeyboardInterrupt
        if (self._armed and self._context[0] == "align" and self._context[3] is not None
                and ord("1") <= key <= ord("3")):
            self._press = self._pending = None
            return "difficulty", _DIFFICULTY[key-ord("1")][0]
        # Ignore input queued before the button was first painted by HighGUI.
        self._armed = self._context is not None
        event, self._pending = self._pending, None
        return event
