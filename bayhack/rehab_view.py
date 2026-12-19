"""Local training display. Clicks are requests for the session to validate."""
import cv2
import numpy as np


WINDOW = "BayHack | Palm Align"
_EXIT = (876, 14, 1004, 51)
_NEXT = (797, 492, 1004, 554)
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


def _video(canvas, sample):
    image = sample.frame.bgr
    h, w = image.shape[:2]
    ratio = min(704/w, 396/h)
    width, height = round(w*ratio), round(h*ratio)
    x, y = 20 + (704-width)//2, 73 + (396-height)//2
    # HighGUI reports mouse events in canvas pixels even in a resized window.
    view = canvas[y:y+height, x:x+width]
    cv2.resize(image, (width, height), dst=view, interpolation=cv2.INTER_LINEAR)
    scale = np.array((width / w, height / h))

    def pixels(points):
        return np.rint((np.asarray(points) + .5) * scale - .5).astype(np.int32)

    obs = sample.observation
    if obs.circle is not None:
        ring = pixels(obs.circle)
        cv2.polylines(view, [ring], True, _BG, 5, _AA)
        cv2.polylines(view, [ring], True, _MINT if obs.hit else _WHITE, 2, _AA)
    if obs.palm is not None:
        center = tuple(pixels(obs.palm))
        cv2.circle(view, center, 4, _BG, -1, _AA)
        cv2.circle(view, center, 2, _MINT, -1, _AA)
    if obs.tip is not None:
        u, v = map(int, pixels(obs.tip))
        for dx, dy in ((1, 0), (0, 1), (-1, 0), (0, -1)):
            a, b = (u+5*dx, v+5*dy), (u+14*dx, v+14*dy)
            cv2.line(view, a, b, _BG, 5, _AA)
            cv2.line(view, a, b, _GOLD, 2, _AA)
    return (x, y, x+width-1, y+height-1)


def _draw(sample, live, phase, score, progress, target):
    canvas = np.full((576, 1024, 3), _BG, np.uint8)
    # Keep labels and controls outside the unmirrored selection area.
    if sample is not None:
        rect = _video(canvas, sample)
    else:
        rect = None
    if phase == "waiting":
        _block(canvas, (160, 235, 595, 303), _PANEL)
        _label(canvas, "Waiting for fresh RGB-D", 199, 278, .85, _GOLD, 2)
    cv2.circle(canvas, (37, 32), 14, _MINT, 3, _AA)
    cv2.circle(canvas, (37, 32), 5, _GOLD, -1, _AA)
    _label(canvas, "PALM ALIGN", 67, 41, .83, _WHITE, 2)
    _label(canvas, "BAYHACK   /   GEMINI 336L", 264, 39, .53, _MUTED)
    _block(canvas, (688, 14, 856, 51), _CORAL if live else _MINT)
    _label(canvas, "LIVE ARM" if live else "CAMERA ONLY", 728 if live else 707, 39, .55, _BG, 2)
    _block(canvas, _EXIT, _PANEL)
    _label(canvas, "Q / Esc  Exit", 889, 39, .47)

    obs = sample.observation if phase != "waiting" else None
    _block(canvas, (743, 73, 1004, 468), _PANEL, 13)
    _label(canvas, "SCORE", 765, 107, .55, _MUTED)
    _label(canvas, f"{score:02d}", 763, 177, 2.26, _MINT, 4)
    for y in (203, 293, 382):
        cv2.line(canvas, (765, y), (982, y), _LINE, 1)
    _label(canvas, "TARGET", 765, 233, .5, _MUTED)
    name = target or "--"
    if not name.isascii() or cv2.getTextSize(name, cv2.FONT_HERSHEY_SIMPLEX, .7, 2)[0][0] > 220:
        name = "See terminal"
    _label(canvas, name, 765, 270, .7, _WHITE, 2)
    _label(canvas, "PROJECTED OFFSET", 765, 322, .5, _MUTED)
    offset = "--" if not obs or obs.distance_mm is None else f"{obs.distance_mm:.1f} mm"
    _label(canvas, offset, 765, 360, .86, _MINT if obs and obs.hit else _WHITE, 2)
    _label(canvas, "PALM DEPTH", 765, 411, .5, _MUTED)
    depth = "--" if not obs or obs.palm_depth_mm is None else f"{obs.palm_depth_mm:.0f} mm"
    _label(canvas, depth, 765, 449, .86, _WHITE, 2)

    instruction = obs.reason if obs and obs.circle is None else "Align the tip with the palm circle"
    title, detail = {
        "offline": ("Connecting to PC", "Waiting for the rehabilitation server. No moves queued."),
        "level": ("Waiting for a level", "Connected. Start a level on the PC."),
        "point": ("Point ready", "Waiting for the PC to send the next point."),
        "complete": ("Level complete", "Move your hand away. Waiting for the PC."),
        "waiting": ("Scoring paused", "No current depth frame. Keep the work area clear."),
        "select": ("Click the green tip", "Select the far end of the gripper in the camera image."),
        "check": ("Checking the arm", "Keep clear during the motor and position checks."),
        "clear": ("Move your hands away", "Keep the work area clear and wait for the check."),
        "ready": ("All hands clear?", "Click NEXT only when everyone is outside the work area."),
        "moving": ("Keep clear", "Use the physical E-stop to stop the arm."),
        "align": (instruction,
                  "20 mm diameter at palm depth. Projection only. Keep your distance."),
    }[phase]
    caution = phase in ("moving", "check", "clear")
    _label(canvas, title, 20, 511, .89, _GOLD if caution else _WHITE, 2)
    _label(canvas, detail, 21, 541, .54, _MUTED)
    if phase == "ready":
        _block(canvas, _NEXT, _MINT, 12)
        _label(canvas, "NEXT", 847, 532, .85, _BG, 2)
        cv2.arrowedLine(canvas, (936, 522), (962, 522), _BG, 3, _AA, tipLength=.35)
    if phase in ("clear", "align"):
        cv2.line(canvas, (22, 561), (1002, 561), _LINE, 6, _AA)
        fill = round(980 * min(1., max(0., progress)))
        if fill:
            cv2.line(canvas, (22, 561), (22+fill, 561), _MINT, 6, _AA)
    return canvas, rect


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

    def _mouse(self, event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and _inside(_EXIT, x, y):
            self._exit = True
        if not self._armed or self._pending or self._consumed:
            return
        phase, _, _, shape = self._context
        if phase not in ("select", "ready"):
            return
        h, w = shape
        # Stay inside the visible button, including its rounded corners.
        bounds = (_NEXT[0]+12, _NEXT[1], _NEXT[2]-12, _NEXT[3]) if phase == "ready" else self._rect
        if not _inside(bounds, x, y) or event == cv2.EVENT_LBUTTONDBLCLK:
            self._press = None
        elif event == cv2.EVENT_LBUTTONDOWN:
            self._press = (x, y)
        elif event == cv2.EVENT_LBUTTONUP and self._press:
            self._press = None
            if phase == "ready":
                self._pending = ("next", None)
                self._consumed = True
            else:
                left, top, right, bottom = bounds
                pixel = (int((x-left+.5)*w/(right-left+1)), int((y-top+.5)*h/(bottom-top+1)))
                self._pending = ("select", pixel)

    def show(self, sample, phase, score, progress, target):
        self._visible()  # imshow would otherwise reopen a closed window.
        context = phase, score, target, sample.frame.bgr.shape[:2] if sample else None
        if context != self._context:
            self._armed = self._consumed = False
            self._press = self._pending = None
        image, self._rect = _draw(sample, self.live, phase, score, progress, target)
        cv2.imshow(WINDOW, image)
        self._context = context

    def poll(self):
        key = cv2.waitKey(1) & 255
        self._visible()
        if self._exit or key in (27, ord("q"), ord("Q")):
            raise KeyboardInterrupt
        # Ignore input queued before the button was first painted by HighGUI.
        self._armed = self._context is not None
        event, self._pending = self._pending, None
        return event
