"""Mirrored two-target palm display. Rendering and window events only."""
from __future__ import annotations

import math

import cv2


TARGET_X = (.32, .68)
RADIUS = .15
WINDOW = "BayHack | Palm wave"

# BGR. Dark outlines keep the markers legible on a bright camera image.
_INK = (41, 31, 18)
_WHITE = (247, 248, 247)
_MUTED = (201, 188, 168)
_GOLD = (61, 202, 255)
_MINT = (173, 240, 91)
_RED = (72, 81, 255)
_AA = cv2.LINE_AA


def _pill(view, left, right, y, radius, color):
    a, b = left + radius, right - radius
    cv2.rectangle(view, (a, y - radius), (b, y + radius), color, -1)
    for x in (a, b):
        cv2.circle(view, (x, y), radius, color, -1, _AA)


def draw(frame, *, live: bool, phase: str, palm: tuple | None, progress: float, remaining: float,
         wrist_deg: tuple[float, float] | None = None):
    """Render a mirrored frame. Wrist deltas are measured and target degrees from the start."""
    view = cv2.flip(frame, 1)
    h, w = view.shape[:2]
    scale = min(w / 640, h / 360)
    radius = round(min(w, h) * RADIUS)
    stage = {"left": 0, "right": 1, "moving": 2, "done": 2}[phase]
    progress = min(1., max(0., progress))

    def px(value):
        return round(value * scale)

    def label(value, x, y, size, color, bold=False):
        font = cv2.FONT_HERSHEY_SIMPLEX
        weight = max(1, px(2 if bold else 1))
        (width, height), _ = cv2.getTextSize(value, font, size * scale, weight)
        origin = x - width // 2, y + height // 2
        cv2.putText(view, value, origin, font, size * scale, color, weight, _AA)

    # Keep the center of each target clear for the palm cursor.
    centers = [(round(x * w), round(.5 * h)) for x in TARGET_X]
    tint = view.copy()
    for i, center in enumerate(centers):
        cv2.circle(tint, center, radius, _GOLD if i == stage else _INK, -1, _AA)
    cv2.addWeighted(tint, .16, view, .84, 0, dst=view)
    for i, (x, y) in enumerate(centers):
        active = i == stage
        color = _GOLD if active else _MINT if i < stage else _MUTED
        cv2.circle(view, (x, y), radius, _INK, px(6 if active else 3), _AA)
        cv2.circle(view, (x, y), radius, color, px(3 if active else 1), _AA)
        if active and progress:
            cv2.ellipse(view, (x, y), (radius, radius), -90, 0, 360 * progress,
                        _MINT, px(7), _AA)
        badge = y - radius - px(24)
        cv2.circle(view, (x, badge), px(15), _INK, -1, _AA)
        if i < stage:
            cv2.line(view, (x - px(6), badge), (x - px(2), badge + px(4)), _MINT, px(3), _AA)
            cv2.line(view, (x - px(2), badge + px(4)), (x + px(7), badge - px(5)), _MINT, px(3), _AA)
        else:
            if active:
                cv2.circle(view, (x, badge), px(13), color, -1, _AA)
            label(str(i + 1), x, badge, .56, _INK if active else color, True)

    if palm is not None:
        cursor = round(palm[0] * (w - 1)), round(palm[1] * (h - 1))
        for r, color in ((12, _INK), (10, _WHITE), (7, _INK), (5, _MINT)):
            cv2.circle(view, cursor, px(r), color, -1, _AA)

    # Labels sit inside opaque bands so the mode cannot disappear over a hand.
    executing = live and phase == "moving"
    bottom_radius = px(30 if executing else 21)
    top, bottom = px(31), h - px(10) - bottom_radius
    _pill(view, px(12), w - px(12), top, px(21), _INK)
    _pill(view, px(12), w - px(12), bottom, bottom_radius, _INK)
    _pill(view, px(18), px(126), top, px(15), _RED if live else _MINT)
    label("LIVE J6" if live else "PREVIEW", px(72), top, .55, _INK, True)
    label("KEEP CLEAR" if executing else "PALM WAVE", w // 2, top, .62,
          _GOLD if executing else _WHITE, True)
    label(f"{max(0., remaining):.1f} s", w - px(75), top, .61, _WHITE, True)
    label(f"{min(stage + 1, 2)} / 2", px(64), bottom, .57, _GOLD if stage < 2 else _MINT, True)
    label("Q / Esc  Exit", w - px(85), bottom, .45, _MUTED)

    if executing:
        # A submitted goal and its countdown do not establish displacement.
        if wrist_deg is not None and all(math.isfinite(v) for v in wrist_deg):
            measured, target = wrist_deg
            label("MEASURED / TARGET", w // 2, bottom - px(13), .45, _MUTED)
            label(f"J6 {measured:+.2f} / {target:+.2f} deg", w // 2, bottom + px(9),
                  .73, _MINT, True)
        else:
            label("Waiting for J6 feedback", w // 2, bottom, .61, _WHITE, True)
        return view

    if phase == "moving":
        hint = "Simulating wave"
    elif phase == "done":
        hint = "Wave complete" if live else "Preview complete"
    elif palm is None:
        hint = "Show one palm"
    elif progress:
        hint = "Hold still"
    else:
        hint = f"Move palm to {stage + 1}"
    label(hint, w // 2, bottom, .61, _WHITE, True)
    return view


class WaveView:
    """Small, resizable window. The caller handles all aborts."""

    def __enter__(self):
        self._shown = False
        cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL | cv2.WINDOW_GUI_NORMAL)
        try:
            cv2.resizeWindow(WINDOW, 640, 360)
        except BaseException:
            self.__exit__()
            raise
        return self

    def __exit__(self, *_):
        try:
            cv2.destroyWindow(WINDOW)
        except cv2.error:
            pass  # Some backends already destroyed the window on close.

    def _check_visible(self):
        try:
            if cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                raise KeyboardInterrupt
        except cv2.error as error:
            raise KeyboardInterrupt from error

    def poll(self):
        if cv2.waitKey(1) & 255 in (27, ord("q"), ord("Q")):
            raise KeyboardInterrupt
        if self._shown:
            self._check_visible()

    def show(self, frame, **kwargs):
        if self._shown:
            self._check_visible()  # imshow can reopen a window the user closed.
        cv2.imshow(WINDOW, draw(frame, **kwargs))
        self._shown = True
        self.poll()
