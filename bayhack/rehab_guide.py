"""Cached Chinese captions with a plain OpenCV fallback for the Jetson."""
from functools import lru_cache
from pathlib import Path

import cv2
import numpy as np


_FONTS = (
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc",
    "/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf",
    "C:/Windows/Fonts/msyh.ttc",
)


@lru_cache(maxsize=8)
def _font(size):
    try:
        from PIL import ImageFont
    except ImportError:
        return None
    for path in _FONTS:
        if Path(path).is_file():
            try:
                return ImageFont.truetype(path, size, index=2 if "NotoSansCJK" in path else 0)
            except OSError:
                continue
    return None


@lru_cache(maxsize=64)
def _caption(text, size, color, background):
    font = _font(size)
    if font is None:
        return None
    mask = font.getmask(text, mode="L")
    alpha = np.asarray(mask, dtype=np.uint8).reshape(mask.size[::-1])[..., None] / 255.
    return (np.asarray(color)*alpha + np.asarray(background)*(1-alpha)).astype(np.uint8)


def caption(canvas, cn, en, x, y, size, color, background, width):
    """Cache static Chinese text. Plain OpenCV installations use the English label."""
    tile = _caption(cn, size, color, background)
    if tile is not None and tile.shape[1] <= width:
        h, w = tile.shape[:2]
        canvas[y:y+h, x:x+w] = tile
        return
    font = cv2.FONT_HERSHEY_SIMPLEX
    weight = 2 if size >= 26 else 1
    scale = min(size / 32., width / cv2.getTextSize(en, font, 1., weight)[0][0])
    cv2.putText(canvas, en, (x, y+round(.82*size)), font, scale, color, weight, cv2.LINE_AA)
