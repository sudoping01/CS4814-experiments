"""Drawing perception results over a camera image: masks, contours, boxes, labels, points."""

from __future__ import annotations

import cv2
import numpy as np

PALETTE = [(255, 99, 71), (65, 160, 255), (60, 200, 120), (255, 190, 40), (190, 110, 255), (255, 110, 190),
           (40, 210, 210), (240, 240, 90)]


def draw(rgb: np.ndarray, items: list[dict], title: str | None = None, numbered: bool = False) -> np.ndarray:
    """items: {"mask": HxW bool | None, "box": [x0,y0,x1,y1] | None, "label": str, "score": float | None,
    "point": [x, y] | None}. numbered: draw "1", "2", ... (set-of-mark prompting) instead of the labels."""
    img = np.asarray(rgb, np.uint8).copy()
    h, w = img.shape[:2]
    over = img.copy()
    for i, it in enumerate(items):
        col = PALETTE[i % len(PALETTE)]
        m = it.get("mask")
        if m is not None:
            m = np.asarray(m, bool)
            if m.shape != (h, w):
                m = cv2.resize(m.astype(np.uint8), (w, h), interpolation=cv2.INTER_NEAREST).astype(bool)
            over[m] = col
    img = cv2.addWeighted(over, 0.45, img, 0.55, 0)
    fs = max(0.4, w / 1400)
    for i, it in enumerate(items):
        col = PALETTE[i % len(PALETTE)]
        m = it.get("mask")
        if m is not None:
            m = np.asarray(m, np.uint8)
            if m.shape != (h, w):
                m = cv2.resize(m, (w, h), interpolation=cv2.INTER_NEAREST)
            cs, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            cv2.drawContours(img, cs, -1, col, 2, cv2.LINE_AA)
        box = it.get("box")
        if box is not None:
            x0, y0, x1, y1 = (int(round(v)) for v in box)
            cv2.rectangle(img, (x0, y0), (x1, y1), col, 2, cv2.LINE_AA)
            anchor = (x0, max(y0 - 6, 14))
        elif m is not None and m.any():
            ys, xs = np.nonzero(m)
            anchor = (int(xs.min()), max(int(ys.min()) - 6, 14))
        else:
            anchor = (10, 24 + 22 * i)
        pt = it.get("point")
        if pt is not None:
            cv2.drawMarker(img, (int(pt[0]), int(pt[1])), (255, 255, 255), cv2.MARKER_CROSS, 18, 3)
            cv2.drawMarker(img, (int(pt[0]), int(pt[1])), col, cv2.MARKER_CROSS, 16, 2)
        text = str(i + 1) if numbered else it.get("label", "")
        if not numbered and it.get("score") is not None:
            text += f" {it['score']:.2f}"
        _tag(img, text, anchor, col, fs * (1.4 if numbered else 1.0))
    if title:
        _tag(img, title, (8, h - 10), (30, 30, 30), fs, fg=(255, 255, 255))
    return img


def _tag(img, text, org, col, fs, fg=None):
    if not text:
        return
    (tw, th), base = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, fs, 1)
    x, y = org
    x = min(max(0, x), img.shape[1] - tw - 6)
    cv2.rectangle(img, (x, y - th - 6), (x + tw + 6, y + base - 2), col, -1)
    lum = 0.299 * col[0] + 0.587 * col[1] + 0.114 * col[2]
    cv2.putText(img, text, (x + 3, y - 3), cv2.FONT_HERSHEY_SIMPLEX, fs,
                fg or ((0, 0, 0) if lum > 140 else (255, 255, 255)), 1, cv2.LINE_AA)


def side_by_side(a: np.ndarray, b: np.ndarray, gap: int = 6) -> np.ndarray:
    h = max(a.shape[0], b.shape[0])
    pad = lambda x: np.pad(x, ((0, h - x.shape[0]), (0, 0), (0, 0)))  # noqa: E731
    return np.concatenate([pad(a), np.full((h, gap, 3), 255, np.uint8), pad(b)], axis=1)
