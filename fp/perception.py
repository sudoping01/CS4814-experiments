"""The study's perception provider: it stands in for ASPIRE's SAM 3 client (same methods, same results).

Per call: preprocess the camera image (fp.preprocess), segment with the chosen backend, log the call
(time, masks, scores, image quality) and draw it for the live view and the run folder.

Backends:
- sam3          SAM 3 text-prompted segmentation (ASPIRE's default; service on :8114)
- vlm_grabcut   no SAM: the model draws a box, GrabCut (graph-cut, colour GMMs) segments inside it
- vlm_region    no SAM: the model points, region growing on depth + colour edges grows the mask
"""

from __future__ import annotations

import dataclasses
import os
import time

import cv2
import numpy as np
from cap_harness.contracts import ApiError, ErrorCode, Segmentation, SegmentationSet
from cap_harness.providers.sam3.client import DEFAULT_SAM3_URL, Sam3Provider

from . import annotate, llm, preprocess
from .common import Live

BACKENDS = ("sam3", "vlm_grabcut", "vlm_region")


class StudyProvider:
    def __init__(self, backend: str, preprocessing: str, seed: int, live: Live, run_dir, base_url: str | None = None):
        if backend not in BACKENDS:
            raise ValueError(f"backend must be one of {BACKENDS}")
        preprocess.parse(preprocessing)                       # fail early on a bad spec
        self.backend, self.pre, self.seed, self.live = backend, preprocessing, seed, live
        self.sam = Sam3Provider(base_url=base_url or os.environ.get("CAP_HARNESS_SAM3_URL", DEFAULT_SAM3_URL))
        self.dir = run_dir / "perception"
        self.dir.mkdir(parents=True, exist_ok=True)
        self.calls: list[dict] = []

    # ASPIRE's provider surface
    @property
    def base_url(self) -> str:
        return self.sam.base_url

    def health(self) -> bool:
        return self.sam.health() if self.backend == "sam3" else True

    def segment_text(self, observation, query: str) -> SegmentationSet:
        return self._call("text", observation, query)

    def segment_points(self, observation, points_px, *, point_labels=None) -> SegmentationSet:
        return self._call("points", observation, np.asarray(points_px, float), point_labels)

    # ------------------------------------------------------------------
    def _call(self, kind, observation, query, point_labels=None) -> SegmentationSet:
        i = len(self.calls)
        raw = np.asarray(observation.rgb, np.uint8)
        t0 = time.perf_counter()
        proc = preprocess.apply(raw, self.pre, seed=self.seed * 1000 + i)
        t_pre = time.perf_counter() - t0
        obs = dataclasses.replace(observation, rgb=proc)
        extra: dict = {}
        t1 = time.perf_counter()
        try:
            if self.backend == "sam3":
                res = (self.sam.segment_text(obs, query) if kind == "text"
                       else self.sam.segment_points(obs, query, point_labels=point_labels))
            elif kind == "points":
                res = self._from_points(obs, [list(p) for p in query], "points", extra)
            elif self.backend == "vlm_grabcut":
                res = self._vlm_grabcut(obs, query, extra)
            else:
                res = self._vlm_region(obs, query, extra)
        except Exception as e:                                     # a backend error is a perception failure
            res = SegmentationSet(ok=False, error=ApiError(code=ErrorCode.PERCEPTION_FAILED,
                                                           message=f"{self.backend}: {type(e).__name__}: {e}"))
        t_seg = time.perf_counter() - t1
        segs = list(res.segmentations) if res.ok else []
        q = query if kind == "text" else f"{len(query)} point(s)"
        rec = {"i": i, "call": kind, "query": q, "backend": self.backend, "preprocessing": self.pre or "none",
               "ok": bool(res.ok), "n": len(segs), "score": float(segs[0].score) if segs else None,
               "area_px": int(np.asarray(segs[0].mask).sum()) if segs else 0,
               "error": (res.error.message if res.error else None), "t_pre_s": round(t_pre, 4),
               "t_seg_s": round(t_seg, 4), "img": preprocess.image_stats(proc),
               "psnr_db": None if not self.pre or self.pre == "none" else round(preprocess.psnr(raw, proc), 2),
               **extra}
        self.calls.append(rec)
        items = [{"mask": s.mask, "box": s.box_xyxy if s.box_xyxy is not None and np.size(s.box_xyxy) == 4 else None,
                  "label": s.label, "score": float(s.score)} for s in segs[:3]]
        if extra.get("vlm_point"):
            items = items or [{"label": q}]
            items[0]["point"] = extra["vlm_point"]
        title = f"#{i + 1} {self.backend} | {self.pre or 'raw'} | \"{q}\" | " + (
            f"{len(segs)} mask(s), {t_seg:.2f}s" if res.ok else f"FAILED: {(rec['error'] or '')[:60]}")
        vis = annotate.draw(proc, items, title=title)
        jpg_path = self.dir / f"{i:03d}.jpg"
        cv2.imwrite(str(jpg_path), cv2.cvtColor(vis, cv2.COLOR_RGB2BGR))
        self.live.frame("perception", vis)
        self.live.event("perception", **{k: v for k, v in rec.items() if k != "img"}, image=jpg_path.name)
        return res

    # ---------------- no-SAM backends ----------------
    def _ok(self, obs, mask, label, score, box=None) -> SegmentationSet:
        mask = np.asarray(mask, bool)
        if mask.sum() < 30:
            return SegmentationSet(ok=False, error=ApiError(code=ErrorCode.NO_SEGMENTATION,
                                                            message=f"{self.backend}: mask too small for {label!r}"))
        if box is None:
            ys, xs = np.nonzero(mask)
            box = [xs.min(), ys.min(), xs.max(), ys.max()]
        return SegmentationSet(ok=True, segmentations=[Segmentation(
            mask=mask, label=label, score=float(score), camera_name=obs.frame, frame=obs.frame,
            box_xyxy=np.asarray(box, np.float64))], diagnostics={"provider": self.backend, "query": label})

    def _vlm_grabcut(self, obs, query, extra) -> SegmentationSet:
        b, usage = llm.box(obs.rgb, query)
        extra["vlm_tokens"] = usage.get("totalTokenCount")
        if b is None:
            return SegmentationSet(ok=False, error=ApiError(code=ErrorCode.NO_SEGMENTATION,
                                                            message=f"the model did not find {query!r}"))
        extra["vlm_box"] = [round(v, 1) for v in b]
        h, w = obs.rgb.shape[:2]
        x0, y0, x1, y1 = (int(round(v)) for v in b)
        x0, y0, x1, y1 = max(0, x0), max(0, y0), min(w - 1, x1), min(h - 1, y1)
        if x1 - x0 < 4 or y1 - y0 < 4:
            return self._ok(obs, np.zeros((h, w), bool), query, 0.0)
        mask = np.zeros((h, w), np.uint8)
        bgd, fgd = np.zeros((1, 65), np.float64), np.zeros((1, 65), np.float64)
        bgr = cv2.cvtColor(np.asarray(obs.rgb, np.uint8), cv2.COLOR_RGB2BGR)
        cv2.grabCut(bgr, mask, (x0, y0, x1 - x0, y1 - y0), bgd, fgd, 5, cv2.GC_INIT_WITH_RECT)
        fg = (mask == cv2.GC_FGD) | (mask == cv2.GC_PR_FGD)
        fg = _largest_component(fg)
        frac = float(fg.sum()) / max(1, (x1 - x0) * (y1 - y0))
        return self._ok(obs, fg, query, score=min(1.0, frac + 0.3), box=[x0, y0, x1, y1])

    def _vlm_region(self, obs, query, extra) -> SegmentationSet:
        p, usage = llm.point(obs.rgb, query)
        extra["vlm_tokens"] = usage.get("totalTokenCount")
        if p is None:
            return SegmentationSet(ok=False, error=ApiError(code=ErrorCode.NO_SEGMENTATION,
                                                            message=f"the model did not find {query!r}"))
        extra["vlm_point"] = [round(v, 1) for v in p]
        return self._from_points(obs, [p], query, extra)

    def _from_points(self, obs, pts, label, extra) -> SegmentationSet:
        mask = np.zeros(obs.rgb.shape[:2], bool)
        for p in pts:
            mask |= region_grow(np.asarray(obs.rgb, np.uint8), np.asarray(obs.depth_m, np.float32), p)
        return self._ok(obs, mask, label, score=0.5)


def region_grow(rgb: np.ndarray, depth: np.ndarray, seed_xy, depth_step=0.006, max_radius=160) -> np.ndarray:
    """Classical segmentation from one pixel: flood fill bounded by depth discontinuities (neighbour depth
    jump > depth_step metres), colour edges (Canny on a bilateral-filtered image) and a radius."""
    h, w = depth.shape
    x, y = int(round(seed_xy[0])), int(round(seed_xy[1]))
    if not (0 <= x < w and 0 <= y < h):
        return np.zeros((h, w), bool)
    d = np.where(np.isfinite(depth), depth, 0).astype(np.float32)
    jump = np.maximum(np.abs(np.diff(d, axis=0, append=d[-1:])), np.abs(np.diff(d, axis=1, append=d[:, -1:])))
    smooth = cv2.bilateralFilter(rgb, 7, 40, 7)
    edges = cv2.Canny(cv2.cvtColor(smooth, cv2.COLOR_RGB2GRAY), 40, 110) > 0
    barrier = (jump > depth_step) | edges | (d <= 0)
    yy, xx = np.ogrid[:h, :w]
    barrier |= (xx - x) ** 2 + (yy - y) ** 2 > max_radius ** 2
    if barrier[y, x]:                                           # the point landed on an edge: nearest free pixel
        free = np.argwhere(~barrier[max(0, y - 6):y + 7, max(0, x - 6):x + 7])
        if not len(free):
            return np.zeros((h, w), bool)
        y, x = int(free[0][0] + max(0, y - 6)), int(free[0][1] + max(0, x - 6))
    ff = np.zeros((h + 2, w + 2), np.uint8)
    ff[1:-1, 1:-1] = barrier.astype(np.uint8)
    img = np.zeros((h, w), np.uint8)
    cv2.floodFill(img, ff, (x, y), 255, flags=4 | (255 << 8) | cv2.FLOODFILL_MASK_ONLY)
    grown = ff[1:-1, 1:-1] == 255
    grown = cv2.dilate(grown.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0   # take back the edge pixels
    return grown


def _largest_component(m: np.ndarray) -> np.ndarray:
    n, lab, stats, _ = cv2.connectedComponentsWithStats(m.astype(np.uint8), 8)
    if n <= 1:
        return m
    k = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    return lab == k
