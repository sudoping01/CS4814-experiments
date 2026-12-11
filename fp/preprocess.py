"""Image preprocessing applied to the camera image before perception sees it.

Two families:
- degradations (what a real camera does to an image): noise, blur, low light, JPEG compression;
- enhancements (classical image processing): CLAHE contrast, denoising, sharpening, gamma correction.
They chain: "noise:25+denoise" degrades, then restores. Each op is deterministic given its
parameters and the episode seed, so a condition is repeatable.

Only perception sees the processed image. The robot, the simulator and the recorded videos keep
the raw render; the page shows the processed image in the perception view.
"""

from __future__ import annotations

import cv2
import numpy as np

DEFAULTS = {"noise": 20.0, "blur": 7.0, "dark": 0.35, "jpeg": 15.0, "clahe": 2.0, "denoise": 10.0,
            "sharpen": 1.0, "gamma": 0.5, "downscale": 4.0}

HELP = {
    "none": "the raw render",
    "noise": "Gaussian sensor noise, sigma in grey levels (0-255)",
    "blur": "Gaussian blur, kernel size in pixels (defocus, motion)",
    "dark": "low light: intensity times the factor, plus a little noise",
    "jpeg": "JPEG compression at this quality (blocking, ringing)",
    "downscale": "downsample by this factor and back up (low resolution)",
    "clahe": "CLAHE on the L channel (local contrast), clip limit",
    "denoise": "non-local means denoising, filter strength",
    "sharpen": "unsharp mask, amount",
    "gamma": "gamma correction, exponent (<1 brightens dark images)",
}


def parse(spec: str | None) -> list[tuple[str, float]]:
    """'noise:25+denoise' -> [('noise', 25.0), ('denoise', 10.0)]; '' / 'none' -> []."""
    ops = []
    for part in (spec or "").replace(" ", "").split("+"):
        if not part or part == "none":
            continue
        name, _, val = part.partition(":")
        if name not in DEFAULTS:
            raise ValueError(f"unknown preprocessing op {name!r} (known: {', '.join(DEFAULTS)})")
        ops.append((name, float(val) if val else DEFAULTS[name]))
    return ops


def apply(rgb: np.ndarray, spec: str | None, seed: int = 0) -> np.ndarray:
    img = np.asarray(rgb, np.uint8).copy()
    rng = np.random.default_rng(seed)
    for name, v in parse(spec):
        img = _OPS[name](img, v, rng)
    return img


def _noise(img, sigma, rng):
    return np.clip(img.astype(np.float32) + rng.normal(0, sigma, img.shape), 0, 255).astype(np.uint8)


def _blur(img, k, rng):
    k = max(1, int(k)) | 1
    return cv2.GaussianBlur(img, (k, k), 0)


def _dark(img, f, rng):
    out = img.astype(np.float32) * f + rng.normal(0, 4.0, img.shape)   # shot noise shows in the dark
    return np.clip(out, 0, 255).astype(np.uint8)


def _jpeg(img, q, rng):
    ok, buf = cv2.imencode(".jpg", cv2.cvtColor(img, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, int(q)])
    return cv2.cvtColor(cv2.imdecode(buf, cv2.IMREAD_COLOR), cv2.COLOR_BGR2RGB)


def _downscale(img, f, rng):
    h, w = img.shape[:2]
    small = cv2.resize(img, (max(1, int(w / f)), max(1, int(h / f))), interpolation=cv2.INTER_AREA)
    return cv2.resize(small, (w, h), interpolation=cv2.INTER_LINEAR)


def _clahe(img, clip, rng):
    lab = cv2.cvtColor(img, cv2.COLOR_RGB2LAB)
    lab[..., 0] = cv2.createCLAHE(clipLimit=clip, tileGridSize=(8, 8)).apply(lab[..., 0])
    return cv2.cvtColor(lab, cv2.COLOR_LAB2RGB)


def _denoise(img, h, rng):
    return cv2.fastNlMeansDenoisingColored(img, None, h, h, 7, 21)


def _sharpen(img, amount, rng):
    blur = cv2.GaussianBlur(img, (0, 0), 2.0)
    return cv2.addWeighted(img, 1 + amount, blur, -amount, 0)


def _gamma(img, g, rng):
    lut = np.clip(((np.arange(256) / 255.0) ** g) * 255.0, 0, 255).astype(np.uint8)
    return cv2.LUT(img, lut)


_OPS = {"noise": _noise, "blur": _blur, "dark": _dark, "jpeg": _jpeg, "downscale": _downscale,
        "clahe": _clahe, "denoise": _denoise, "sharpen": _sharpen, "gamma": _gamma}


def image_stats(rgb: np.ndarray) -> dict[str, float]:
    """Simple image-quality measures, logged per perception call: brightness, contrast, sharpness."""
    g = cv2.cvtColor(np.asarray(rgb, np.uint8), cv2.COLOR_RGB2GRAY)
    return {"mean": float(g.mean()), "contrast": float(g.std()),
            "sharpness": float(cv2.Laplacian(g, cv2.CV_64F).var())}


def psnr(a: np.ndarray, b: np.ndarray) -> float:
    mse = float(np.mean((a.astype(np.float64) - b.astype(np.float64)) ** 2))
    return float("inf") if mse == 0 else 10 * np.log10(255.0 ** 2 / mse)
