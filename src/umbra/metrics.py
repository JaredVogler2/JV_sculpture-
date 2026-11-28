"""Image-space acceptance metrics computed from rendered illumination maps."""
from __future__ import annotations

import shutil
import subprocess
import tempfile
from pathlib import Path

import cv2
import numpy as np
from shapely import affinity

from .glyphs import rasterize
from .layout import Layout
from .optics import ScreenGrid


def word_target(word, lay: Layout, grid: ScreenGrid) -> np.ndarray:
    """Target raster of a word on the screen (True = dark); row 0 = top."""
    poly = affinity.scale(word.union, lay.M0, lay.M0, origin=(0, 0))
    v0 = grid.v_max - grid.height * grid.px
    return rasterize(poly, (grid.u_min, v0 - lay.h_s), grid.px, (grid.height, grid.width))[::-1] > 0


def text_band(lay: Layout, grid: ScreenGrid, lo: float = 1.0, hi: float = 8.0) -> np.ndarray:
    """Rows strictly above the baseline (the slab edge penumbra is excluded)."""
    _, v = grid.centres()
    return ((v > lay.h_s + lo) & (v < lay.h_s + lay.cap * lay.M0 + hi))[:, None]


def text_metrics(illum: np.ndarray, target: np.ndarray, lay: Layout, grid: ScreenGrid,
                 threshold: float = 0.5) -> dict:
    band = np.broadcast_to(text_band(lay, grid), illum.shape)
    dark = (illum < threshold) & band
    tgt = target & band
    inter, union = (dark & tgt).sum(), (dark | tgt).sum()
    return {
        "iou": float(inter / max(union, 1)),
        "missing_dark_fraction": float((tgt & ~dark).sum() / max(tgt.sum(), 1)),
        "bright_contamination_fraction": float((dark & ~tgt).sum() / max(tgt.sum(), 1)),
        "contrast": float(illum[~tgt & band].mean() - illum[tgt].mean()) if tgt.any() else 0.0,
        "threshold": threshold,
    }


def plinth_leak(illum: np.ndarray, lay: Layout, grid: ScreenGrid, state: str, inset: float = 4.0) -> dict:
    """Light leaking through the region that must read as a solid block."""
    lo, hi = lay.u_plinth if state == "jared" else (-lay.u_plinth[1], -lay.u_plinth[0])
    u, v = grid.centres()
    # the lowest row where the far plinth edge still covers: floor top seen at the far corner
    v_lo = lay.h_s - (lay.h_s - lay.z_floor) * (lay.L1 + lay.L2) / (lay.L1 + 75.0)
    cols = (u > lo * lay.M0 + inset) & (u < hi * lay.M0 - inset)
    rows = (v > v_lo + inset) & (v < lay.h_s - inset)
    reg = illum[np.ix_(rows, cols)]
    return {"max_illumination": float(reg.max()), "mean_illumination": float(reg.mean()),
            "leak_pixels_gt_2pct": int((reg > 0.02).sum()), "pixels": int(reg.size)}


def qr_geometry(lay: Layout) -> dict:
    uc, vc = lay.qr_screen_centre()
    return {"u": uc, "v": vc, "pitch": lay.module * lay.lam_qr(), "n": lay.n, "quiet": lay.quiet}


def qr_corners_px(lay: Layout, grid: ScreenGrid) -> np.ndarray:
    """Pixel coordinates of the symbol corners TL, TR, BR, BL from the optical layout."""
    g = qr_geometry(lay)
    h = g["n"] * g["pitch"] / 2
    pts = [(g["u"] - h, g["v"] + h), (g["u"] + h, g["v"] + h), (g["u"] + h, g["v"] - h), (g["u"] - h, g["v"] - h)]
    return np.array([grid.to_pixels(u, v) for u, v in pts], dtype=np.float32) + 0.5


def qr_module_values(illum: np.ndarray, lay: Layout, grid: ScreenGrid, core: float = 0.5) -> np.ndarray:
    """Mean illumination in the central ``core`` fraction of every module."""
    g = qr_geometry(lay)
    n, p = g["n"], g["pitch"]
    vals = np.zeros((n, n))
    half = core * p / 2
    for r in range(n):
        for c in range(n):
            u = g["u"] + (c - n / 2 + 0.5) * p
            v = g["v"] + (n / 2 - r - 0.5) * p
            (x0, y0), (x1, y1) = grid.to_pixels(u - half, v + half), grid.to_pixels(u + half, v - half)
            xa, xb, ya, yb = int(np.ceil(x0)), int(np.floor(x1)) + 1, int(np.ceil(y0)), int(np.floor(y1)) + 1
            vals[r, c] = illum[ya:max(yb, ya + 1), xa:max(xb, xa + 1)].mean()
    return vals


def qr_metrics(illum: np.ndarray, matrix: np.ndarray, lay: Layout, grid: ScreenGrid) -> dict:
    from .qr import function_mask

    vals = qr_module_values(illum, lay, grid)
    read_dark = vals < 0.5
    err = read_dark != matrix
    fm = function_mask(lay.n, (lay.n - 17) // 4)
    g = qr_geometry(lay)
    u, v = grid.centres()
    uu, vv = np.meshgrid(u, v)
    half, q = g["n"] * g["pitch"] / 2, g["quiet"] * g["pitch"]
    cheb = np.maximum(np.abs(uu - g["u"]), np.abs(vv - g["v"]))
    ring4 = (cheb > half) & (cheb <= half + 4.0 * g["pitch"])            # the standard 4-module zone
    qz = illum[ring4]
    return {
        "module_errors": int(err.sum()),
        "module_error_positions": [[int(r), int(c)] for r, c in zip(*np.nonzero(err))],
        "finder_errors": int((err & (fm == 1)).sum()),
        "timing_errors": int((err & (fm == 2)).sum()),
        "alignment_errors": int((err & (fm == 3)).sum()),
        "dark_module_mean": float(vals[matrix].mean()), "dark_module_max": float(vals[matrix].max()),
        "bright_module_mean": float(vals[~matrix].mean()), "bright_module_min": float(vals[~matrix].min()),
        "module_contrast_worst": float(vals[~matrix].min() - vals[matrix].max()),
        "quiet_zone_mean_illumination": float(qz.mean()),
        "quiet_zone_min_illumination": float(qz.min()),
        "quiet_zone_fraction_below_50pct": float((qz < 0.5).mean()),
        "quiet_zone_fraction_below_90pct": float((qz < 0.9).mean()),
        "quiet_zone_modules_design": float(lay.quiet),
        "pitch_on_screen_mm": float(g["pitch"]),
    }


def ocr_line(img: np.ndarray) -> str | None:
    """Supplementary OCR with tesseract (None if the binary is unavailable)."""
    exe = shutil.which("tesseract")
    if exe is None:
        return None
    with tempfile.TemporaryDirectory() as td:
        p = Path(td) / "line.png"
        cv2.imwrite(str(p), img)
        try:
            out = subprocess.run([exe, str(p), "-", "--psm", "7", "-c",
                                  "tessedit_char_whitelist=ABCDEFGHIJKLMNOPQRSTUVWXYZ"],
                                 capture_output=True, text=True, timeout=60)
        except Exception:
            return None
    return out.stdout.strip()


def crop_text_band(img8: np.ndarray, lay: Layout, grid: ScreenGrid, pad: float = 10.0) -> np.ndarray:
    _, v = grid.centres()
    rows = np.nonzero((v > lay.h_s + 0.5) & (v < lay.h_s + lay.cap * lay.M0 + pad))[0]
    band = img8[rows.min():rows.max() + 1]
    return cv2.copyMakeBorder(band, 30, 30, 30, 30, cv2.BORDER_CONSTANT, value=int(band.max()))


def registered_iou(dark: np.ndarray, tgt: np.ndarray, max_shift_px: int = 40) -> tuple[float, tuple[int, int]]:
    """IoU after the best rigid image translation (separates "image moved" from "image degraded").

    A lateral LED offset mostly translates the whole picture on the screen; that is
    not a legibility loss.  Returns (best IoU, (dy, dx) shift of ``dark`` in pixels).
    """
    a = dark.astype(np.float32)
    b = tgt.astype(np.float32)
    f = np.fft.irfft2(np.fft.rfft2(b) * np.conj(np.fft.rfft2(a)), s=a.shape)
    h, w = a.shape
    best, arg = -1.0, (0, 0)
    ys = list(range(0, max_shift_px + 1)) + list(range(h - max_shift_px, h))
    xs = list(range(0, max_shift_px + 1)) + list(range(w - max_shift_px, w))
    sub = f[np.ix_(ys, xs)]
    k = int(np.argmax(sub))
    dy, dx = ys[k // len(xs)], xs[k % len(xs)]
    dy = dy - h if dy > h // 2 else dy
    dx = dx - w if dx > w // 2 else dx
    shifted = np.roll(np.roll(dark, dy, axis=0), dx, axis=1)
    inter, union = (shifted & tgt).sum(), (shifted | tgt).sum()
    return float(inter / max(union, 1)), (int(dy), int(dx))
