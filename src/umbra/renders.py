"""Honest geometry-derived renders (no ray-traced beauty shots).

A small orthographic z-buffer rasteriser shades the exported meshes with flat
Lambert lighting.  These pictures show the CAD geometry; the *shadow* images
come from the optical forward model in ``optics.py`` and are labelled as such.
"""
from __future__ import annotations

from pathlib import Path

import cv2
import numpy as np
from numba import njit

from .layout import rz


@njit(cache=True, nogil=True)
def _zraster(tri: np.ndarray, depth: np.ndarray, shade: np.ndarray, zbuf: np.ndarray, img: np.ndarray) -> None:
    h, w = zbuf.shape
    for f in range(tri.shape[0]):
        x0, y0, x1, y1, x2, y2 = tri[f, 0, 0], tri[f, 0, 1], tri[f, 1, 0], tri[f, 1, 1], tri[f, 2, 0], tri[f, 2, 1]
        area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)
        if abs(area) < 1e-12:
            continue
        xa, xb = int(np.floor(min(x0, x1, x2))), int(np.ceil(max(x0, x1, x2)))
        ya, yb = int(np.floor(min(y0, y1, y2))), int(np.ceil(max(y0, y1, y2)))
        if xb < 0 or yb < 0 or xa >= w or ya >= h:
            continue
        xa, ya, xb, yb = max(xa, 0), max(ya, 0), min(xb, w - 1), min(yb, h - 1)
        for y in range(ya, yb + 1):
            for x in range(xa, xb + 1):
                w0 = ((x1 - x) * (y2 - y) - (x2 - x) * (y1 - y)) / area
                w1 = ((x2 - x) * (y0 - y) - (x0 - x) * (y2 - y)) / area
                w2 = 1.0 - w0 - w1
                if w0 >= -1e-6 and w1 >= -1e-6 and w2 >= -1e-6:
                    z = w0 * depth[f, 0] + w1 * depth[f, 1] + w2 * depth[f, 2]
                    if z < zbuf[y, x]:
                        zbuf[y, x] = z
                        img[y, x] = shade[f]


def view_rotation(azimuth_deg: float, elevation_deg: float) -> np.ndarray:
    """World -> camera rotation. Camera looks along +depth; azimuth 0 = looking along +X."""
    az, el = np.deg2rad([azimuth_deg, elevation_deg])
    fwd = np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), -np.sin(el)])
    right = np.cross(fwd, [0.0, 0.0, 1.0])
    right /= np.linalg.norm(right)
    up = np.cross(right, fwd)
    return np.stack([right, up, fwd])


def shaded_view(meshes, azimuth: float = 30.0, elevation: float = 25.0, px_per_mm: float = 4.0,
                margin: float = 8.0, bounds=None, background: int = 245, light=(-0.4, 0.5, -0.75)):
    """Render [(vertices, faces, grey)] -> uint8 image (orthographic, flat shaded)."""
    R = view_rotation(azimuth, elevation)
    cam = [(np.asarray(v, float) @ R.T, np.asarray(f), g) for v, f, g in meshes if len(f)]
    allv = np.vstack([c[0] for c in cam])
    lo, hi = (allv.min(0), allv.max(0)) if bounds is None else bounds
    w = int(np.ceil((hi[0] - lo[0] + 2 * margin) * px_per_mm))
    h = int(np.ceil((hi[1] - lo[1] + 2 * margin) * px_per_mm))
    zbuf = np.full((h, w), np.inf)
    img = np.full((h, w), float(background))
    L = np.asarray(light, float)
    L /= np.linalg.norm(L)
    for v, f, grey in cam:
        px = (v[:, 0] - lo[0] + margin) * px_per_mm
        py = (hi[1] - v[:, 1] + margin) * px_per_mm
        tri = np.ascontiguousarray(np.stack([px, py], 1)[f])
        tv = v[f]
        nrm = np.cross(tv[:, 1] - tv[:, 0], tv[:, 2] - tv[:, 0])
        nrm /= np.maximum(np.linalg.norm(nrm, axis=1, keepdims=True), 1e-12)
        nrm[nrm[:, 2] > 0] *= -1                       # face the camera (two-sided shading)
        lam = np.clip(-(nrm @ L), 0.0, 1.0)
        shade = grey * (0.45 + 0.55 * lam)
        _zraster(tri, np.ascontiguousarray(tv[:, :, 2]), np.ascontiguousarray(shade), zbuf, img)
    return np.clip(img, 0, 255).astype(np.uint8), (lo, hi)


def posed(meshes: dict, yaw_deg: float, grey: float = 160.0, tint: dict | None = None):
    """Body-frame meshes -> fixed-frame render list at the given yaw."""
    R = rz(yaw_deg)
    return [(v @ R.T, f, (tint or {}).get(k, grey)) for k, (v, f) in meshes.items()]


def label(img: np.ndarray, text: str, scale: float = 0.8) -> np.ndarray:
    out = cv2.copyMakeBorder(img, 44, 0, 0, 0, cv2.BORDER_CONSTANT, value=255)
    cv2.putText(out, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, scale, 0, 2, cv2.LINE_AA)
    return out


def hstack(images, pad: int = 12, bg: int = 255) -> np.ndarray:
    h = max(i.shape[0] for i in images)
    cols = []
    for i in images:
        c = np.full((h, i.shape[1] + pad), bg, dtype=np.uint8)
        c[(h - i.shape[0]) // 2:(h - i.shape[0]) // 2 + i.shape[0], :i.shape[1]] = i
        cols.append(c)
    return np.hstack(cols)


def vstack(images, pad: int = 12, bg: int = 255) -> np.ndarray:
    w = max(i.shape[1] for i in images)
    rows = []
    for i in images:
        r = np.full((i.shape[0] + pad, w), bg, dtype=np.uint8)
        r[:i.shape[0], (w - i.shape[1]) // 2:(w - i.shape[1]) // 2 + i.shape[1]] = i
        rows.append(r)
    return np.vstack(rows)
