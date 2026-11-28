"""Physical shadow optics: perspective projection and finite-emitter rendering.

Everything here is a forward model: opaque geometry in the body frame, a pose
(yaw), an emitter (point or finite area) and a flat screen.  No target mask is
ever used as an image source.
"""
from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np
from numba import njit

from .layout import Layout, rz


@dataclass(frozen=True)
class ScreenGrid:
    """Raster on the screen plane.  Row 0 is the TOP (largest v)."""
    u_min: float
    v_max: float
    px: float
    width: int
    height: int

    @classmethod
    def around(cls, u_lo, u_hi, v_lo, v_hi, px) -> "ScreenGrid":
        return cls(float(u_lo), float(v_hi), float(px),
                   int(np.ceil((u_hi - u_lo) / px)), int(np.ceil((v_hi - v_lo) / px)))

    def to_pixels(self, u, v):
        return (np.asarray(u) - self.u_min) / self.px - 0.5, (self.v_max - np.asarray(v)) / self.px - 0.5

    def centres(self):
        u = self.u_min + (np.arange(self.width) + 0.5) * self.px
        v = self.v_max - (np.arange(self.height) + 0.5) * self.px
        return u, v

    @property
    def extent(self):  # for matplotlib imshow(extent=...)
        return (self.u_min, self.u_min + self.width * self.px, self.v_max - self.height * self.px, self.v_max)


def default_grid(lay: Layout, px: float, margin: float = 25.0) -> ScreenGrid:
    """Screen window covering text, plinth and QR in every state."""
    M0 = lay.M0
    half_u = max(abs(lay.u_plinth[0]), abs(lay.u_plinth[1])) * M0 + margin
    v_hi = lay.h_s + lay.cap * M0 * 1.7 + margin
    v_lo = lay.h_s - lay.h_s * (lay.L1 + lay.L2) / (lay.L1 - 80.0) * 0.72 - margin
    return ScreenGrid.around(-half_u, half_u, v_lo, v_hi, px)


def project(points: np.ndarray, yaw_deg: float, lay: Layout, src_offset=(0.0, 0.0, 0.0),
            pose: np.ndarray | None = None) -> tuple[np.ndarray, np.ndarray]:
    """Project body-frame points (N,3) to screen (u, v) in mm.

    ``src_offset`` displaces the emitter sample in the fixed frame; ``pose`` is
    an optional extra 4x4 rigid transform applied in the body frame before the
    yaw (used for misalignment / tilt perturbations).
    """
    p = np.asarray(points, dtype=np.float64)
    if pose is not None:
        p = p @ pose[:3, :3].T + pose[:3, 3]
    pf = p @ rz(yaw_deg).T
    s = lay.source + np.asarray(src_offset, dtype=np.float64)
    with np.errstate(divide="ignore", invalid="ignore"):
        lam = (lay.L2 - s[0]) / (pf[:, 0] - s[0])
    ys = s[1] + (pf[:, 1] - s[1]) * lam
    zs = s[2] + (pf[:, 2] - s[2]) * lam
    return -ys, zs


def emitter_samples(shape: str, size: float, n: int) -> np.ndarray:
    """Sample offsets (K,3) over the emitting area (in the fixed YZ plane), equal weights."""
    if size <= 0 or n <= 1:
        return np.zeros((1, 3))
    g = (np.arange(n) + 0.5) / n - 0.5
    yy, zz = np.meshgrid(g * size, g * size)
    pts = np.stack([np.zeros(yy.size), yy.ravel(), zz.ravel()], axis=1)
    if shape == "disc":
        pts = pts[np.hypot(pts[:, 1], pts[:, 2]) <= size / 2.0 + 1e-9]
    return pts


@njit(cache=True, nogil=True)
def _raster_tris(tri: np.ndarray, out: np.ndarray) -> None:
    """Union-rasterise triangles (F,3,2 pixel coords) into ``out`` (pixel-centre rule,
    edges inclusive, so a watertight mesh leaves no pinholes)."""
    h, w = out.shape
    eps = 1e-9
    for f in range(tri.shape[0]):
        x0, y0 = tri[f, 0, 0], tri[f, 0, 1]
        x1, y1 = tri[f, 1, 0], tri[f, 1, 1]
        x2, y2 = tri[f, 2, 0], tri[f, 2, 1]
        area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)
        if area == 0.0:
            continue
        if area < 0.0:
            x1, y1, x2, y2 = x2, y2, x1, y1
            area = -area
        xa = int(np.ceil(min(x0, x1, x2)))
        xb = int(np.floor(max(x0, x1, x2)))
        ya = int(np.ceil(min(y0, y1, y2)))
        yb = int(np.floor(max(y0, y1, y2)))
        if xb < 0 or yb < 0 or xa >= w or ya >= h:
            continue
        xa, ya, xb, yb = max(xa, 0), max(ya, 0), min(xb, w - 1), min(yb, h - 1)
        for y in range(ya, yb + 1):
            for x in range(xa, xb + 1):
                w0 = (x1 - x0) * (y - y0) - (x - x0) * (y1 - y0)
                w1 = (x2 - x1) * (y - y1) - (x - x1) * (y2 - y1)
                w2 = (x0 - x2) * (y - y2) - (x - x2) * (y0 - y2)
                if w0 >= -eps and w1 >= -eps and w2 >= -eps:
                    out[y, x] = 255


def shadow_mask(vertices: np.ndarray, faces: np.ndarray, yaw_deg: float, lay: Layout, grid: ScreenGrid,
                src_offset=(0.0, 0.0, 0.0), pose=None, out: np.ndarray | None = None) -> np.ndarray:
    """Binary umbra (255 = shadow) of a triangle mesh for ONE emitter point.

    The shadow of an opaque closed mesh is the union of its projected triangles.
    """
    u, v = project(vertices, yaw_deg, lay, src_offset, pose)
    cx, cy = grid.to_pixels(u, v)
    tri = np.ascontiguousarray(np.stack([cx, cy], axis=1)[faces])       # (F,3,2)
    img = np.zeros((grid.height, grid.width), dtype=np.uint8) if out is None else out
    _raster_tris(tri, img)
    return img


def render_illumination(meshes, yaw_deg: float, lay: Layout, grid: ScreenGrid, emitter=None,
                        pose=None, static_meshes=None, src_shift=(0.0, 0.0, 0.0)) -> np.ndarray:
    """Direct illumination fraction in [0, 1] on the screen (1 = fully lit).

    ``meshes``: iterable of (vertices, faces) in the body frame (rotate with yaw).
    ``static_meshes``: iterable of (vertices, faces) in the FIXED frame (base, arm).
    ``emitter``: dict(shape, size, samples) or None for an ideal point source.
    """
    samples = np.zeros((1, 3)) if emitter is None else emitter_samples(
        emitter["shape"], float(emitter["size"]), int(emitter["samples"]))
    acc = np.zeros((grid.height, grid.width), dtype=np.float32)
    for off in samples:
        off = off + np.asarray(src_shift)
        m = np.zeros((grid.height, grid.width), dtype=np.uint8)
        for vts, fcs in meshes:
            shadow_mask(vts, fcs, yaw_deg, lay, grid, off, pose, out=m)
        for vts, fcs in (static_meshes or ()):
            shadow_mask(vts, fcs, 0.0, lay, grid, off, None, out=m)
        acc += (m == 0)
    return acc / float(len(samples))


def falloff(lay: Layout, grid: ScreenGrid) -> np.ndarray:
    """Relative irradiance of a Lambertian emitter on the flat screen (cos^4 law)."""
    u, v = grid.centres()
    uu, vv = np.meshgrid(u, v)
    d = lay.L1 + lay.L2
    cos = d / np.sqrt(d * d + uu * uu + (vv - lay.h_s) ** 2)
    return (cos ** 4).astype(np.float32)


def camera_image(illum: np.ndarray, lay: Layout | None = None, grid: ScreenGrid | None = None,
                 ambient: float = 0.04, exposure: float = 0.92, blur_px: float = 0.0,
                 noise: float = 0.0, gamma: float = 2.2, homography: np.ndarray | None = None,
                 out_size: tuple[int, int] | None = None, seed: int = 0) -> np.ndarray:
    """Turn an illumination map into an 8-bit camera-like photograph of the screen.

    ambient: ambient / peak-direct illuminance ratio (lifts the shadows);
    homography: optional 3x3 perspective warp (camera not square to the screen).
    """
    img = illum.astype(np.float32)
    if lay is not None and grid is not None:
        img = img * falloff(lay, grid)
    img = (img + ambient) / (1.0 + ambient) * exposure
    if blur_px > 0:
        img = cv2.GaussianBlur(img, (0, 0), blur_px)
    if homography is not None:
        size = out_size or (img.shape[1], img.shape[0])
        img = cv2.warpPerspective(img, homography, size, flags=cv2.INTER_LINEAR,
                                  borderMode=cv2.BORDER_CONSTANT, borderValue=float(exposure))
    if noise > 0:  # sensor noise: read noise + signal-dependent shot noise (std = noise at full scale)
        rng = np.random.default_rng(seed)
        sigma = noise * np.sqrt(0.06 + 0.94 * np.clip(img, 0.0, 1.0))
        img = img + rng.normal(0.0, 1.0, img.shape).astype(np.float32) * sigma
    img = np.clip(img, 0.0, 1.0) ** (1.0 / gamma)
    return (img * 255.0 + 0.5).astype(np.uint8)


def view_homography(width: int, height: int, yaw_deg: float = 0.0, pitch_deg: float = 0.0,
                    roll_deg: float = 0.0, zoom: float = 1.0, distance: float = 3.0) -> np.ndarray:
    """Homography of a pinhole camera looking at the screen from an oblique direction.

    ``distance`` is the camera distance in units of the image width.
    """
    f = distance * width
    K = np.array([[f, 0, width / 2.0], [0, f, height / 2.0], [0, 0, 1.0]])
    ry, rx, rr = np.deg2rad([yaw_deg, pitch_deg, roll_deg])
    Ry = np.array([[np.cos(ry), 0, np.sin(ry)], [0, 1, 0], [-np.sin(ry), 0, np.cos(ry)]])
    Rx = np.array([[1, 0, 0], [0, np.cos(rx), -np.sin(rx)], [0, np.sin(rx), np.cos(rx)]])
    Rz_ = np.array([[np.cos(rr), -np.sin(rr), 0], [np.sin(rr), np.cos(rr), 0], [0, 0, 1]])
    R = Rz_ @ Rx @ Ry
    # plane z = 0 in screen pixel units, centred; camera at distance f along +z
    T = np.array([[1, 0, -width / 2.0], [0, 1, -height / 2.0], [0, 0, 0.0]])
    Hm = R @ T
    Hm[:, 2] += np.array([0, 0, f])
    H = K @ Hm
    S = np.array([[zoom, 0, (1 - zoom) * width / 2.0], [0, zoom, (1 - zoom) * height / 2.0], [0, 0, 1.0]])
    H = S @ H
    return H / H[2, 2]
