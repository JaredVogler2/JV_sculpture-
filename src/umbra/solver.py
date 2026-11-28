"""Multi-view inverse (visual-hull) solver on a voxel grid.

For every target view each screen pixel carries a label:
    BRIGHT (0) the ray must stay unobstructed,
    DARK   (1) the ray must hit at least one opaque voxel,
    FREE   (2) don't-care (outside the active image / below the base line).
A voxel is *allowed* when, in every view, its whole projected footprint
(circumscribed sphere) avoids BRIGHT pixels.  The set of allowed voxels is the
maximal visual hull; reprojecting it with the inscribed sphere gives the
dark-ray coverage that ANY sculpture can reach on this grid.  DARK pixels left
uncovered prove infeasibility of that target combination at this resolution.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import cv2
import numpy as np
from scipy import ndimage

from .layout import Layout, rz
from .optics import ScreenGrid

BRIGHT, DARK, FREE = 0, 1, 2


@dataclass
class ViewTarget:
    name: str
    yaw: float
    grid: ScreenGrid
    label: np.ndarray                      # uint8 (H, W), row 0 = top
    meta: dict = field(default_factory=dict)
    outside: int = FREE                    # label of rays left / right / above the raster
                                           # (below the raster is always FREE: base shadow)


@dataclass
class VoxelGrid:
    origin: np.ndarray                     # grid-frame coords of voxel (0,0,0) centre
    pitch: float
    shape: tuple[int, int, int]            # (nx, ny, nz)
    rot_deg: float = 0.0                   # grid frame = body frame rotated about z (local refinement boxes)

    @classmethod
    def from_bounds(cls, lo, hi, pitch: float, rot_deg: float = 0.0) -> "VoxelGrid":
        lo, hi = np.asarray(lo, float), np.asarray(hi, float)
        shape = tuple(int(np.ceil((hi[k] - lo[k]) / pitch)) for k in range(3))
        return cls(lo + pitch / 2, float(pitch), shape, float(rot_deg))

    def centres(self) -> np.ndarray:
        ax = [self.origin[k] + self.pitch * np.arange(self.shape[k], dtype=np.float32) for k in range(3)]
        g = np.stack(np.meshgrid(*ax, indexing="ij"), axis=-1).reshape(-1, 3)
        if self.rot_deg:
            g = (g @ rz(self.rot_deg).T.astype(np.float32)).astype(np.float32)
        return g

    @property
    def n(self) -> int:
        return int(np.prod(self.shape))


def project_voxels(pts: np.ndarray, yaw: float, lay: Layout, grid: ScreenGrid):
    """Pixel coordinates (float) and screen magnification of body points."""
    R = rz(yaw).astype(np.float32)
    pf = pts @ R.T
    lam = (lay.L1 + lay.L2) / (pf[:, 0] + lay.L1)
    u = -pf[:, 1] * lam
    v = lay.h_s + (pf[:, 2] - lay.h_s) * lam
    return (u - grid.u_min) / grid.px - 0.5, (grid.v_max - v) / grid.px - 0.5, lam


def _disc(r: int) -> np.ndarray:
    return cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))


def visual_hull(vg: VoxelGrid, targets: list[ViewTarget], lay: Layout, conservative: bool = True) -> np.ndarray:
    """Boolean occupancy of the maximal allowed volume (flat array, C order of ``shape``)."""
    pts = vg.centres()
    allowed = np.ones(len(pts), dtype=bool)
    r_circ = vg.pitch * np.sqrt(3.0) / 2.0
    for t in targets:
        cx, cy, lam = project_voxels(pts, t.yaw, lay, t.grid)
        ix, iy = np.round(cx).astype(np.int32), np.round(cy).astype(np.int32)
        inside = (ix >= 0) & (iy >= 0) & (ix < t.grid.width) & (iy < t.grid.height)
        ok_img = (t.label != BRIGHT).astype(np.uint8)
        rad = np.ceil(lam * r_circ / t.grid.px).astype(np.int32) if conservative else np.zeros(len(pts), np.int32)
        # off-screen: below the raster is the base shadow (FREE); elsewhere per target
        res = (iy >= t.grid.height) | (t.outside != BRIGHT)
        for r in np.unique(rad[inside]):
            er = cv2.erode(ok_img, _disc(int(r))) if r > 0 else ok_img
            sel = inside & (rad == r)
            res[sel] = er[iy[sel], ix[sel]] > 0
        allowed &= res
    return allowed


def coverage(vg: VoxelGrid, occ: np.ndarray, target: ViewTarget, lay: Layout,
             conservative: bool = True) -> np.ndarray:
    """Shadow mask (bool, H x W) of the occupied voxels.

    conservative: inscribed spheres (shadow certainly present); otherwise the
    circumscribed spheres (upper bound on what the voxels could cover).
    """
    pts = vg.centres()[occ]
    cx, cy, lam = project_voxels(pts, target.yaw, lay, target.grid)
    ix, iy = np.round(cx).astype(np.int32), np.round(cy).astype(np.int32)
    inside = (ix >= 0) & (iy >= 0) & (ix < target.grid.width) & (iy < target.grid.height)
    if conservative:
        rad = np.floor(lam * vg.pitch / 2.0 / target.grid.px).astype(np.int32)
    else:
        rad = np.ceil(lam * vg.pitch * np.sqrt(3.0) / 2.0 / target.grid.px).astype(np.int32)
    out = np.zeros((target.grid.height, target.grid.width), dtype=np.uint8)
    for r in np.unique(rad[inside]):
        sel = inside & (rad == r)
        m = np.zeros_like(out)
        m[iy[sel], ix[sel]] = 1
        out |= cv2.dilate(m, _disc(int(r))) if r > 0 else m
    return out > 0


def view_report(vg: VoxelGrid, occ: np.ndarray, target: ViewTarget, lay: Layout,
                conservative: bool = True) -> dict:
    cov = coverage(vg, occ, target, lay, conservative)
    dark = target.label == DARK
    bright = target.label == BRIGHT
    unc = dark & ~cov
    rep = {
        "view": target.name, "yaw_deg": target.yaw,
        "dark_pixels": int(dark.sum()), "uncovered_dark_pixels": int(unc.sum()),
        "uncovered_dark_fraction": float(unc.sum() / max(dark.sum(), 1)),
        "bright_pixels_hit": int((bright & cov).sum()),
        "iou": float((cov & dark).sum() / max(((cov & ~(target.label == FREE)) | dark).sum(), 1)),
    }
    mods = target.meta.get("modules")
    if mods is not None:                     # per-QR-module coverage map
        n = mods["n"]
        frac = np.zeros((n, n))
        for r in range(n):
            for c in range(n):
                y0, y1, x0, x1 = mods["px_boxes"][r][c]
                cell = cov[y0:y1, x0:x1]
                frac[r, c] = cell.mean() if cell.size else 0.0
        m = mods["matrix"]
        rep["qr_dark_modules"] = int(m.sum())
        rep["qr_dark_modules_covered_ge_90pct"] = int(((frac >= 0.9) & m).sum())
        rep["qr_dark_modules_covered_lt_50pct"] = int(((frac < 0.5) & m).sum())
        rep["qr_dark_module_mean_coverage"] = float(frac[m].mean())
        rep["qr_bright_modules_hit"] = int(((frac > 0.02) & ~m).sum())
        rep["module_coverage"] = np.round(frac, 3).tolist()
    return rep


def components(vg: VoxelGrid, occ: np.ndarray, ground_layers: int = 1) -> dict:
    """6-connected components of the occupancy and how much is grounded (touches z-min)."""
    vol = occ.reshape(vg.shape)
    lab, n = ndimage.label(vol)
    if n == 0:
        return {"components": 0, "voxels": 0}
    sizes = ndimage.sum(vol, lab, index=np.arange(1, n + 1))
    grounded_ids = np.unique(lab[:, :, :ground_layers])
    grounded_ids = grounded_ids[grounded_ids > 0]
    grounded = float(sizes[grounded_ids - 1].sum())
    return {
        "components": int(n), "voxels": int(vol.sum()),
        "largest_component_fraction": float(sizes.max() / sizes.sum()),
        "grounded_components": int(len(grounded_ids)),
        "floating_components": int(n - len(grounded_ids)),
        "floating_volume_fraction": float(1.0 - grounded / sizes.sum()),
        "volume_mm3": float(vol.sum() * vg.pitch ** 3),
        "_labels": lab, "_grounded_ids": grounded_ids,
    }


def keep_grounded(vg: VoxelGrid, occ: np.ndarray, comp: dict) -> np.ndarray:
    lab = comp["_labels"]
    return np.isin(lab, comp["_grounded_ids"]).reshape(-1)


def solve(vg: VoxelGrid, targets: list[ViewTarget], lay: Layout, grounded_only: bool = True,
          conservative: bool = True) -> dict:
    """Hull -> (optional) grounded subset -> per-view feasibility report.

    conservative=True  : lower bound (whole voxel footprint must avoid bright rays,
                         only the inscribed sphere counts as shadow);
    conservative=False : upper bound (voxel centre test, circumscribed shadow).
    A target is infeasible on this grid when even the upper bound leaves dark rays
    uncovered; it is feasible when the lower bound covers them.
    """
    hull = visual_hull(vg, targets, lay, conservative)
    comp = components(vg, hull)
    occ = keep_grounded(vg, hull, comp) if (grounded_only and comp["components"]) else hull
    out = {
        "voxel_pitch_mm": vg.pitch, "grid_shape": list(vg.shape), "voxels_total": vg.n,
        "bound": "lower (conservative)" if conservative else "upper (optimistic)",
        "hull": {k: v for k, v in comp.items() if not k.startswith("_")},
        "views_hull": [view_report(vg, hull, t, lay, conservative) for t in targets],
    }
    if grounded_only:
        out["views_grounded"] = [view_report(vg, occ, t, lay, conservative) for t in targets]
    out["_hull"], out["_occ"] = hull, occ
    return out
