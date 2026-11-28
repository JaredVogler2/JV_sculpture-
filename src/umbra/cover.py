"""Set-cover selection of letter cells on REAL rendered geometry.

Universe: every dark target pixel of both word images.  Sets: the pixels each
candidate cell (intersection of one JARED letter cone with one VOGLER letter
cone) actually shadows in the two name states.  A greedy cover followed by
reverse deletion gives a small cell set; contamination of bright pixels is
measured as well (it is zero by construction up to raster rounding because
every cell lies inside both letter cones).
"""
from __future__ import annotations

import numpy as np
from shapely import affinity

from .glyphs import rasterize
from .layout import Layout
from .optics import ScreenGrid, shadow_mask


def text_grid(lay: Layout, px: float, margin: float = 6.0) -> ScreenGrid:
    M0 = lay.M0
    half = (max(abs(lay.o_j), abs(lay.o_v)) + lay.width / 2) * M0 + margin
    return ScreenGrid.around(-half, half, lay.h_s - margin, lay.h_s + lay.cap * M0 + margin, px)


def word_mask(word, lay: Layout, grid: ScreenGrid) -> np.ndarray:
    """Target raster of a word on the screen (True = dark), row 0 = top."""
    poly = affinity.scale(word.union, lay.M0, lay.M0, origin=(0, 0))
    v0 = grid.v_max - grid.height * grid.px
    img = rasterize(poly, (grid.u_min, v0 - lay.h_s), grid.px, (grid.height, grid.width))
    _, vc = grid.centres()
    return (img[::-1] > 0) & (vc > lay.h_s)[:, None]


def cell_coverage(cells, meshes, lay: Layout, grid: ScreenGrid) -> dict:
    # rows at/below the baseline belong to the slab shadow (the cells' hidden skirts)
    _, vc = grid.centres()
    above = (vc > lay.h_s)[:, None]
    cov = {}
    for c, (v, f) in zip(cells, meshes):
        cov[c.name] = ((shadow_mask(v, f, lay.yaw["jared"], lay, grid) > 0) & above,
                       (shadow_mask(v, f, lay.yaw["vogler"], lay, grid) > 0) & above)
    return cov


def select_cells(cells, meshes, words, lay: Layout, px: float = 0.25, tol: float = 0.002) -> tuple[list, dict]:
    """Greedy set cover + reverse deletion.  Returns (selected cells, report)."""
    grid = text_grid(lay, px)
    tj, tv = word_mask(words["jared"], lay, grid), word_mask(words["vogler"], lay, grid)
    cov = cell_coverage(cells, meshes, lay, grid)
    total = int(tj.sum() + tv.sum())
    hull_j = np.zeros_like(tj)
    hull_v = np.zeros_like(tv)
    for a, b in cov.values():
        hull_j |= a
        hull_v |= b
    # the best any subset can do (visual-hull bound on this grid)
    hull_unc = int((tj & ~hull_j).sum() + (tv & ~hull_v).sum())

    def uncovered(names) -> int:
        cj = np.zeros_like(tj)
        cv_ = np.zeros_like(tv)
        for nme in names:
            cj |= cov[nme][0]
            cv_ |= cov[nme][1]
        return int((tj & ~cj).sum() + (tv & ~cv_).sum())

    by_name = {c.name: c for c in cells}
    chosen: list[str] = []
    cur_j = np.zeros_like(tj)
    cur_v = np.zeros_like(tv)
    budget = hull_unc + int(tol * total)
    while uncovered(chosen) > budget:
        best, best_gain = None, 0
        for nme, (a, b) in cov.items():
            if nme in chosen:
                continue
            gain = int((a & tj & ~cur_j).sum() + (b & tv & ~cur_v).sum())
            # prefer equal-depth cells on ties (they carry both letters at full height)
            key = (gain, -abs(by_name[nme].depth_mismatch))
            if best is None or key > (best_gain, -abs(by_name[best].depth_mismatch)):
                best, best_gain = nme, gain
        if best is None or best_gain == 0:
            break
        chosen.append(best)
        cur_j |= cov[best][0]
        cur_v |= cov[best][1]
    for nme in sorted(chosen, key=lambda k: abs(by_name[k].depth_mismatch), reverse=True):
        rest = [k for k in chosen if k != nme]
        if uncovered(rest) <= budget:
            chosen = rest
    cj = np.zeros_like(tj)
    cv_ = np.zeros_like(tv)
    for nme in chosen:
        cj |= cov[nme][0]
        cv_ |= cov[nme][1]
    report = {
        "px": px,
        "candidates": len(cells),
        "selected": chosen,
        "dark_pixels": total,
        "hull_uncovered_fraction": hull_unc / total,
        "uncovered_fraction": uncovered(chosen) / total,
        "uncovered_jared": float((tj & ~cj).sum() / tj.sum()),
        "uncovered_vogler": float((tv & ~cv_).sum() / tv.sum()),
        "contamination_jared": float((cj & ~tj).sum() / tj.sum()),
        "contamination_vogler": float((cv_ & ~tv).sum() / tv.sum()),
        "iou_jared": float((cj & tj).sum() / (cj | tj).sum()),
        "iou_vogler": float((cv_ & tv).sum() / (cv_ | tv).sum()),
    }
    return [by_name[k] for k in chosen], report
