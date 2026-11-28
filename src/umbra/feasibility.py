"""Feasibility gates: target construction + voxel visual-hull analysis per stage.

Stages
  name-only   Gate A  two word views, no QR.
  qr-only     Gate B  the QR lattice on its own (decode window vs emitter / tie width).
  integrated  Gate C  (a) "pure" candidate: QR formed inside the letter band by the
                          same material as the letters (swept over QR yaw) - kept as a
                          documented failed candidate;
                      (b) "zoned" layout: letters above a block that reads solid in
                          the name states and opens into the QR at theta_q.
"""
from __future__ import annotations

import numpy as np

from . import solver as S
from .config import Cfg
from .layout import Layout, compute_layout
from .metrics import word_target
from .optics import ScreenGrid


def _grid(lay: Layout, px: float, v_lo: float, v_hi: float, half_u: float | None = None) -> ScreenGrid:
    half = half_u or (max(abs(lay.u_plinth[0]), abs(lay.u_plinth[1])) * lay.M0 + 30.0)
    return ScreenGrid.around(-half, half, v_lo, v_hi, px)


def text_target(state: str, words: dict, lay: Layout, px: float, plinth: bool) -> S.ViewTarget:
    v_hi = lay.h_s + lay.cap * lay.M0 * 1.9 + 10.0
    # lowest row where the block must read solid: floor top seen at the farthest plinth corner
    v_solid = lay.h_s - (lay.h_s - lay.z_floor) * (lay.L1 + lay.L2) / (lay.L1 + 78.0)
    g = _grid(lay, px, v_solid - 12.0 if plinth else lay.h_s - 12.0, v_hi)
    u, v = g.centres()
    label = np.full((g.height, g.width), S.BRIGHT, dtype=np.uint8)
    label[word_target(words[state], lay, g) & (v > lay.h_s)[:, None]] = S.DARK
    below = (v <= lay.h_s)[:, None]
    if plinth:
        lo, hi = lay.u_plinth if state == "jared" else (-lay.u_plinth[1], -lay.u_plinth[0])
        inside = ((u >= lo * lay.M0) & (u <= hi * lay.M0))[None, :]
        rows = ((v <= lay.h_s) & (v >= v_solid))[:, None]
        label[rows & inside] = S.DARK
        label[(v < v_solid)[:, None] & np.ones_like(inside)] = S.FREE       # platter / base shadow
        edge = 1.5                                                          # silhouette edge band: free
        band = ((np.abs(u - lo * lay.M0) < edge) | (np.abs(u - hi * lay.M0) < edge))[None, :]
        label[rows & band] = S.FREE
    else:
        label[below & np.ones((1, g.width), bool)] = S.FREE                 # slab / base shadow
    return S.ViewTarget(state, lay.yaw[state], g, label, outside=S.BRIGHT)


def qr_target(yaw: float, lay: Layout, matrix: np.ndarray, px: float, centre: tuple[float, float],
              pitch: float, quiet: float, name: str = "qr") -> S.ViewTarget:
    n = matrix.shape[0]
    half = (n / 2 + quiet) * pitch
    g = ScreenGrid.around(centre[0] - half - 30, centre[0] + half + 30, centre[1] - half - 30,
                          centre[1] + half + 30, px)
    u, v = g.centres()
    label = np.full((g.height, g.width), S.FREE, dtype=np.uint8)
    box = (np.abs(u - centre[0]) <= half)[None, :] & (np.abs(v - centre[1]) <= half)[:, None]
    label[box] = S.BRIGHT
    boxes = []
    for r in range(n):
        row = []
        for c in range(n):
            u0 = centre[0] + (c - n / 2) * pitch
            v1 = centre[1] + (n / 2 - r) * pitch
            x0, y0 = g.to_pixels(u0, v1)
            x1, y1 = g.to_pixels(u0 + pitch, v1 - pitch)
            x0, x1, y0, y1 = int(np.ceil(x0)), int(np.floor(x1)) + 1, int(np.ceil(y0)), int(np.floor(y1)) + 1
            row.append((y0, y1, x0, x1))
            if matrix[r, c]:
                label[y0:y1, x0:x1] = S.DARK
        boxes.append(row)
    return S.ViewTarget(name, yaw, g, label, {"modules": {"n": n, "matrix": matrix.astype(bool), "px_boxes": boxes},
                                              "pitch_screen": pitch})


def _strip(r: dict) -> dict:
    return {k: v for k, v in r.items() if k != "module_coverage"}


def pure_candidate(cfg: Cfg, lay: Layout, words: dict, matrix: np.ndarray, yaw_q: float,
                   pitch_band: float = 0.3, pitch_all: float = 0.7, px: float = 0.15) -> dict:
    """QR formed inside the letter band by the same material as the letters (yaw ``yaw_q``).

    Two grids: a fine one aligned with the QR view covering the QR ray bundle (module
    coverage + fragmentation of the QR-forming material) and a coarser one over the
    whole letter volume (can the words still be covered?).  Both bounds are reported.
    """
    n = matrix.shape[0]
    cap_s = lay.cap * lay.M0
    p = cap_s / (n + 4.0)                       # bottom quiet zone (4 modules) rests on the baseline
    centre = (0.0, lay.h_s + (4.0 + n / 2) * p)
    tj = text_target("jared", words, lay, px, plinth=False)
    tv = text_target("vogler", words, lay, px, plinth=False)
    tq = qr_target(yaw_q, lay, matrix, px, centre, p, 4.0)
    half_t = (n / 2 + 4.0) * p / lay.M0 * (lay.L1 + 100.0) / lay.L1 + 1.0
    # grid frame: x' = QR depth e, y' = -t  (body = Rz(-yaw_q) grid)
    band = S.VoxelGrid.from_bounds([-100, -half_t, lay.h_s], [100, half_t, lay.h_s + lay.cap * 1.45],
                                   pitch_band, rot_deg=-yaw_q)
    out = {"yaw_qr_deg": yaw_q, "qr_module_on_screen_mm": p, "qr_module_axis_plane_mm": p / lay.M0,
           "voxel_pitch_band_mm": pitch_band, "voxel_pitch_volume_mm": pitch_all, "screen_px_mm": px}
    for tag, cons in (("upper", False), ("lower", True)):
        res = S.solve(band, [tj, tv, tq], lay, grounded_only=True, conservative=cons)
        qh, qg = res["views_hull"][2], res["views_grounded"][2]
        out[tag] = {
            "qr_dark_modules": qh["qr_dark_modules"],
            "hull_dark_modules_ge90": qh["qr_dark_modules_covered_ge_90pct"],
            "hull_dark_modules_lt50": qh["qr_dark_modules_covered_lt_50pct"],
            "hull_dark_mean_coverage": qh["qr_dark_module_mean_coverage"],
            "grounded_dark_modules_ge90": qg["qr_dark_modules_covered_ge_90pct"],
            "grounded_dark_mean_coverage": qg["qr_dark_module_mean_coverage"],
            "qr_bright_modules_hit": qh["qr_bright_modules_hit"],
            "band_components": res["hull"]["components"],
            "band_floating_components": res["hull"]["floating_components"],
            "band_floating_volume_fraction": res["hull"]["floating_volume_fraction"],
        }
        if tag == "upper":
            out["module_coverage_upper"] = qh["module_coverage"]
    vg = S.VoxelGrid.from_bounds([-98, -98, lay.h_s], [98, 98, lay.h_s + lay.cap * 1.45], pitch_all)
    px2 = max(px, 0.3)
    tj2, tv2 = text_target("jared", words, lay, px2, False), text_target("vogler", words, lay, px2, False)
    tq2 = qr_target(yaw_q, lay, matrix, px2, centre, p, 4.0)
    res = S.solve(vg, [tj2, tv2, tq2], lay, grounded_only=True, conservative=False)
    ref = S.solve(vg, [tj2, tv2], lay, grounded_only=True, conservative=False)
    out["words_upper_bound"] = {
        "jared_uncovered": res["views_grounded"][0]["uncovered_dark_fraction"],
        "vogler_uncovered": res["views_grounded"][1]["uncovered_dark_fraction"],
        "jared_uncovered_without_qr": ref["views_grounded"][0]["uncovered_dark_fraction"],
        "vogler_uncovered_without_qr": ref["views_grounded"][1]["uncovered_dark_fraction"],
        "volume_fraction_of_two_word_hull": float(res["_occ"].sum() / max(ref["_occ"].sum(), 1)),
    }
    return out


def zoned_candidate(cfg: Cfg, words: dict, matrix: np.ndarray, yaw_q: float | None = None,
                    pitch_vox: float = 1.2, pitch_fine: float = 0.4, px: float = 0.5, fine: bool = True) -> dict:
    """Letters above a block that hides the QR channel (the adopted layout family).

    Coarse grid over the whole body (do the name states stay solid / clean?) plus a
    fine grid over the QR ray bundle (module coverage, bright-ray hits).
    """
    lay = compute_layout(cfg, yaw_qr=yaw_q, strict=False)
    yq = lay.yaw["qr"]
    travel = abs(lay.yaw["vogler"] - lay.yaw["jared"]) + abs(yq - lay.yaw["vogler"]) + abs(lay.yaw["jared"] - yq)
    rng = max(lay.yaw["jared"], lay.yaw["vogler"], yq) - min(lay.yaw["jared"], lay.yaw["vogler"], yq)
    base = {"yaw_qr_deg": yq, "plate_fits_plinth": bool(lay.notes.get("fits", False)),
            "output_range_deg": rng, "output_travel_per_cycle_deg": travel}
    if not lay.notes.get("fits", False):
        return base
    tj = text_target("jared", words, lay, px, plinth=True)
    tv = text_target("vogler", words, lay, px, plinth=True)
    c = lay.qr_screen_centre()
    tq = qr_target(yq, lay, matrix, px, c, lay.module * lay.lam_qr(), lay.quiet)
    vg = S.VoxelGrid.from_bounds([-100, -100, 0.0], [100, 100, lay.h_s + lay.cap * 1.5], pitch_vox)
    base.update({"e_f": lay.e_f, "e_n": lay.e_n, "plinth_depth_mm": lay.e_f - lay.e_n,
                 "voxel_pitch_mm": pitch_vox, "screen_px_mm": px})
    for tag, cons in (("upper", False), ("lower", True)):
        res = S.solve(vg, [tj, tv, tq], lay, grounded_only=True, conservative=cons)
        g = res["views_grounded"]
        base[tag] = {"jared_uncovered": g[0]["uncovered_dark_fraction"], "vogler_uncovered": g[1]["uncovered_dark_fraction"],
                     "jared_bright_hit_px": g[0]["bright_pixels_hit"], "vogler_bright_hit_px": g[1]["bright_pixels_hit"],
                     "hull_volume_cm3": res["hull"]["volume_mm3"] / 1000.0,
                     "floating_volume_fraction": res["hull"]["floating_volume_fraction"]}
    if fine:
        pxf = 0.2
        tqf = qr_target(yq, lay, matrix, pxf, c, lay.module * lay.lam_qr(), lay.quiet)
        # fine box around the lattice plane only: the plate is where the QR is formed
        box = S.VoxelGrid.from_bounds([lay.e_f - lay.d_L, -(lay.a_w + 2.0), lay.z_wb - 2.0],
                                      [lay.e_f, lay.a_w + 2.0, lay.z_wt + 2.0], pitch_fine, rot_deg=-yq)
        for tag, cons in (("upper", False), ("lower", True)):
            res = S.solve(box, [tqf], lay, grounded_only=False, conservative=cons)
            q = res["views_hull"][0]
            base[tag].update({"qr_dark_modules": q["qr_dark_modules"],
                              "qr_dark_modules_ge90": q["qr_dark_modules_covered_ge_90pct"],
                              "qr_dark_mean_coverage": q["qr_dark_module_mean_coverage"],
                              "qr_bright_modules_hit": q["qr_bright_modules_hit"],
                              "lattice_slab_components": res["hull"]["components"]})
        base["voxel_pitch_fine_mm"] = pitch_fine
    return base


def name_only(cfg: Cfg, lay: Layout, words: dict, pitches=(1.2, 0.8, 0.5), px: float = 0.25) -> dict:
    """Gate A hull analysis, coarse to fine, both bounds."""
    tj = text_target("jared", words, lay, px, plinth=False)
    tv = text_target("vogler", words, lay, px, plinth=False)
    rows = []
    for pitch in pitches:
        vg = S.VoxelGrid.from_bounds([-98, -98, lay.h_s], [98, 98, lay.h_s + lay.cap * 1.45], pitch)
        row = {"voxel_pitch_mm": pitch, "voxels": vg.n}
        for tag, cons in (("upper", False), ("lower", True)):
            res = S.solve(vg, [tj, tv], lay, grounded_only=True, conservative=cons)
            g = res["views_grounded"]
            row[tag] = {"jared_uncovered": g[0]["uncovered_dark_fraction"], "vogler_uncovered": g[1]["uncovered_dark_fraction"],
                        "jared_iou": g[0]["iou"], "vogler_iou": g[1]["iou"],
                        "bright_hit_px": g[0]["bright_pixels_hit"] + g[1]["bright_pixels_hit"],
                        "components": res["hull"]["components"],
                        "floating_volume_fraction": res["hull"]["floating_volume_fraction"],
                        "hull_volume_cm3": res["hull"]["volume_mm3"] / 1000.0}
        rows.append(row)
    return {"screen_px_mm": px, "levels": rows}


# ------------------------------------------------------------ stage runs ---
def qr_only_sweep(cfg: Cfg, lay: Layout, plan, emitters=(1.0, 1.6, 2.0, 2.3, 2.6, 3.0, 3.4, 4.0),
                  fine_widths=(0.40, 0.45, 0.55), n_cam: int = 5) -> dict:
    """Gate B: decode window of the QR lattice coupon vs emitter size and fine-tie width.

    Exact lattice geometry, finite-emitter render, camera model, real decoders.
    """
    import copy

    from . import validate_optics as VO
    from .cad.sculpture import build_lattice, tessellate
    from .decode import DECODERS
    from .scene import Scene

    rng = np.random.default_rng(int(cfg.project.seed))
    cams = [dict()] + [dict(module_px=float(rng.uniform(7, 16)), blur=float(rng.uniform(0.3, 1.2)),
                            noise=float(rng.uniform(0.002, 0.012)),
                            cam=tuple(float(x) for x in rng.uniform(-10, 10, 3))) for _ in range(n_cam)]
    rows = []
    for fw in fine_widths:
        c2 = copy.deepcopy(cfg)
        c2.qr.tie_width_fine = float(fw)
        mesh = tessellate(build_lattice(c2, lay, plan))
        scene = Scene(lay, {"sculpture_lattice": mesh}, {}, "lattice coupon only")
        for s in emitters:
            cnt = {d: 0 for d in DECODERS}
            for k, cam in enumerate(cams):
                res, _ = VO.run_case(c2, scene, {0.0: mesh}, dict(cam, emitter=float(s)), 0.2, seed=k)
                for d in DECODERS:
                    cnt[d] += bool(res["pyramid"][d])
            rows.append({"fine_tie_mm": fw, "emitter_mm": s,
                         "penumbra_at_lattice_mm": s * (lay.L2 - lay.e_L) / (lay.L1 + lay.L2),
                         "tie_contrast": min(1.0, fw / (s * (lay.L2 - lay.e_L) / (lay.L1 + lay.L2))),
                         "cases": len(cams), **{d: cnt[d] for d in DECODERS}})
    return {"module_mm": lay.module, "rows": rows,
            "note": "counts = scan attempts decoded out of `cases` camera conditions (pyramid)"}


def run_stage(cfg: Cfg, stage: str, out_root="outputs", quick: bool = False) -> dict:
    """Run one feasibility stage and write outputs/validation/feasibility_<stage>.json."""
    import json
    import time
    from pathlib import Path

    from .cad.sculpture import qr_plan, word_layouts

    t0 = time.time()
    lay = compute_layout(cfg)
    words = word_layouts(cfg, lay)
    plan, qr_info = qr_plan(cfg, lay)
    out: dict = {"stage": stage, "config_hash": cfg._meta.hash, "seed": int(cfg.project.seed)}
    yaws = list(cfg.solver.yaw_candidates)
    if stage == "name-only":
        out["gate"] = "A"
        out["hull_analysis"] = name_only(cfg, lay, words, pitches=(1.2, 0.8) if quick else (1.2, 0.8, 0.5))
    elif stage == "qr-only":
        out["gate"] = "B"
        out["symbol_table"] = qr_info["table"]
        out["symbol_selected"] = qr_info["best"]
        out["decode_window"] = qr_only_sweep(cfg, lay, plan, n_cam=2 if quick else 5)
    elif stage == "integrated":
        out["gate"] = "C"
        ys = yaws[:3] if quick else yaws
        out["pure_candidates"] = [{k: v for k, v in pure_candidate(cfg, lay, words, plan.matrix, float(y)).items()
                                   if k != "module_coverage_upper"} for y in ys]
        out["zoned_candidates"] = [zoned_candidate(cfg, words, plan.matrix, float(y), fine=(float(y) == lay.yaw["qr"]))
                                   for y in ys]
        out["zoned_selected"] = zoned_candidate(cfg, words, plan.matrix, None, pitch_vox=1.0 if quick else 0.8,
                                                pitch_fine=0.4 if quick else 0.25)
    else:
        raise ValueError(f"unknown stage {stage!r}")
    out["runtime_s"] = round(time.time() - t0, 1)
    path = Path(out_root) / "validation" / f"feasibility_{stage}.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(out, indent=1, default=lambda x: float(x)))
    return out
