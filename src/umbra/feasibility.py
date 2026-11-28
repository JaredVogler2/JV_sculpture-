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
    elif stage == "tradeoff":
        out["gate"] = "C (Pareto)"
        out["sweep"] = tradeoff_sweep(cfg, n_cases=8 if quick else 16)
        tradeoff_figure(out["sweep"], Path(out_root) / "renders" / "tradeoff.png")
    else:
        raise ValueError(f"unknown stage {stage!r}")
    out["runtime_s"] = round(time.time() - t0, 1)
    path = Path(out_root) / "validation" / f"feasibility_{stage}.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(out, indent=1, default=lambda x: float(x)))
    return out


# ------------------------------------------------------------ trade-offs ---
def _yaw_window(cfg: Cfg, scene, variants: dict, steps=(0.5, 1.0, 1.5, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0)) -> float:
    """Largest |yaw error| (deg) at which all primary decoders still decode at +/- that error."""
    from . import validate_optics as VO
    from .decode import PRIMARY

    ok = 0.0
    for d in steps:
        good = True
        for sgn in (-1.0, 1.0):
            res, _ = VO.run_case(cfg, scene, variants, {"yaw": sgn * d}, 0.25, seed=7)
            good &= all(res["pyramid"][k] for k in PRIMARY)
        if not good:
            break
        ok = d
    return ok


def _qr_rate(cfg: Cfg, scene, variants: dict, n: int = 16, emitter: float | None = None) -> float:
    from . import validate_optics as VO
    from .decode import PRIMARY

    hits = 0
    for k, (_, case) in enumerate(VO.random_cases(n, int(cfg.project.seed) + 101)):
        case = dict(case, feature=0.0)
        if emitter is not None:
            case["emitter"] = float(emitter)
        res, _ = VO.run_case(cfg, scene, variants, case, 0.25, seed=k)
        hits += all(res["pyramid"][d] for d in PRIMARY)
    return hits / n


def _hard_cases(n: int, seed: int) -> list[dict]:
    """Deliberately harsher than the declared envelope: used only to rank design variants."""
    rng = np.random.default_rng(seed)
    out = []
    for _ in range(n):
        out.append({"yaw": float(rng.uniform(-1.5, 1.5)), "tilt": tuple(float(x) for x in rng.uniform(-0.6, 0.6, 2)),
                    "src": (float(rng.uniform(-15, 15)), float(rng.uniform(-4, 4)), float(rng.uniform(-4, 4))),
                    "emitter": float(rng.uniform(2.2, 3.8)), "L2": float(rng.uniform(200, 400)),
                    "feature": float(rng.choice([-0.10, 0.0, 0.10])), "ambient": float(rng.uniform(0.02, 0.35)),
                    "blur": float(rng.uniform(0.3, 2.0)), "noise": float(rng.uniform(0.002, 0.02)),
                    "cam": tuple(float(x) for x in rng.uniform(-15, 15, 3)), "module_px": float(rng.uniform(4.5, 14.0)),
                    "lattice_play": (float(rng.uniform(-0.25, 0.25)), float(rng.uniform(0.0, 0.25)),
                                     float(rng.uniform(-0.36, 0.36)), float(rng.uniform(-0.36, 0.36))),
                    "shrink": float(rng.uniform(0.993, 1.0)), "exposure": float(rng.uniform(0.6, 1.4))})
    return out


def _qr_rate_hard(cfg: Cfg, scene, variants: dict, n: int) -> float:
    from . import validate_optics as VO
    from .decode import PRIMARY

    hits = 0
    for k, case in enumerate(_hard_cases(n, int(cfg.project.seed) + 202)):
        res, _ = VO.run_case(cfg, scene, variants, case, 0.25, seed=k)
        hits += all(res["pyramid"][d] for d in PRIMARY)
    return hits / n


def tradeoff_sweep(cfg: Cfg, modules=(1.8, 2.0, 2.2, 2.4, 2.6), emitters=(1.0, 1.6, 2.3, 3.0, 3.4, 4.0),
                   n_cases: int = 16, n_hard: int = 24) -> dict:
    """Pareto evidence for the frozen design point (module 2.2 mm, emitter 3.0 mm).

    Module sweep: for each module the text width is grown (2 mm steps) until the
    lattice plate fits the block; the QR is rendered from exact lattice + plinth
    geometry and stressed.  Emitter sweep (design module): word IoU of the exported
    cap versus QR robustness.
    """
    import copy

    from . import metrics as M
    from . import validate_optics as VO
    from .build import load_exported_meshes
    from .cad import sculpture as sc
    from .optics import default_grid
    from .scene import Scene, standin_fixed

    out: dict = {"modules": [], "emitters": [], "n_cases": n_cases}
    fixed = standin_fixed()
    exported = load_exported_meshes("outputs")
    letter_rise = float(exported["sculpture_cap"][0][:, 2].max()) - compute_layout(cfg).h_s   # same text in all variants
    for m in modules:
        c2 = copy.deepcopy(cfg)
        c2.qr.module = float(m)
        lay = compute_layout(c2, strict=False)
        while not lay.notes.get("fits") and c2.text.width < 160:
            c2.text.width = float(c2.text.width) + 2.0
            lay = compute_layout(c2, strict=False)
        row = {"module_mm": m, "text_width_axis_mm": float(c2.text.width), "fits": bool(lay.notes.get("fits"))}
        if not row["fits"]:
            out["modules"].append(row)
            continue
        plan, _ = sc.qr_plan(c2, lay)
        body = {"sculpture_plinth": sc.tessellate(sc.build_plinth(c2, lay).val()),
                "sculpture_lattice": sc.tessellate(sc.build_lattice(c2, lay, plan))}
        scene = Scene(lay, body, fixed, "stand-in")
        variants = {0.0: body["sculpture_lattice"]}
        for off in (-0.10, 0.10):                      # print feature offset variants
            c3 = copy.deepcopy(c2)
            c3.qr.hole_comp = float(c2.qr.hole_comp) - off
            variants[off] = sc.tessellate(sc.build_lattice(c3, lay, plan))
        top = lay.h_s + letter_rise
        row.update({
            "baseline_height_mm": lay.h_s, "sculpture_height_mm": top,
            "plinth_sweep_radius_mm": lay.notes["plinth_sweep_radius"],
            "fits_mechanism_keepout": bool(lay.notes["plinth_sweep_radius"] <= 80.0),
            "qr_on_screen_mm": lay.notes["qr_screen_size"], "word_width_on_screen_mm": lay.notes["text_width_on_screen"],
            "module_on_screen_mm": lay.notes["qr_module_on_screen"],
            "penumbra_over_module": float(c2.optics.emitter.size) * (lay.L2 - lay.e_L) / (lay.L1 + lay.L2) / m,
            "qr_rate_combined": _qr_rate(c2, scene, variants, n_cases),
            "qr_rate_hard": _qr_rate_hard(c2, scene, variants, n_hard),
            "yaw_window_deg": _yaw_window(c2, scene, variants),
            "meets_brief_qr_size_80_140": bool(80.0 <= lay.notes["qr_screen_size"] <= 140.0),
        })
        out["modules"].append(row)
    lay = compute_layout(cfg)
    words = sc.word_layouts(cfg, lay)
    body = {k: (v[0], v[1]) for k, v in exported.items()}
    scene = Scene(lay, body, fixed, "stand-in")
    variants = {0.0: body["sculpture_lattice"]}
    grid = default_grid(lay, 0.25)
    for s in emitters:
        em = dict(cfg.optics.emitter, size=float(s))
        row = {"emitter_mm": s, "penumbra_at_letters_on_screen_mm": s * lay.L2 / lay.L1,
               "fine_tie_contrast": min(1.0, float(cfg.qr.tie_width_fine) / (s * (lay.L2 - lay.e_L) / (lay.L1 + lay.L2)))}
        for state in ("jared", "vogler"):
            ill = VO.render_state(scene, state, grid, em)
            row[f"iou_{state}"] = M.text_metrics(ill, M.word_target(words[state], lay, grid), lay, grid)["iou"]
        row["qr_rate_combined"] = _qr_rate(cfg, scene, variants, n_cases, emitter=s)
        out["emitters"].append(row)
    out["notes"] = {"qr_rate_combined": f"{n_cases} seeded cases inside the declared envelope",
                    "qr_rate_hard": f"{n_hard} seeded cases deliberately harsher than the envelope (ranking only)",
                    "yaw_window_deg": "largest tested |yaw error| decoded by all three primary decoders (max 8)"}
    return out


def tradeoff_figure(res: dict, path) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(1, 2, figsize=(13, 4.6))
    mods = [r for r in res["modules"] if r.get("fits")]
    x = [r["module_mm"] for r in mods]
    a = ax[0]
    a.plot(x, [r["yaw_window_deg"] for r in mods], "o-", color="0.1", label="QR yaw window (deg, all decoders)")
    a.plot(x, [8 * r["qr_rate_combined"] for r in mods], "s--", color="0.45", label="QR pass rate, envelope (x8)")
    a.plot(x, [8 * r["qr_rate_hard"] for r in mods], "d-", color="tab:blue", label="QR pass rate, harsh set (x8)")
    a.set_xlabel("QR module at the lattice (mm)")
    a.set_ylabel("deg  /  rate x 8")
    a.set_ylim(0, 8.8)
    b = a.twinx()
    b.plot(x, [r["sculpture_height_mm"] for r in mods], "^:", color="tab:red", label="sculpture height (mm)")
    b.plot(x, [r["qr_on_screen_mm"] for r in mods], "v:", color="tab:green", label="QR size on screen (mm)")
    b.axhspan(80.0, 140.0, color="tab:green", alpha=0.08)
    b.set_ylabel("mm", color="tab:red")
    a.axvline(2.2, color="0.6", lw=6, alpha=0.25)
    h1, l1 = a.get_legend_handles_labels()
    h2, l2 = b.get_legend_handles_labels()
    a.legend(h1 + h2, l1 + l2, fontsize=8, loc="lower right")
    a.set_title("Module size: robustness vs sculpture height (sweep radius is 79.5 mm for all)")
    e = res["emitters"]
    x = [r["emitter_mm"] for r in e]
    c = ax[1]
    c.plot(x, [r["iou_jared"] for r in e], "o-", color="0.1", label="JARED IoU")
    c.plot(x, [r["iou_vogler"] for r in e], "o--", color="0.4", label="VOGLER IoU")
    c.plot(x, [r["qr_rate_combined"] for r in e], "s-", color="tab:blue", label="QR combined stress pass rate")
    c.axvspan(2.3, 3.4, color="0.6", alpha=0.25, label="decode window (Gate B)")
    c.axvline(3.0, color="tab:blue", lw=0.8)
    c.set_xlabel("effective emitter size (mm)")
    c.set_ylim(0.0, 1.05)
    c.legend(fontsize=8, loc="lower left")
    c.set_title("Emitter size: letter sharpness vs QR robustness")
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)
