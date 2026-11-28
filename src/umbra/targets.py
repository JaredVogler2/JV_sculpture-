"""Canonical target masks (JARED, VOGLER, QR) and their metadata.

Writes assets/targets/{jared,vogler,qr}.png, qr.svg, qr_lattice.png and
metadata.json.  The QR symbol is decoded immediately with every available
decoder as a baseline (both the pristine symbol and the tied stencil pattern).
"""
from __future__ import annotations

import json
from pathlib import Path

import cv2
import numpy as np
import segno
from shapely import affinity

from .cad.sculpture import qr_plan, tie_widths, word_layouts
from .config import Cfg, resolve_path
from .decode import available, decode_flags
from .glyphs import rasterize, stroke_stats
from .layout import Layout, compute_layout
from . import qr as qrmod


def word_png(word, lay: Layout, px: float, margin: float = 10.0) -> tuple[np.ndarray, dict]:
    """Binary mask of a word at SCREEN scale (dark = 0 on white = 255)."""
    poly = affinity.scale(word.union, lay.M0, lay.M0, origin=(0, 0))
    minx, miny, maxx, maxy = poly.bounds
    w, h = int(np.ceil((maxx - minx + 2 * margin) / px)), int(np.ceil((maxy - miny + 2 * margin) / px))
    origin = (minx - margin, miny - margin)
    img = 255 - rasterize(poly, origin, px, (h, w))[::-1]
    mapping = {"px_mm": px, "origin_u_mm": origin[0], "origin_v_above_baseline_mm": origin[1],
               "row0": "top", "u_of_column": "origin_u + (col + 0.5) * px",
               "v_of_row": "origin_v + (rows - row - 0.5) * px (mm above the baseline on the screen)"}
    return img, mapping


def qr_png(matrix: np.ndarray, quiet: int = 4, scale: int = 10) -> np.ndarray:
    n = matrix.shape[0]
    img = np.full(((n + 2 * quiet) * scale,) * 2, 255, dtype=np.uint8)
    core = np.kron((~matrix).astype(np.uint8) * 255, np.ones((scale, scale), dtype=np.uint8))
    img[quiet * scale:(quiet + n) * scale, quiet * scale:(quiet + n) * scale] = core
    return img


def export_targets(cfg: Cfg, outdir: str | Path = "assets/targets", px: float = 0.1) -> dict:
    out = resolve_path(outdir)
    out.mkdir(parents=True, exist_ok=True)
    lay = compute_layout(cfg)
    words = word_layouts(cfg, lay)
    plan, info = qr_plan(cfg, lay)
    q = cfg.qr
    meta: dict = {"units": "mm", "config_hash": cfg._meta.hash, "decoders": available(),
                  "optics": {"L1": lay.L1, "L2": lay.L2, "M0_axis_plane_to_screen": lay.M0,
                             "source_height_body_mm": lay.h_s,
                             "image_axes": "u = -y_fixed (reading direction), v = z_fixed; viewer on the LED side"},
                  "states_yaw_deg": lay.yaw, "words": {}, "qr": {}}
    for state, word in words.items():
        img, mapping = word_png(word, lay, px)
        cv2.imwrite(str(out / f"{state}.png"), img)
        st = stroke_stats(word.union)
        meta["words"][state] = {
            "text": word.text, "file": f"{state}.png", "font": word.font,
            "cap_height_axis_plane_mm": word.cap_height, "ink_width_axis_plane_mm": word.width,
            "cap_height_screen_mm": word.cap_height * lay.M0, "ink_width_screen_mm": word.width * lay.M0,
            "x_scale": word.x_scale, "tracking_mm": word.tracking, "min_letter_gap_mm": word.min_gap,
            "image_offset_axis_plane_mm": lay.o_j if state == "jared" else lay.o_v,
            "stroke_width_axis_plane_mm": st, "mask_shape": list(img.shape), "mapping": mapping,
            "baseline": "v = 0 at the emitter height (slab top); screen v = h_s + M0 * v_axis_plane",
        }
    m = plan.matrix
    n = m.shape[0]
    canon = qr_png(m, 4, 10)
    cv2.imwrite(str(out / "qr.png"), canon)
    sq = segno.make(q.payload, version=int(q.version), error=info["best"]["ecc"].lower(),
                    mask=int(info["best"]["mask"]), micro=False, boost_error=False)
    sq.save(str(out / "qr.svg"), scale=10, border=4, xmldecl=True, svgns=True)
    poly, win = qrmod.lattice_polygon(plan, lay.module, tie_widths(cfg), float(q.gusset), float(q.frame_rail))
    ext = win + float(q.frame_rail)
    lpx = 0.05
    k = int(np.ceil(2 * ext / lpx))
    lattice = 255 - rasterize(poly, (-ext, -ext), lpx, (k, k))[::-1]
    cv2.imwrite(str(out / "qr_lattice.png"), lattice)
    padded = cv2.copyMakeBorder(lattice, 60, 60, 60, 60, cv2.BORDER_CONSTANT, value=255)
    uc, vc = lay.qr_screen_centre()
    meta["qr"] = {
        "payload": q.payload, "version": int(q.version), "modules": n, "mode": sq.mode,
        "ecc": info["best"]["ecc"], "mask_pattern": int(info["best"]["mask"]),
        "selection": "minimum stencil-tie cost over ECC in {M, L} and mask 0..7 (M preferred)",
        "selection_table": info["table"], "tie_plan": plan.stats,
        "ties": [{"kind": t.kind, "line": t.line, "a": t.a, "b": t.b, "class": t.cls} for t in plan.ties],
        "tie_widths_mm": tie_widths(cfg), "corner_gusset_neck_mm": float(q.gusset),
        "quiet_zone_modules_standard": 4, "quiet_zone_modules_design": float(q.quiet_modules),
        "module_pitch_lattice_mm": lay.module, "module_pitch_screen_mm": lay.module * lay.lam_qr(),
        "symbol_size_screen_mm": n * lay.module * lay.lam_qr(),
        "screen_centre_uv_mm": [uc, vc], "lattice_plane_depth_mm": lay.e_L,
        "files": {"canonical_png": "qr.png (10 px/module, 4-module quiet zone)", "canonical_svg": "qr.svg",
                  "stencil_png": f"qr_lattice.png ({lpx} mm/px at the lattice plane, ties + frame rail)"},
        "orientation": "row 0 = top, column 0 = left as seen on the screen by a viewer on the LED side",
        "intrusion": qrmod.intrusion_report(plan, lay.module, tie_widths(cfg), float(q.gusset)),
        "baseline_decode_canonical": decode_flags(canon, q.payload),
        "baseline_decode_stencil_unblurred": decode_flags(cv2.resize(padded, None, fx=0.25, fy=0.25,
                                                                     interpolation=cv2.INTER_AREA), q.payload),
    }
    meta["qr"]["capacity_table"] = qr_capacity_table(q.payload)
    meta["font_comparison"] = font_comparison(cfg)
    (out / "metadata.json").write_text(json.dumps(meta, indent=1, default=lambda x: float(x)))
    return meta


def qr_capacity_table(payload: str) -> list[dict]:
    """Which (version, ECC) pairs can hold the exact payload (byte mode)."""
    rows = []
    for version in (1, 2, 3):
        for ecc in "LMQH":
            try:
                s = segno.make(payload, version=version, error=ecc.lower(), micro=False, boost_error=False)
                rows.append({"version": version, "ecc": ecc, "fits": True, "mode": s.mode,
                             "modules": 17 + 4 * version})
            except Exception as exc:
                rows.append({"version": version, "ecc": ecc, "fits": False, "reason": str(exc)[:80]})
    up = payload.upper()
    try:
        s = segno.make(up, version=1, error="l", micro=False, boost_error=False)
        rows.append({"version": 1, "ecc": "L", "fits": True, "mode": s.mode, "modules": 21,
                     "payload": up, "rejected": "upper-case alphanumeric payload is not the exact required string"})
    except Exception:
        pass
    return rows


def font_comparison(cfg: Cfg) -> list[dict]:
    """Fit both words with every vendored font at the configured box (evidence for the font choice)."""
    from .glyphs import font_info, layout_word

    lay = compute_layout(cfg)
    rows = []
    for f in sorted(resolve_path("assets/fonts").glob("*.[ot]tf")):
        rel = f"assets/fonts/{f.name}"
        row = {"font": font_info(rel)["full_name"], "file": rel}
        for word in (cfg.text.jared, cfg.text.vogler):
            nat = layout_word(word, rel, lay.cap, None)
            fit = layout_word(word, rel, lay.cap, lay.width, tuple(cfg.text.x_scale_limits), float(cfg.text.flatten_tol))
            st = stroke_stats(fit.union)
            row[word] = {"natural_width_mm": round(nat.width, 1), "x_scale": round(fit.x_scale, 3),
                         "tracking_mm": round(fit.tracking, 2), "min_gap_mm": round(fit.min_gap, 2),
                         "median_stroke_mm": round(st["median"], 2)}
        rows.append(row)
    return rows
