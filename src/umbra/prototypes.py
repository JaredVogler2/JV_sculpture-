"""Gate A / Gate B bench prototypes and the optical FDM calibration coupon.

* name-only prototype: the production cap on a plain thin-walled riser that puts
  the text baseline at the design height (no QR, no mechanism);
* QR coupon: the production lattice plate in a slotted bench stand;
* optical coupon: tie widths, corner gussets, module openings and one finder
  pattern, to find the thinnest reliably printed ligament before printing the
  lattice.
"""
from __future__ import annotations

import json
from pathlib import Path

import cadquery as cq
import numpy as np
from shapely.geometry import Polygon, box
from shapely.ops import unary_union

from .build import sha256
from .cad import sculpture as sc
from .config import Cfg
from .layout import Layout


def build_riser(cfg: Cfg, lay: Layout) -> cq.Workplane:
    """Thin-walled tube with the plinth outline; carries the cap at the design height."""
    wall = 1.6
    ring = lay.plinth.difference(lay.plinth.buffer(-wall, join_style=2))
    b = float(cfg.sculpture.boss)
    bosses = [Polygon(c + np.array([[-b, -b], [b, -b], [b, b], [-b, b]]) / 2.0).intersection(lay.plinth)
              for c in sc.boss_centres(cfg, lay)]
    body = sc._extrude(unary_union([ring] + bosses), 0.0, lay.z_slab)
    pilot, depth = float(cfg.sculpture.lid_screw.pilot), float(cfg.sculpture.lid_screw.depth)
    for c in sc.boss_centres(cfg, lay):
        body = body.cut(cq.Workplane("XY").workplane(offset=lay.z_slab - depth).center(float(c[0]), float(c[1]))
                        .circle(pilot / 2).extrude(depth + 0.1))
    return body


def build_coupon_stand(cfg: Cfg, lay: Layout) -> cq.Workplane:
    """Slotted block that holds the lattice plate upright on the bench."""
    c = float(cfg.sculpture.plate_clearance)
    w, d, h, slot_d = lay.w_f + 16.0, 36.0, 14.0, 8.0
    body = cq.Workplane("XY").box(w, d, h, centered=(True, True, False))
    slot = cq.Workplane("XY").workplane(offset=h - slot_d).rect(lay.w_f + 2 * c, lay.d_L + 2 * c).extrude(slot_d + 0.1)
    return body.cut(slot)


def optical_coupon_outline(cfg: Cfg, lay: Layout) -> tuple[Polygon, dict]:
    """2-D outline (mm) of the optical calibration coupon."""
    m, t = lay.module, 3.0
    parts, legend = [], {}
    # (1) tie-width ladder: 2-module gaps bridged by ties of increasing width
    widths = [0.35, 0.40, 0.45, 0.50, 0.60, 0.80]
    x = 0.0
    for k, w in enumerate(widths):
        parts += [box(x, 0, x + 2 * m, 3 * m), box(x, 5 * m, x + 2 * m, 8 * m),
                  box(x + m - w / 2, 3 * m - 0.3, x + m + w / 2, 5 * m + 0.3)]
        legend[f"tie_{k}"] = {"width_mm": w, "x_mm": x + m}
        x += 3 * m
    ladder_w = x - m
    parts.append(box(0, 8 * m, ladder_w, 8 * m + 2.0))            # spine joining the ladder
    # (2) corner gussets: diagonal module pairs joined by necks 0.6 / 0.9 / 1.2
    y0 = -6 * m
    for k, neck in enumerate((0.6, 0.9, 1.2)):
        gx = k * 5 * m
        g = neck / np.sqrt(2)
        cxm, cym = gx + 2 * m, y0 + 2 * m
        parts += [box(gx, y0 + 2 * m, gx + 2 * m, y0 + 4 * m), box(gx + 2 * m, y0, gx + 4 * m, y0 + 2 * m),
                  Polygon([(cxm + g, cym), (cxm, cym + g), (cxm - g, cym), (cxm, cym - g)])]
        legend[f"gusset_{k}"] = {"neck_mm": neck}
    parts.append(box(0, y0 + 4 * m, ladder_w, 0))                 # body between gussets and ladder
    # (3) a finder pattern with its two fine centre ties, inside a window
    fx, fy = ladder_w + 3 * m, y0
    ring = box(fx, fy, fx + 7 * m, fy + 7 * m).difference(box(fx + m, fy + m, fx + 6 * m, fy + 6 * m))
    centre = box(fx + 2 * m, fy + 2 * m, fx + 5 * m, fy + 5 * m)
    fw = float(cfg.qr.tie_width_fine)
    ties = [box(fx + m - fw, fy + 5 * m - fw / 2, fx + 2 * m + fw, fy + 5 * m + fw / 2),
            box(fx + 5 * m - fw, fy + 2 * m - fw / 2, fx + 6 * m + fw, fy + 2 * m + fw / 2)]
    frame = box(fx - 3 * m, fy - 3 * m, fx + 10 * m, fy + 10 * m).difference(box(fx - 2 * m, fy - 2 * m, fx + 9 * m, fy + 9 * m))
    stems = [box(fx - 2 * m - 0.3, fy + 3.5 * m - 0.3, fx + 0.3, fy + 3.5 * m + 0.3),
             box(fx + 7 * m - 0.3, fy + 3.5 * m - 0.3, fx + 9 * m + 0.3, fy + 3.5 * m + 0.3)]
    parts += [ring, centre, frame] + ties + stems
    parts.append(box(ladder_w - 0.1, fy + 2 * m, fx - 3 * m + 0.1, fy + 5 * m))   # bridge to the main body
    # (4) module openings: 2x4 checker of open/solid modules in a solid tab
    tab = box(0, y0 - 5 * m, 9 * m, y0 + 0.1)
    holes = [box((1 + 2 * i) * m, y0 - (2 + 2 * j) * m, (2 + 2 * i) * m, y0 - (1 + 2 * j) * m)
             for i in range(4) for j in range(2)]
    parts.append(tab.difference(unary_union(holes)))
    legend["module_mm"] = m
    legend["thickness_mm"] = t
    return unary_union(parts), legend


def build_optical_coupon(cfg: Cfg, lay: Layout) -> tuple[cq.Workplane, dict]:
    outline, legend = optical_coupon_outline(cfg, lay)
    return sc._extrude(outline, 0.0, legend["thickness_mm"]), legend


def export_prototypes(cfg: Cfg, out_root, built: dict) -> dict:
    out = Path(out_root) / "prototypes"
    out.mkdir(parents=True, exist_ok=True)
    lay: Layout = built["layout"]
    coupon, legend = build_optical_coupon(cfg, lay)
    shapes = {"name_only_riser": build_riser(cfg, lay), "qr_coupon_stand": build_coupon_stand(cfg, lay),
              "optical_coupon": coupon}
    summary = {}
    for name, wp in shapes.items():
        shp = wp.val()
        cq.exporters.export(wp, str(out / f"{name}.step"))
        cq.exporters.export(wp, str(out / f"{name}.stl"), tolerance=0.01, angularTolerance=0.1)
        bb = shp.BoundingBox()
        summary[name] = {"bbox_mm": [round(bb.xlen, 2), round(bb.ylen, 2), round(bb.zlen, 2)],
                         "volume_mm3": round(shp.Volume(), 1), "valid": bool(shp.isValid()),
                         "solids": len(shp.Solids()), "sha256_stl": sha256(out / f"{name}.stl")}
    summary["optical_coupon"]["legend"] = legend
    notes = {
        "name_only": "Gate A bench prototype = outputs/stl/sculpture_cap.stl screwed onto name_only_riser.stl "
                     "(4 x M3x10 countersunk); LED at the baseline height, rotate by hand between 0 and 90 deg.",
        "qr_only": "Gate B bench coupon = outputs/stl/sculpture_lattice.stl held upright in qr_coupon_stand.stl; "
                   f"LED {lay.L1 + lay.e_L:.0f} mm in front of the plate, "
                   f"{lay.h_s - (lay.z_floor - float(cfg.sculpture.plate_tongue)):.1f} mm above its bottom edge.",
        "optical_coupon": "print first: thinnest surviving tie, gusset necks, module openings, one finder pattern.",
    }
    (out / "prototypes_manifest.json").write_text(json.dumps({"parts": summary, "notes": notes,
                                                              "config_hash": cfg._meta.hash}, indent=1))
    return {k: v["bbox_mm"] for k, v in summary.items()}
