"""Print-plate layout (shelf packing on the configured bed) and 3MF export."""
from __future__ import annotations

import json
from pathlib import Path

from .config import Cfg


def _maxrects_place(free: list, w: float, h: float):
    """Best-short-side-fit position for a w x h box (rotation allowed); None if it does not fit."""
    best = None
    for fx, fy, fw, fh in free:
        for ww, hh, rot in ((w, h, False), (h, w, True)):
            if ww <= fw + 1e-9 and hh <= fh + 1e-9:
                key = (min(fw - ww, fh - hh), max(fw - ww, fh - hh))
                if best is None or key < best[0]:
                    best = (key, fx, fy, ww, hh, rot)
    return best


def _maxrects_split(free: list, x: float, y: float, w: float, h: float) -> list:
    out = []
    for fx, fy, fw, fh in free:
        if x >= fx + fw or x + w <= fx or y >= fy + fh or y + h <= fy:
            out.append((fx, fy, fw, fh))
            continue
        if x > fx:
            out.append((fx, fy, x - fx, fh))
        if x + w < fx + fw:
            out.append((x + w, fy, fx + fw - x - w, fh))
        if y > fy:
            out.append((fx, fy, fw, y - fy))
        if y + h < fy + fh:
            out.append((fx, y + h, fw, fy + fh - y - h))
    pruned = []
    for i, a in enumerate(out):        # drop rectangles contained in another one
        if any(j != i and a[0] >= b[0] - 1e-9 and a[1] >= b[1] - 1e-9 and a[0] + a[2] <= b[0] + b[2] + 1e-9
               and a[1] + a[3] <= b[1] + b[3] + 1e-9 and (a != b or j < i) for j, b in enumerate(out)):
            continue
        pruned.append(a)
    return pruned


ORDERINGS = {
    "area": lambda i: (-(i["w"] * i["d"]), i["name"]),
    "long_side": lambda i: (-max(i["w"], i["d"]), -(i["w"] * i["d"]), i["name"]),
    "short_side": lambda i: (-min(i["w"], i["d"]), -(i["w"] * i["d"]), i["name"]),
    "perimeter": lambda i: (-(i["w"] + i["d"]), i["name"]),
}


def pack_plates(items: list[dict], bed=(180.0, 180.0), gap: float = 5.0, margin: float = 3.0) -> list[list[dict]]:
    """Fewest plates over several MaxRects orderings (deterministic)."""
    best = None
    for key in ORDERINGS.values():
        res = _pack_once(sorted(items, key=key), bed, gap, margin)
        if best is None or len(res) < len(best):
            best = res
    return best or []


def _pack_once(items: list[dict], bed, gap: float, margin: float) -> list[list[dict]]:
    """MaxRects (best short side fit) packing in the given order.

    Each placed item gets x, y (lower-left corner on the bed), its placed w / d and
    ``rot`` = True when it was turned 90 deg about z.
    """
    W, D = bed[0] - 2 * margin + gap, bed[1] - 2 * margin + gap
    plates: list[dict] = []
    for it in items:
        w, h = it["w"] + gap, it["d"] + gap
        target = None
        for p in plates:
            pos = _maxrects_place(p["free"], w, h)
            if pos is not None:
                target = (p, pos)
                break
        if target is None:
            p = {"free": [(0.0, 0.0, W, D)], "items": []}
            pos = _maxrects_place(p["free"], w, h)
            if pos is None:
                raise ValueError(f"{it['name']} does not fit the bed {bed}")
            plates.append(p)
            target = (p, pos)
        p, (_, x, y, ww, hh, rot) = target
        p["free"] = _maxrects_split(p["free"], x, y, ww, hh)
        p["items"].append({**it, "x": x + margin, "y": y + margin, "w": ww - gap, "d": hh - gap, "rot": rot})
    return [p["items"] for p in plates]


STAGES = (("1-calibration", "print first: fit coupons and the optical coupon"),
          ("2-gates", "Gate A (letter cap on its riser) and Gate B (QR plates in their stand); the cap and "
                      "lattice are the production parts"),
          ("3-production", "the rest of the sculpture, the mechanism and the LED arm"))


def _stage(rec: dict) -> str:
    n = rec["name"]
    if "coupon" in n and not n.startswith("qr_coupon_stand"):
        return "1-calibration"
    if rec["group"] == "prototype" or n in ("sculpture_cap", "sculpture_lattice"):
        return "2-gates"
    return "3-production"


def plate_layout(cfg: Cfg, out_root="outputs") -> dict:
    """Pack every part (incl. spares, coupons, prototypes) onto plates grouped by stage and
    filament; write a 3MF per plate with the parts already placed, plus a plan figure."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    from .materials import material_of, quantity
    from .validate import manifest_parts

    out_root = Path(out_root)
    bed = cfg.printing.bed
    groups: dict = {}
    every = []
    for r in manifest_parts(out_root, include_prototypes=True):
        bb = r.get("bbox_print_mm") or [0, 0, 0]
        mat = material_of(cfg, r["name"])
        n = quantity(cfg, r["name"], r["quantity"])
        for k in range(n):
            it = {"name": r["name"] + (f" #{k + 1}" if n > 1 else ""), "part": r["name"], "stl": str(r["stl"]),
                  "w": float(bb[0]), "d": float(bb[1]), "h": float(bb[2]), "material": mat, "stage": _stage(r)}
            groups.setdefault((it["stage"], mat), []).append(it)
            every.append(it)
    plates = []
    for stage, _ in STAGES:
        for mat in cfg.printing.materials:
            for p in pack_plates(groups.get((stage, mat), []), bed):
                plates.append({"stage": stage, "material": mat, "items": p})
    env = max(every, key=lambda i: max(i["w"], i["d"]))
    tall = max(every, key=lambda i: i["h"])
    files = export_plates_3mf(plates, out_root / "3mf" / "plates", bed)
    report = {"bed_mm": list(bed), "printer": cfg.printing.get("printer"), "scheme": cfg.printing.scheme,
              "plate_count": len(plates), "plates": [
                  {"file": f, "stage": p["stage"], "material": p["material"],
                   "items": [{k: (round(v, 1) if isinstance(v, float) else v) for k, v in it.items() if k != "stl"}
                             for it in p["items"]]} for p, f in zip(plates, files)],
              "largest_footprint": {"part": env["name"], "mm": [env["w"], env["d"]]},
              "tallest_part": {"part": tall["name"], "mm": tall["h"]},
              "all_parts_fit_bed": all(max(i["w"], i["d"]) <= min(bed[0], bed[1]) and i["h"] <= bed[2] for i in every),
              "fits_design_bed_180": all(max(i["w"], i["d"]) <= 180.0 and i["h"] <= 180.0 for i in every),
              "note": "bounding-box shelf packing in the documented print orientations; each plate is a 3MF with "
                      "the parts placed - open it in the printer's slicer and pick the printer and filament profile"}
    (out_root / "production").mkdir(parents=True, exist_ok=True)
    (out_root / "production" / "print_plates.json").write_text(json.dumps(report, indent=1))
    n = len(plates)
    cols = min(n, 4)
    rows = (n + cols - 1) // cols
    fig, axes = plt.subplots(rows, cols, figsize=(4.4 * cols, 4.7 * rows), squeeze=False)
    for k, ax in enumerate(axes.ravel()):
        ax.set_aspect("equal")
        ax.set_xlim(0, bed[0])
        ax.set_ylim(0, bed[1])
        ax.set_xticks([])
        ax.set_yticks([])
        if k >= n:
            ax.axis("off")
            continue
        p = plates[k]
        black = p["material"] == "black_petg"
        ax.set_facecolor("0.93")
        ax.set_title(f"plate {k + 1}: {p['stage']} - {'black PETG' if black else 'white PLA+'}", fontsize=9)
        for it in p["items"]:
            ax.add_patch(plt.Rectangle((it["x"], it["y"]), it["w"], it["d"], fc="0.12" if black else "white",
                                       ec="k", lw=0.7))
            ax.text(it["x"] + it["w"] / 2, it["y"] + it["d"] / 2,
                    it["name"].replace("mech_", "").replace("sculpture_", "S:"), ha="center", va="center",
                    fontsize=5.5, color="w" if black else "k", rotation=90 if it["d"] > 1.6 * it["w"] else 0)
    fig.suptitle(f"Print plates on the {bed[0]:.0f} x {bed[1]:.0f} mm bed of the {cfg.printing.get('printer', '')}"
                 f" - scheme '{cfg.printing.scheme}'", fontsize=10)
    fig.tight_layout()
    fig.savefig(out_root / "renders" / "print_plates.png", dpi=120)
    plt.close(fig)
    return report


def export_plates_3mf(plates: list[dict], out_dir: Path, bed) -> list[str]:
    """One 3MF per plate: every part placed at its packed position (rotated if the packer did)."""
    import numpy as np
    import trimesh

    out_dir.mkdir(parents=True, exist_ok=True)
    for old in out_dir.glob("*.3mf"):
        old.unlink()
    files = []
    for k, p in enumerate(plates, start=1):
        scene = trimesh.Scene()
        for it in p["items"]:
            m = trimesh.load(it["stl"], force="mesh")
            if it.get("rot"):
                m.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [0, 0, 1]))
            lo = m.bounds[0]
            m.apply_translation([it["x"] - lo[0], it["y"] - lo[1], -lo[2]])
            scene.add_geometry(m, node_name=it["name"].replace(" ", "_").replace("#", "n"),
                               geom_name=it["name"].replace(" ", "_").replace("#", "n"))
        name = f"plate_{k:02d}_{p['stage']}_{p['material']}.3mf"
        scene.export(out_dir / name, file_type="3mf")
        back = trimesh.load(out_dir / name)
        lo, hi = back.bounds
        assert len(back.geometry) == len(p["items"]), name
        assert lo[0] >= -1e-6 and lo[1] >= -1e-6 and hi[0] <= bed[0] + 1e-6 and hi[1] <= bed[1] + 1e-6, name
        files.append(str((out_dir / name).relative_to(out_dir.parents[1])))
    return files


def export_3mf(out_root="outputs") -> dict:
    """Write one 3MF per printed part (millimetres) and verify each by reloading it."""
    import trimesh

    from .validate import manifest_parts

    out_root = Path(out_root)
    d = out_root / "3mf"
    d.mkdir(parents=True, exist_ok=True)
    res = {}
    for r in manifest_parts(out_root):
        if not r["stl"].exists():
            continue
        m = trimesh.load(r["stl"], force="mesh")
        p = d / f"{r['name']}.3mf"
        try:
            m.export(p, file_type="3mf")
            back = trimesh.load(p, force="mesh")
            ok = abs(back.volume - m.volume) / abs(m.volume) < 1e-6 and back.is_watertight
            res[r["name"]] = {"file": str(p.relative_to(out_root)), "valid": bool(ok)}
        except Exception as exc:  # report, never pretend
            res[r["name"]] = {"file": None, "valid": False, "error": f"{type(exc).__name__}: {exc}"}
    (out_root / "production" / "3mf_manifest.json").write_text(json.dumps(res, indent=1))
    return res
