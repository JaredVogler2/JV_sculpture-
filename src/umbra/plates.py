"""Print-plate layout (shelf packing on the configured bed) and 3MF export."""
from __future__ import annotations

import json
from pathlib import Path

from .config import Cfg


def pack_plates(items: list[dict], bed=(180.0, 180.0), gap: float = 5.0, margin: float = 3.0) -> list[list[dict]]:
    """Greedy shelf packing of rectangles (w, d) into bed-sized plates, largest first."""
    W, D = bed[0] - 2 * margin, bed[1] - 2 * margin
    todo = sorted(items, key=lambda i: -max(i["w"], i["d"]))
    plates: list[list[dict]] = []
    shelves: list[list[dict]] = []           # per plate: list of shelves {y, h, x}
    for it in todo:
        w, d = it["w"], it["d"]
        if w > W + 1e-6 and d <= W and w <= D:   # rotate if that is the only way to fit
            w, d = d, w
        placed = False
        for p, sh in zip(plates, shelves):
            for s in sh:
                if s["x"] + w <= W + 1e-6 and d <= s["h"] + 1e-6:
                    p.append({**it, "x": s["x"] + margin, "y": s["y"] + margin, "w": w, "d": d})
                    s["x"] += w + gap
                    placed = True
                    break
            if placed:
                break
            y = sh[-1]["y"] + sh[-1]["h"] + gap
            if y + d <= D + 1e-6:
                sh.append({"y": y, "h": d, "x": w + gap})
                p.append({**it, "x": margin, "y": y + margin, "w": w, "d": d})
                placed = True
                break
        if not placed:
            plates.append([{**it, "x": margin, "y": margin, "w": w, "d": d}])
            shelves.append([{"y": 0.0, "h": d, "x": w + gap}])
    return plates


def plate_layout(cfg: Cfg, out_root="outputs") -> dict:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    from .validate import manifest_parts

    out_root = Path(out_root)
    bed = cfg.printing.bed
    items = []
    for r in manifest_parts(out_root):
        bb = r.get("bbox_print_mm") or [0, 0, 0]
        if "coupon" in r["name"] or "aperture_plate" in r["name"]:
            group = "calibration / small"
        else:
            group = r["group"]
        for k in range(r["quantity"]):
            items.append({"name": r["name"] + (f" #{k + 1}" if r["quantity"] > 1 else ""), "w": float(bb[0]),
                          "d": float(bb[1]), "h": float(bb[2]), "group": group})
    plates = pack_plates(items, bed)
    env = max(items, key=lambda i: max(i["w"], i["d"]))
    tall = max(items, key=lambda i: i["h"])
    report = {"bed_mm": list(bed), "plates": [[{k: (round(v, 1) if isinstance(v, float) else v) for k, v in it.items()}
                                               for it in p] for p in plates],
              "plate_count": len(plates),
              "largest_footprint": {"part": env["name"], "mm": [env["w"], env["d"]]},
              "tallest_part": {"part": tall["name"], "mm": tall["h"]},
              "all_parts_fit_bed": all(max(i["w"], i["d"]) <= min(bed[0], bed[1]) and i["h"] <= bed[2] for i in items),
              "note": "bounding-box shelf packing in the documented print orientations; plates can be merged or "
                      "split freely - every part is an independent print"}
    (out_root / "production").mkdir(parents=True, exist_ok=True)
    (out_root / "production" / "print_plates.json").write_text(json.dumps(report, indent=1))
    n = len(plates)
    cols = min(n, 4)
    rows = (n + cols - 1) // cols
    fig, axes = plt.subplots(rows, cols, figsize=(4.2 * cols, 4.4 * rows), squeeze=False)
    for k, ax in enumerate(axes.ravel()):
        ax.set_aspect("equal")
        ax.set_xlim(0, bed[0])
        ax.set_ylim(0, bed[1])
        ax.set_xticks([])
        ax.set_yticks([])
        if k >= n:
            ax.axis("off")
            continue
        ax.set_title(f"plate {k + 1}", fontsize=10)
        for it in plates[k]:
            col = {"sculpture": "0.25", "mechanism": "0.55"}.get(it["group"], "0.8")
            ax.add_patch(plt.Rectangle((it["x"], it["y"]), it["w"], it["d"], fc=col, ec="k", lw=0.6))
            ax.text(it["x"] + it["w"] / 2, it["y"] + it["d"] / 2, it["name"].replace("mech_", "").replace("sculpture_", "S:"),
                    ha="center", va="center", fontsize=5.5, color="w" if col != "0.8" else "k",
                    rotation=90 if it["d"] > 1.6 * it["w"] else 0)
    fig.suptitle(f"Print plates on a {bed[0]:.0f} x {bed[1]:.0f} mm bed (bounding boxes, print orientation)", fontsize=11)
    fig.tight_layout()
    fig.savefig(out_root / "renders" / "print_plates.png", dpi=120)
    plt.close(fig)
    return report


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
