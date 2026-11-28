"""Slicer readiness: run PrusaSlicer (if installed) on every exported STL.

Numbers reported here (filament, time, layers) are read back from the G-code
the slicer actually produced.  If no slicer is installed the report says
NOT_SLICED and nothing is estimated.
"""
from __future__ import annotations

import json
import re
import shutil
import subprocess
from pathlib import Path

from .config import Cfg
from .materials import budget, material_info, material_of, quantity

COMMON = [
    "--nozzle-diameter", "0.4", "--filament-diameter", "1.75", "--extrusion-width", "0.45",
    "--first-layer-height", "0.2",
    "--perimeter-generator", "arachne", "--thin-walls", "--fill-pattern", "gyroid", "--top-solid-layers", "5",
    "--bottom-solid-layers", "4", "--skirts", "1", "--perimeter-speed", "45", "--external-perimeter-speed", "30",
    "--infill-speed", "70", "--travel-speed", "150", "--retract-length", "0.8", "--elefant-foot-compensation", "0.15",
    "--gcode-flavor", "marlin2",
]


def filament_args(mat: dict) -> list[str]:
    """Generic filament settings for the estimate (the real print uses the printer's own profile)."""
    t, b = int(mat["nozzle_temp"]), int(mat["bed_temp"])
    return ["--filament-type", str(mat["type"]), "--filament-density", str(mat["density"]),
            "--temperature", str(t), "--first-layer-temperature", str(t), "--bed-temperature", str(b),
            "--first-layer-bed-temperature", str(b)]

# per-part overrides (fallback: DEFAULT).  Keys are STL stems.
DEFAULT = {"layer": 0.2, "perimeters": 3, "infill": "20%", "supports": False, "brim": 0}
PROFILES = {
    "sculpture_cap": {"layer": 0.2, "perimeters": 3, "infill": "15%", "supports": True, "brim": 0},
    "sculpture_plinth": {"layer": 0.2, "perimeters": 3, "infill": "20%", "supports": False, "brim": 3},
    "sculpture_lattice": {"layer": 0.16, "perimeters": 2, "infill": "100%", "supports": False, "brim": 0},
    "optical_coupon": {"layer": 0.16, "perimeters": 2, "infill": "100%", "supports": False, "brim": 0},
    "name_only_riser": {"layer": 0.2, "perimeters": 2, "infill": "10%", "supports": False, "brim": 3},
    "qr_coupon_stand": {"layer": 0.2, "perimeters": 2, "infill": "10%", "supports": False, "brim": 0},
    # brims where PrusaSlicer reports low bed adhesion (large flat part / small or tall footprints)
    "mech_deck": {"brim": 5},
    "mech_led_head": {"brim": 5},
    "mech_rod_trunnion": {"brim": 3},
    "mech_vane_shaft": {"brim": 4},
}


def slicer_exe() -> str | None:
    for name in ("prusa-slicer", "PrusaSlicer", "prusa-slicer-console"):
        exe = shutil.which(name)
        if exe:
            return exe
    return None


def slicer_version(exe: str) -> str:
    out = subprocess.run([exe, "--help"], capture_output=True, text=True).stdout
    return out.splitlines()[0].strip() if out else "unknown"


def _parse_gcode(path: Path) -> dict:
    txt = path.read_text(errors="ignore")
    tail = txt[-20000:]

    def grab(pat):
        m = re.search(pat, tail)
        return m.group(1).strip() if m else None

    layers = len(re.findall(r"^;LAYER_CHANGE", txt, flags=re.M))
    return {"filament_used_g": float(grab(r"; filament used \[g\] = ([\d.]+)") or 0.0),
            "filament_used_mm": float(grab(r"; filament used \[mm\] = ([\d.]+)") or 0.0),
            "filament_used_cm3": float(grab(r"; filament used \[cm3\] = ([\d.]+)") or 0.0),
            "estimated_time": grab(r"; estimated printing time \(normal mode\) = (.+)"),
            "layers": layers}


PLA_DEFAULT = {"type": "PLA", "density": 1.24, "nozzle_temp": 215, "bed_temp": 60}


def slice_part(exe: str, stl: Path, out_dir: Path, bed, profile: dict, supports_from_manifest: bool | None = None,
               material: dict | None = None):
    out_dir.mkdir(parents=True, exist_ok=True)
    gcode = out_dir / f"{stl.stem}.gcode"
    p = dict(DEFAULT, **profile)
    if supports_from_manifest is not None and "supports" not in profile:
        p["supports"] = supports_from_manifest
    cmd = [exe, "--export-gcode", str(stl), "--output", str(gcode), *COMMON, *filament_args(material or PLA_DEFAULT),
           "--center", f"{bed[0] / 2:.0f},{bed[1] / 2:.0f}",
           "--bed-shape", f"0x0,{bed[0]}x0,{bed[0]}x{bed[1]},0x{bed[1]}", "--max-print-height", str(bed[2]),
           "--layer-height", str(p["layer"]), "--perimeters", str(p["perimeters"]), "--fill-density", p["infill"],
           "--brim-width", str(p["brim"])]
    if p["infill"] == "100%":
        cmd += ["--fill-pattern", "rectilinear"]
    if p["supports"]:
        cmd += ["--support-material", "--support-material-auto", "--support-material-threshold", "40",
                "--support-material-style", "organic", "--support-material-buildplate-only"]
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode != 0 or not gcode.exists():
        return {"status": "FAILED", "error": (res.stderr or res.stdout)[-600:], "settings": p}
    info = _parse_gcode(gcode)
    lines = [ln.strip() for ln in (res.stdout + res.stderr).splitlines() if ln.strip()]
    warn = []
    for k, ln in enumerate(lines):          # keep the slicer's own wording, incl. the detail lines
        if "warn" in ln.lower():
            warn.append(" | ".join(lines[k:k + 6])[:400])
    info.update({"status": "SLICED", "settings": p, "gcode": str(gcode), "warnings": warn[:3]})
    return info


def slice_all(cfg: Cfg, out_root="outputs") -> dict:
    out_root = Path(out_root)
    exe = slicer_exe()
    report: dict = {"status": "NOT_SLICED", "parts": {}}
    path = out_root / "validation" / "slicing_report.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    if exe is None:
        report["instructions"] = ("No slicer found. Install PrusaSlicer >= 2.7 and run "
                                  "`python -m umbra.cli slice`, or slice outputs/stl/*.stl with docs/print_settings.md.")
        path.write_text(json.dumps(report, indent=1))
        return report
    report.update({"slicer": slicer_version(exe), "bed_mm": list(cfg.printing.bed),
                   "printer": cfg.printing.get("printer"), "scheme": cfg.printing.scheme,
                   "note": "Generic 0.4 mm nozzle Marlin profile with per-part filament (black PETG 1.27 g/cm3 "
                           "240/80 C, white PLA+ 1.24 g/cm3 215/60 C). Filament mass comes from the generated "
                           "toolpaths; times use generic machine limits and are much longer than a 500 mm/s "
                           "CoreXY will need - use the printer's slicer for times."})
    stls = sorted((out_root / "stl").glob("*.stl")) + sorted((out_root / "prototypes").glob("*.stl"))
    from .validate import manifest_parts

    recs = {r["name"]: r for r in manifest_parts(out_root)}
    qty = {k: r["quantity"] for k, r in recs.items()}
    total_g = 0.0
    for stl in stls:
        prof = dict(PROFILES.get(stl.stem, {}))
        rec = recs.get(stl.stem)
        if rec and "supports" not in prof and rec["group"] == "mechanism":
            sup = str(rec["print"].get("supports") or "none").lower()
            prof["supports"] = not sup.startswith("none")
        mat_key = material_of(cfg, stl.stem)
        info = slice_part(exe, stl, out_root / "cache" / "gcode", cfg.printing.bed, prof,
                          material=material_info(cfg, mat_key))
        info["material"] = mat_key
        info["quantity"] = quantity(cfg, stl.stem, qty.get(stl.stem, 1))
        info.pop("gcode", None)
        report["parts"][stl.stem] = info
        if info["status"] == "SLICED" and stl.parent.name == "stl":
            total_g += info["filament_used_g"] * info["quantity"]
    ok = [p for p in report["parts"].values() if p["status"] == "SLICED"]
    report["status"] = "SLICED" if len(ok) == len(report["parts"]) else "PARTIAL"
    report["production_filament_total_g"] = round(total_g, 1)
    report["tie_toolpath_check"] = tie_toolpath_check(cfg, out_root)
    allrecs = manifest_parts(out_root, include_prototypes=True)
    report["filament_budget"] = {sch: budget(cfg, report["parts"], allrecs, sch)
                                 for sch in ("functional", "black_exterior")}
    path.write_text(json.dumps(report, indent=1))
    return report


def tie_toolpath_check(cfg: Cfg, out_root="outputs", layers=(1, 4, 8, 12)) -> dict:
    """Do the generated toolpaths actually print every stencil tie?

    For several layers of the sliced lattice, measure the distance from sample
    points on each tie's centre line to the nearest extruding move.  A tie is
    printed when that distance stays below half an extrusion width.
    """
    import numpy as np

    from .cad.sculpture import qr_plan
    from .layout import compute_layout

    out_root = Path(out_root)
    gpath = out_root / "cache" / "gcode" / "sculpture_lattice.gcode"
    if not gpath.exists():
        return {"status": "NOT_RUN", "reason": "lattice G-code not found (run the slice command first)"}
    lay = compute_layout(cfg)
    plan, _ = qr_plan(cfg, lay)
    man = json.loads((out_root / "production" / "sculpture_manifest.json").read_text())["parts"]["sculpture_lattice"]
    centre = np.array(man["bbox_min"][:2]) + np.array(man["bbox_print_mm"][:2]) / 2
    chunks = re.split(r";LAYER_CHANGE", gpath.read_text(errors="ignore"))[1:]

    def segments(layer: str) -> np.ndarray:
        x = y = None
        out = []
        for ln in layer.splitlines():
            if not ln.startswith(("G1", "G0")):
                continue
            mx, my, me = re.search(r"X(-?[\d.]+)", ln), re.search(r"Y(-?[\d.]+)", ln), re.search(r"E(-?[\d.]+)", ln)
            nx, ny = (float(mx.group(1)) if mx else x), (float(my.group(1)) if my else y)
            if me and (mx or my) and x is not None and float(me.group(1)) > 0:
                out.append((x, y, nx, ny))
            x, y = nx, ny
        return np.array(out)

    m, half = lay.module, lay.n * lay.module / 2
    bed_c = np.array([float(cfg.printing.bed[0]) / 2, float(cfg.printing.bed[1]) / 2])   # slicer centres the part
    worst = {"finder": 0.0, "data": 0.0, "quiet": 0.0}
    for li in layers:
        if li >= len(chunks):
            continue
        seg = segments(chunks[li])
        a, ab = seg[:, :2], seg[:, 2:] - seg[:, :2]
        den = np.maximum((ab * ab).sum(1), 1e-12)
        for t in plan.ties:
            if t.kind == "corner":
                continue
            for f in np.linspace(0.15, 0.85, 5):
                c = t.a + (t.b - t.a) * f
                xl, yl = (c * m - half, half - t.line * m) if t.kind == "h" else (t.line * m - half, half - c * m)
                p = np.array([yl, xl]) - centre + bed_c                  # lattice -> print -> bed coordinates
                tt = np.clip(((p - a) * ab).sum(1) / den, 0, 1)
                d = float(np.linalg.norm(a + ab * tt[:, None] - p, axis=1).min())
                worst[t.cls] = max(worst[t.cls], d)
    limit = 0.5 * float(cfg.printing.extrusion_width) + 0.05
    return {"status": "PASS" if max(worst.values()) <= limit else "FAIL", "layers_checked": list(layers),
            "max_distance_tie_centre_to_toolpath_mm": {k: round(v, 3) for k, v in worst.items()},
            "limit_mm": limit, "ties_checked": sum(t.kind != "corner" for t in plan.ties)}
