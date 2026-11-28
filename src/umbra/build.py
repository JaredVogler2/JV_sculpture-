"""Build + export pipeline for the optical sculpture parts.

Exports every part in its PRINT orientation (STEP = exact BREP, STL = mesh for
slicing) together with the rigid transform back to the body frame, so the
validator can re-assemble the *exported files* and re-render their shadows.
"""
from __future__ import annotations

import hashlib
import json
import subprocess
import time
from pathlib import Path

import cadquery as cq
import numpy as np

from .config import REPO_ROOT, Cfg
from .cover import select_cells
from .layout import Layout, compute_layout
from .cad import sculpture as sc


def git_revision() -> str:
    try:
        return subprocess.check_output(["git", "rev-parse", "--short", "HEAD"], cwd=REPO_ROOT,
                                       stderr=subprocess.DEVNULL).decode().strip()
    except Exception:  # pragma: no cover
        return "unknown"


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def mount_from_cfg(cfg: Cfg) -> dict | None:
    """Turntable interface published by the mechanism config (`mechanism.mount`).

    Two loose dia 4 x 8 dowel pins (4 mm in the platter, 4 mm through the sculpture
    floor) fix the yaw; two M3 screws from inside the plinth go through floor and
    platter into nuts trapped under the platter.
    """
    mech = cfg.get("mechanism", {})
    m = mech.get("mount") if isinstance(mech, dict) else None
    if not m or "pin_positions" not in m:
        return None
    return {
        "pin_positions": [tuple(map(float, p)) for p in m["pin_positions"]],
        "pin_socket_diameter": float(m.get("pin_socket_diameter", float(m.get("pin_diameter", 4.0)) + 0.2)),
        "pin_socket_depth": float(cfg.sculpture.floor) + 0.1,             # through the floor
        "screw_positions": [tuple(map(float, p)) for p in m.get("screw_positions", [])],
        "screw_clearance": float(m.get("screw_clearance", 3.4)),
        "head_diameter": float(m.get("head_diameter", 6.5)),
        "head_recess": float(m.get("head_recess", 0.0)),
        "axis_pocket_diameter": float(m.get("axis_pocket_diameter", 0.0)),
        "axis_pocket_depth": float(m.get("axis_pocket_depth", 0.0)),
    }


def build_sculpture(cfg: Cfg, verbose: bool = False) -> dict:
    """Build all optical parts in the body frame.  Returns shapes + provenance."""
    t0 = time.time()
    lay = compute_layout(cfg)
    words = sc.word_layouts(cfg, lay)
    cells = sc.build_cells(cfg, lay, words)
    if cfg.sculpture.cell_mode == "hull":
        selected, cover = cells, {"selected": [c.name for c in cells], "mode": "hull"}
    else:
        selected, cover = select_cells(cells, [sc.tessellate(c.solid) for c in cells], words, lay,
                                       px=float(cfg.solver.screen_px))
    plan, qr_info = sc.qr_plan(cfg, lay)
    parts = {
        "sculpture_cap": sc.build_cap_full(cfg, lay, selected).val(),
        "sculpture_plinth": sc.build_plinth(cfg, lay, mount_from_cfg(cfg)).val(),
        "sculpture_lattice": sc.build_lattice(cfg, lay, plan),
    }
    if verbose:
        print(f"[build] sculpture parts built in {time.time() - t0:.1f}s; cells: {cover['selected']}")
    return {"layout": lay, "words": words, "cells": cells, "selected": selected, "cover": cover,
            "plan": plan, "qr_info": qr_info, "parts": parts}


def print_transform(name: str, lay: Layout) -> np.ndarray:
    """4x4 rigid transform body frame -> print orientation (bed = z 0)."""
    T = np.eye(4)
    if name == "sculpture_cap":            # slab underside on the bed
        T[2, 3] = -lay.z_slab
    elif name == "sculpture_lattice":      # source-facing face (smallest openings) on the bed
        eh, th = lay.qr_axes()
        T[0, :3] = [0.0, 0.0, 1.0]         # proper rotation: (z, t, e) is right-handed
        T[1, :3] = [th[0], th[1], 0.0]
        T[2, :3] = [eh[0], eh[1], 0.0]
        T[0, 3] = -0.5 * (lay.z_wb + lay.z_wt)
        T[2, 3] = -(lay.e_f - lay.d_L)
        assert abs(np.linalg.det(T[:3, :3]) - 1.0) < 1e-9
    return T                               # plinth: floor already on z = 0


def transformed(shape: cq.Shape, T: np.ndarray) -> cq.Shape:
    from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
    from OCP.gp import gp_Trsf

    trsf = gp_Trsf()
    trsf.SetValues(*[float(T[i, j]) for i in range(3) for j in range(4)])
    return cq.Shape.cast(BRepBuilderAPI_Transform(shape.wrapped, trsf, True).Shape())


PRINT_NOTES = {
    "sculpture_cap": dict(orientation="lid slab flat on the bed, letters up", supports="tree/organic supports "
                          "under letter overhangs only (bars of E, bowls of R/G/D, arms of J); none on the bed side",
                          perimeters=3, infill="15 % gyroid", layer=0.2, brim="none"),
    "sculpture_plinth": dict(orientation="floor on the bed, walls vertical", supports="none (no bridges: the "
                             "entrance aperture is open to the top and closed by the lid)", perimeters=3, infill="20 %",
                             layer=0.2, brim="optional 3 mm"),
    "sculpture_lattice": dict(orientation="flat, source-facing face on the bed (openings widen upwards)",
                              supports="none", perimeters="2 + thin-wall (Arachne) for 0.45 mm ties",
                              infill="100 %", layer=0.16, brim="none; elephant-foot compensation 0.15-0.2 mm"),
}


def export_sculpture(cfg: Cfg, out_root: str | Path = "outputs", built: dict | None = None,
                     stl_tol: float = 0.01) -> dict:
    """Write STEP + STL for each sculpture part and return/write the manifest."""
    out_root = Path(out_root)
    built = built or build_sculpture(cfg)
    lay: Layout = built["layout"]
    (out_root / "step").mkdir(parents=True, exist_ok=True)
    (out_root / "stl").mkdir(parents=True, exist_ok=True)
    manifest = {"units": "mm", "config_hash": cfg._meta.hash, "code_revision": git_revision(),
                "generated": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()), "parts": {}}
    from .materials import material_info, material_of

    for name, shape in built["parts"].items():
        density = float(material_info(cfg, material_of(cfg, name))["density"])
        T = print_transform(name, lay)
        pshape = transformed(shape, T)
        bb = pshape.BoundingBox()
        step = out_root / "step" / f"{name}.step"
        stl = out_root / "stl" / f"{name}.stl"
        cq.exporters.export(cq.Workplane(obj=pshape), str(step))
        cq.exporters.export(cq.Workplane(obj=pshape), str(stl), tolerance=stl_tol, angularTolerance=0.1)
        manifest["parts"][name] = {
            "step": str(step.relative_to(out_root)), "stl": str(stl.relative_to(out_root)),
            "kind": "BREP (exact, planar-faced) + mesh",
            "bbox_print_mm": [round(bb.xlen, 3), round(bb.ylen, 3), round(bb.zlen, 3)],
            "bbox_min": [round(bb.xmin, 3), round(bb.ymin, 3), round(bb.zmin, 3)],
            "volume_mm3": round(shape.Volume(), 1),
            "mass_solid_g": round(shape.Volume() * density * 1e-3, 1),
            "valid_brep": bool(shape.isValid()), "solids": len(shape.Solids()),
            "body_to_print": [[round(float(x), 9) for x in row] for row in T],
            "sha256_step": sha256(step), "sha256_stl": sha256(stl),
            "quantity": 1, "material": material_info(cfg, material_of(cfg, name))["name"], "print": PRINT_NOTES[name],
            "fits_bed": bool(bb.xlen <= cfg.printing.bed[0] and bb.ylen <= cfg.printing.bed[1]
                             and bb.zlen <= cfg.printing.bed[2]),
        }
    manifest["cover"] = built["cover"]
    manifest["qr"] = {"ecc": built["qr_info"]["best"]["ecc"], "mask": built["qr_info"]["best"]["mask"],
                      "version": int(cfg.qr.version), "payload": cfg.qr.payload, **built["plan"].stats}
    lay_d = {k: (round(v, 4) if isinstance(v, float) else v) for k, v in vars(lay).items()
             if isinstance(v, (int, float, dict, tuple, str)) and k not in ("notes",)}
    manifest["layout"] = lay_d
    manifest["layout_notes"] = lay.notes
    path = out_root / "production" / "sculpture_manifest.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(manifest, indent=1, default=str))
    return manifest


def load_exported_meshes(out_root: str | Path = "outputs", names=None) -> dict:
    """Read the exported STLs back and return body-frame (vertices, faces) per part."""
    import trimesh

    out_root = Path(out_root)
    man = json.loads((out_root / "production" / "sculpture_manifest.json").read_text())
    meshes = {}
    for name, rec in man["parts"].items():
        if names and name not in names:
            continue
        m = trimesh.load(out_root / rec["stl"], force="mesh")
        Tinv = np.linalg.inv(np.array(rec["body_to_print"]))
        v = np.asarray(m.vertices) @ Tinv[:3, :3].T + Tinv[:3, 3]
        meshes[name] = (v, np.asarray(m.faces), m)
    return meshes
