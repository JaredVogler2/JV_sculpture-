"""Top-level validation: optics on exported files, mesh/BREP integrity, report."""
from __future__ import annotations

import copy
import json
import time
from pathlib import Path

import numpy as np

from .build import build_sculpture, export_sculpture, git_revision, load_exported_meshes
from .config import Cfg
from .decode import available
from .scene import build_scene


def lattice_variants(cfg: Cfg, built: dict, exported_mesh, offsets=(-0.10, -0.05, 0.05, 0.10)) -> dict:
    """Lattice meshes with uniformly grown (+) / shrunk (-) material (print feature offset)."""
    from .cad.sculpture import build_lattice, tessellate

    out = {0.0: exported_mesh}
    for off in offsets:
        c2 = copy.deepcopy(cfg)
        c2.qr.hole_comp = float(cfg.qr.hole_comp) - off
        out[round(off, 3)] = tessellate(build_lattice(c2, built["layout"], built["plan"]))
    return out


def mesh_checks(out_root: Path) -> dict:
    """Integrity of every exported STL (+ BREP volume agreement where a manifest exists)."""
    import trimesh

    res = {}
    for man_name in ("sculpture_manifest.json", "mechanism_manifest.json"):
        mp = out_root / "production" / man_name
        if not mp.exists():
            continue
        man = json.loads(mp.read_text())
        for name, rec in man.get("parts", {}).items():
            stl = out_root / rec["stl"] if "stl" in rec else None
            if stl is None or not stl.exists():
                continue
            m = trimesh.load(stl, force="mesh")
            vol_ref = rec.get("volume_mm3")
            res[name] = {
                "file": rec["stl"], "triangles": int(len(m.faces)),
                "watertight": bool(m.is_watertight), "winding_consistent": bool(m.is_winding_consistent),
                "bodies": int(m.body_count), "volume_mm3": round(float(m.volume), 1),
                "volume_vs_brep_rel_err": (abs(float(m.volume) - vol_ref) / vol_ref) if vol_ref else None,
                "bbox_mm": [round(float(x), 2) for x in m.extents],
                "degenerate_faces": int((m.area_faces < 1e-10).sum()),
                "valid_brep": rec.get("valid_brep"), "fits_bed": rec.get("fits_bed"),
            }
    return res


def step_roundtrip(out_root: Path, names=("sculpture_plinth", "sculpture_lattice", "sculpture_cap")) -> dict:
    import cadquery as cq

    man = json.loads((out_root / "production" / "sculpture_manifest.json").read_text())
    res = {}
    for name in names:
        rec = man["parts"][name]
        shp = cq.importers.importStep(str(out_root / rec["step"])).val()
        res[name] = {"volume_rel_err": abs(shp.Volume() - rec["volume_mm3"]) / rec["volume_mm3"],
                     "valid": bool(shp.isValid()), "solids": len(shp.Solids())}
    return res


def run_optics(cfg: Cfg, out_root: str | Path = "outputs", n_random: int = 40, rebuild: bool = True,
               use_mechanism: bool = True, verbose: bool = True) -> dict:
    from . import validate_optics as VO

    out_root = Path(out_root)
    t0 = time.time()
    built = build_sculpture(cfg, verbose=verbose)
    if rebuild or not (out_root / "production" / "sculpture_manifest.json").exists():
        export_sculpture(cfg, out_root, built)
    meshes = load_exported_meshes(out_root)
    body = {k: (v[0], v[1]) for k, v in meshes.items()}
    scene = build_scene(cfg, built["layout"], body, use_mechanism=use_mechanism)
    if verbose:
        print(f"[validate] scene fixed geometry: {scene.fixed_source}")
    proj = out_root / "projections"
    res = {"meta": {"config_hash": cfg._meta.hash, "code_revision": git_revision(), "decoders": available(),
                    "fixed_scene": scene.fixed_source}}
    res["nominal"] = VO.nominal(cfg, scene, built["words"], built["plan"].matrix, proj / "nominal")
    if verbose:
        print(f"[validate] nominal done {time.time() - t0:.0f}s")
    variants = lattice_variants(cfg, built, body["sculpture_lattice"])
    res["qr_perturbations"] = VO.perturbation_suite(cfg, scene, variants, proj / "qr_stress", n_random=n_random)
    if verbose:
        print(f"[validate] QR suite done {time.time() - t0:.0f}s")
    res["text_sensitivity"] = VO.text_sensitivity(cfg, scene, built["words"])
    res["meshes"] = mesh_checks(out_root)
    res["step_roundtrip"] = step_roundtrip(out_root)
    res["runtime_s"] = round(time.time() - t0, 1)
    return res
