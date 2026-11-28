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


def manifest_parts(out_root: Path, include_prototypes: bool = False) -> list[dict]:
    """Normalised part records from the sculpture, mechanism (and prototype) manifests."""
    from .config import REPO_ROOT

    out_root = Path(out_root)
    recs = []
    sp = out_root / "production" / "sculpture_manifest.json"
    if sp.exists():
        for name, r in json.loads(sp.read_text()).get("parts", {}).items():
            recs.append({"name": name, "stl": out_root / r["stl"], "step": out_root / r["step"],
                         "volume_mm3": r.get("volume_mm3"), "valid_brep": r.get("valid_brep"),
                         "fits_bed": r.get("fits_bed"), "quantity": int(r.get("quantity", 1)), "group": "sculpture",
                         "print": r.get("print", {}), "bbox_print_mm": r.get("bbox_print_mm")})
    mp = out_root / "stl" / "mech_manifest.json"
    if mp.exists():
        man = json.loads(mp.read_text())
        parts = man.get("parts", [])
        for r in (parts.values() if isinstance(parts, dict) else parts):
            f = r.get("files", {})
            stl = Path(f.get("stl", ""))
            stl = stl if stl.is_absolute() else (REPO_ROOT / stl)
            step = Path(f.get("step", ""))
            step = step if step.is_absolute() else (REPO_ROOT / step)
            recs.append({"name": "mech_" + r["name"], "stl": stl, "step": step, "volume_mm3": r.get("volume_mm3"),
                         "valid_brep": r.get("valid"), "fits_bed": r.get("fits_bed"),
                         "quantity": int(r.get("quantity", 1)), "group": "mechanism",
                         "print": {"orientation": r.get("print_orientation"), "supports": r.get("supports"),
                                   "notes": r.get("notes")}, "bbox_print_mm": r.get("bbox_print_mm")})
    pp = out_root / "prototypes" / "prototypes_manifest.json"
    if include_prototypes and pp.exists():
        for name, r in json.loads(pp.read_text()).get("parts", {}).items():
            recs.append({"name": name, "stl": out_root / "prototypes" / f"{name}.stl",
                         "step": out_root / "prototypes" / f"{name}.step", "volume_mm3": r.get("volume_mm3"),
                         "valid_brep": r.get("valid"), "fits_bed": True, "quantity": 1, "group": "prototype",
                         "print": {}, "bbox_print_mm": r.get("bbox_mm")})
    return recs


def self_intersections(stl_path: Path) -> int | None:
    """Number of self-intersecting faces (MeshLab), or None if pymeshlab is unavailable.

    A mesh can be watertight and consistently wound and still self-intersect (two
    interpenetrating shells); the unit tests include that positive control.
    """
    try:
        import pymeshlab
    except Exception:
        return None
    ms = pymeshlab.MeshSet()
    ms.load_new_mesh(str(stl_path))
    ms.compute_selection_by_self_intersections_per_face()
    return int(ms.current_mesh().selected_face_number())


def mesh_checks(out_root: Path) -> dict:
    """Integrity of every exported STL (+ BREP volume agreement)."""
    import trimesh

    res = {}
    for rec in manifest_parts(out_root, include_prototypes=True):
        if not rec["stl"].exists():
            res[rec["name"]] = {"file": str(rec["stl"]), "missing": True, "watertight": False,
                                "winding_consistent": False, "bodies": 0, "degenerate_faces": 0}
            continue
        m = trimesh.load(rec["stl"], force="mesh")
        vol_ref = rec["volume_mm3"]
        res[rec["name"]] = {
            "file": str(rec["stl"].name), "group": rec["group"], "triangles": int(len(m.faces)),
            "watertight": bool(m.is_watertight), "winding_consistent": bool(m.is_winding_consistent),
            "bodies": int(m.body_count), "volume_mm3": round(float(m.volume), 1),
            "volume_vs_brep_rel_err": (abs(float(m.volume) - vol_ref) / vol_ref) if vol_ref else None,
            # tessellation accuracy: mean normal distance of the facets from the exact surface
            "mean_surface_deviation_um": (1000.0 * abs(float(m.volume) - vol_ref) / float(m.area)) if vol_ref else None,
            "bbox_mm": [round(float(x), 2) for x in m.extents],
            "degenerate_faces": int((m.area_faces < 1e-10).sum()),
            "self_intersecting_faces": self_intersections(rec["stl"]),
            "valid_brep": rec["valid_brep"], "fits_bed": rec["fits_bed"],
        }
    return res


def step_roundtrip(out_root: Path) -> dict:
    """Re-import every exported STEP file: valid solid(s), volume equal to the manifest value."""
    import cadquery as cq

    res = {}
    for rec in manifest_parts(out_root, include_prototypes=True):
        if not rec["step"].exists() or not rec["volume_mm3"]:
            continue
        shp = cq.importers.importStep(str(rec["step"])).val()
        err = abs(shp.Volume() - rec["volume_mm3"])
        # manifests store volumes rounded to 0.1 mm^3: allow that quantisation on tiny parts
        res[rec["name"]] = {"volume_rel_err": err / rec["volume_mm3"], "volume_abs_err_mm3": round(err, 4),
                            "within_tolerance": bool(err <= max(1e-4 * rec["volume_mm3"], 0.06)),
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
    res["fixed_part_shadows"] = VO.fixed_part_shadows(cfg, scene)
    res["meshes"] = mesh_checks(out_root)
    res["step_roundtrip"] = step_roundtrip(out_root)
    res["runtime_s"] = round(time.time() - t0, 1)
    return res
