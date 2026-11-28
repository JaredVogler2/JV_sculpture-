"""Mechanism assembly: part collection, fixed-frame placement, export, checks.

API used by the optics / validation workstream:

* ``build_parts(cfg)``            -> {name: {shape (print orientation), quantity, material, ...}}
* ``fixed_frame_shapes(cfg, cam)``-> {name: Workplane in the fixed optical frame at that cam angle}
* ``export_all(cfg, outdir)``     -> STEP + STL (prefix ``mech_``) and a JSON manifest
* ``interference_report(cfg)``    -> pairwise boolean interference volumes at sampled cam angles
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

import numpy as np

from ..mechanism import CamGeometry, levels, motion_program
from . import Part, apply_ops, cyl, hexagon, ring, to_print
from . import base as B
from . import calibration as C
from . import cam as CAM
from . import lighting as LI
from . import shutter as SH
from . import turntable as TT

_CACHE: dict = {}
APERTURES = (2.0, 2.6, 3.0, 3.6)   # optics decode window 2.3-3.4 mm; 3.0 is nominal


def _key(cfg) -> str:
    return str(cfg.get("_meta", {}).get("hash", id(cfg)))


def all_parts(cfg) -> dict[str, Part]:
    """Every printed part of the mechanism (cached per config hash)."""
    k = _key(cfg)
    if k in _CACHE:
        return _CACHE[k]
    cam_body = CAM.cam_disc(cfg)

    def cam_place(shape, cam_deg, cfg=cfg):
        rot, tr = CAM.cam_placement(cfg, cam_deg)
        return shape.rotate((0, 0, 0), (0, 0, 1), rot).translate(tr)

    parts = [
        B.base_shell(cfg), B.mid_plate(cfg), B.deck(cfg),
        Part("cam", cam_body, [], cam_place, print_orientation="bottom (shutter-groove) face on the bed",
             supports="none; 22 mm bridge over the bearing pocket, 6.3 mm bridges over the bottom groove",
             notes="5 perimeters, 25 % infill; m1.5 z80 gear rim, both grooves captured", infill=0.5),
        TT.turntable(cfg), TT.rack_slider(cfg), TT.spacer(cfg, "a"), TT.spacer(cfg, "b"), TT.magnet_cap(cfg),
        B.idler_gear(cfg), B.crank_shaft(cfg), B.crank_knob(cfg),
        SH.shutter_follower(cfg), SH.vane_shaft(cfg), SH.vane(cfg), SH.rod_trunnion(cfg),
        LI.rail_a(cfg), LI.rail_b(cfg), LI.mast_sled(cfg), LI.mast_column(cfg), LI.led_carriage(cfg),
        LI.led_head(cfg), LI.snoot(cfg), *[LI.aperture_plate(cfg, d) for d in APERTURES], LI.screen_foot(cfg),
        *C.all_coupons(cfg),
    ]
    _CACHE[k] = {p.name: p for p in parts}
    return _CACHE[k]


def build_parts(cfg) -> dict:
    """{name: dict(shape=print-oriented Workplane, quantity, material, print_orientation, supports, notes)}."""
    out = {}
    for name, p in all_parts(cfg).items():
        out[name] = {"shape": to_print(p), "quantity": p.quantity, "material": p.material,
                     "print_orientation": p.print_orientation, "supports": p.supports, "notes": p.notes,
                     "infill": p.infill}
    return out


def hardware_shapes(cfg, cam_deg: float = 0.0) -> dict:
    """Envelopes of bought hardware (bearings, bolt, magnets, roller, rod, heat sink)."""
    mech = cfg.mechanism
    tt, mg = mech.turntable, mech.magnet
    L = levels(cfg)
    prog = motion_program(cfg)
    yaw = float(prog.output_yaw_deg(cam_deg))
    brg = lambda z0: ring(0.5 * tt.bearing_od, 0.5 * tt.bearing_id, z0, z0 + tt.bearing_w)
    hw = {"hw_bearing_upper": brg(L["ubrg_bot"]), "hw_bearing_lower": brg(L["lbrg_bot"]),
          "hw_bearing_cam": brg(L["cbrg_bot"])}
    bolt = cyl(3.95, L["bolt_end"], L["ubrg_top"]).union(hexagon(13.0, L["ubrg_top"], L["ubrg_top"] + tt.bolt_head_h))
    hw["hw_m8_bolt"] = bolt
    hw["hw_m8_nut"] = hexagon(13.0, L["floor_bot"], L["floor_bot"] + 6.5).cut(cyl(3.95, L["floor_bot"] - 1, L["floor_bot"] + 7))
    az = np.radians(float(mg.body_azimuth_deg))
    zpm = L["platter_bot"] + mg.platter_skin
    pm = cyl(0.5 * mg.diameter, zpm, zpm + mg.thickness, mg.radius * np.cos(az), mg.radius * np.sin(az))
    hw["hw_magnet_platter"] = pm.rotate((0, 0, 0), (0, 0, 1), yaw)
    zdm = L["deck_top"] - mg.deck_cover
    for state in ("jared", "qr", "vogler"):
        a = az + np.radians(float(cfg.states[state]) + float((mg.get("angle_comp_deg", {}) or {}).get(state, 0.0)))
        hw[f"hw_magnet_deck_{state}"] = cyl(0.5 * mg.diameter, zdm - mg.thickness, zdm,
                                            mg.radius * np.cos(a), mg.radius * np.sin(a))
    geo = CamGeometry(cfg)
    u, _ = TT.follower_frame(cfg)
    s = float(geo.follower_s(cam_deg))
    hw["hw_follower_roller"] = cyl(0.5 * mech.cam.roller_d, L["cam_top"] - 5.2, L["cam_top"] - 0.2, s * u[0], s * u[1])
    dx = SH.shutter_state(cfg, cam_deg)["rod_dx"]
    hw["hw_push_rod"] = SH.push_rod(cfg).translate((dx, 0, 0))
    hw["hw_heatsink"] = LI.heatsink_plate(cfg)
    return hw


def fixed_frame_shapes(cfg, cam_deg: float = 0.0, hardware: bool = True, coupons: bool = False,
                       spare_apertures: bool = False) -> dict:
    """Every part positioned in the fixed optical frame at a cam angle.

    The turntable is at the corresponding yaw, the shutter vane open / closed
    accordingly.  Hardware envelopes are prefixed ``hw_``.
    """
    out = {}
    nominal_ap = "aperture_plate_" + f"{cfg.mechanism.lighting.emitter_d:.1f}".replace(".", "p")
    for name, p in all_parts(cfg).items():
        if name.startswith("coupon_") and not coupons:
            continue
        if name.startswith("aperture_plate_") and name != nominal_ap and not spare_apertures:
            continue
        if name in ("magnet_cap", "rod_trunnion", "screen_foot"):
            continue                                    # multi-instance / loose parts handled below
        out[name] = p.place(p.body, cam_deg) if p.place else p.body
    foot = all_parts(cfg)["screen_foot"].body
    # feet under the ends of an A4-landscape card, outside the QR window (+/-63 mm on the screen)
    out["screen_foot_a"], out["screen_foot_b"] = foot.translate((0, -125, 0)), foot.translate((0, 125, 0))
    if hardware:
        out.update(hardware_shapes(cfg, cam_deg))
    return out


def check_part(cfg, name: str, tol: float = 0.02) -> dict:
    """Validity / bed-fit / volume record of one part in its print orientation."""
    p = all_parts(cfg)[name]
    shp = to_print(p)
    v = shp.val()
    bb = v.BoundingBox()
    bed = cfg.printing.bed
    dims = [bb.xlen, bb.ylen, bb.zlen]
    fits = (min(dims[0], dims[1]) <= min(bed[0], bed[1]) + 1e-6 and max(dims[0], dims[1]) <= max(bed[0], bed[1]) + 1e-6
            and dims[2] <= bed[2] + 1e-6)
    vol = float(v.Volume())
    return {"name": name, "valid": bool(v.isValid()), "solids": len(shp.solids().vals()),
            "bbox_print_mm": [round(d, 2) for d in dims], "fits_bed": bool(fits), "volume_mm3": round(vol, 1),
            "mass_g_est": round(vol * 1e-3 * float(cfg.printing.density) * p.infill, 1),
            "solid_fraction_assumed": p.infill, "quantity": p.quantity,
            "print_orientation": p.print_orientation, "supports": p.supports, "notes": p.notes}


def _sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()[:16]


def export_all(cfg, outdir="outputs", step_roundtrip: bool = False, assembly: bool = True) -> dict:
    """Write STEP + STL for every printed part and a manifest; returns the manifest."""
    import cadquery as cq
    import trimesh

    outdir = Path(outdir)
    d_step, d_stl = outdir / "step", outdir / "stl"
    d_step.mkdir(parents=True, exist_ok=True)
    d_stl.mkdir(parents=True, exist_ok=True)
    manifest = {"config_hash": _key(cfg), "units": "mm", "density_g_cm3": float(cfg.printing.density),
                "mass_note": "mass = volume x density x assumed solid fraction (perimeters + infill)", "parts": []}
    for name in all_parts(cfg):
        rec = check_part(cfg, name)
        shp = to_print(all_parts(cfg)[name])
        f_step, f_stl = d_step / f"mech_{name}.step", d_stl / f"mech_{name}.stl"
        cq.exporters.export(shp, str(f_step))
        cq.exporters.export(shp, str(f_stl), tolerance=0.02, angularTolerance=0.15)
        mesh = trimesh.load(str(f_stl))
        rec.update(files={"step": str(f_step), "stl": str(f_stl)},
                   checksum={"step": _sha(f_step), "stl": _sha(f_stl)},
                   stl_watertight=bool(mesh.is_watertight), stl_winding_consistent=bool(mesh.is_winding_consistent),
                   stl_triangles=int(len(mesh.faces)), stl_volume_mm3=round(float(mesh.volume), 1),
                   stl_bodies=int(mesh.body_count))
        if step_roundtrip:
            back = cq.importers.importStep(str(f_step))
            rec["step_roundtrip_volume_mm3"] = round(float(back.val().Volume()), 1)
        manifest["parts"].append(rec)
    if assembly:
        asm = cq.Assembly(name="umbra_mechanism")
        for name, shp in fixed_frame_shapes(cfg, 0.0).items():
            asm.add(shp, name=name)
        f_asm = d_step / "mech_assembly.step"
        (asm.export if hasattr(asm, "export") else asm.save)(str(f_asm))
        manifest["assembly_step"] = {"file": str(f_asm), "checksum": _sha(f_asm), "cam_deg": 0.0}
    ok = lambda r: r["valid"] and r["solids"] == 1 and r["fits_bed"] and r["stl_watertight"]
    manifest["all_parts_ok"] = bool(all(ok(r) for r in manifest["parts"]))
    manifest["total_printed_mass_g_est"] = round(sum(r["mass_g_est"] * r["quantity"] for r in manifest["parts"]), 1)
    (d_stl / "mech_manifest.json").write_text(json.dumps(manifest, indent=1))
    return manifest


# pairs that must never interpenetrate (moving pairs are checked at every sampled cam angle)
MOVING_PAIRS = [("turntable", "rack_slider"), ("turntable", "deck"), ("turntable", "mid_plate"),
                ("turntable", "cam"), ("rack_slider", "mid_plate"), ("rack_slider", "deck"),
                ("rack_slider", "cam"), ("cam", "base_shell"), ("cam", "mid_plate"), ("cam", "idler_gear"),
                ("idler_gear", "crank_shaft"), ("idler_gear", "base_shell"), ("crank_shaft", "base_shell"),
                ("crank_shaft", "mid_plate"), ("crank_shaft", "deck"), ("crank_knob", "deck"),
                ("shutter_follower", "base_shell"), ("shutter_follower", "cam"), ("shutter_vane", "snoot"),
                ("shutter_vane", "mast_sled"), ("vane_shaft", "mast_sled"), ("vane_shaft", "rail_b"),
                ("hw_follower_roller", "cam"), ("hw_follower_roller", "mid_plate"), ("hw_push_rod", "base_shell"),
                ("hw_push_rod", "rail_a"), ("hw_push_rod", "mast_sled"), ("hw_magnet_platter", "deck"),
                ("crank_knob", "turntable"), ("shutter_vane", "led_head")]
STATIC_PAIRS = [("deck", "base_shell"), ("mid_plate", "base_shell"), ("deck", "mid_plate"),
                ("rail_a", "base_shell"), ("rail_a", "rail_b"), ("mast_sled", "rail_b"),
                ("mast_column", "mast_sled"), ("led_carriage", "mast_column"), ("led_head", "led_carriage"),
                ("snoot", "led_head"), ("snoot", "hw_heatsink"), ("led_head", "hw_heatsink"),
                ("spacer_a", "turntable"), ("spacer_b", "cam"), ("hw_m8_bolt", "base_shell"),
                ("hw_m8_bolt", "turntable"), ("hw_bearing_cam", "base_shell")]


def _overlap(a, b) -> float:
    ba, bb = a.val().BoundingBox(), b.val().BoundingBox()
    if (ba.xmax < bb.xmin or bb.xmax < ba.xmin or ba.ymax < bb.ymin or bb.ymax < ba.ymin
            or ba.zmax < bb.zmin or bb.zmax < ba.zmin):
        return 0.0
    inter = a.intersect(b)
    return float(sum(s.Volume() for s in inter.solids().vals())) if inter.solids().vals() else 0.0


def interference_report(cfg, cam_degs=(0.0, 20.0, 50.0, 75.0, 100.0, 149.0, 200.0, 248.0, 300.0),
                        threshold: float = 0.5) -> dict:
    """Boolean interference volumes [mm^3] between neighbouring parts."""
    rows, worst = [], 0.0
    for i, cam in enumerate(cam_degs):
        shapes = fixed_frame_shapes(cfg, cam)
        pairs = MOVING_PAIRS + (STATIC_PAIRS if i == 0 else [])
        for a, b in pairs:
            vol = _overlap(shapes[a], shapes[b])
            worst = max(worst, vol)
            if vol > threshold:
                rows.append({"cam_deg": cam, "a": a, "b": b, "volume_mm3": round(vol, 3)})
    return {"cam_degs": list(cam_degs), "pairs_checked": len(MOVING_PAIRS) * len(cam_degs) + len(STATIC_PAIRS),
            "threshold_mm3": threshold, "worst_mm3": round(worst, 3), "interferences": rows,
            "pass": len(rows) == 0}
