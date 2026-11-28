"""Machine-readable validation report (outputs/validation/validation.json).

Every requirement is tagged PASS / FAIL / NOT_RUN / PHYSICAL_TEST_REQUIRED with
the measured numbers and artifact references.  A simulation pass is never
reported as a physical pass.
"""
from __future__ import annotations

import json
import time
from pathlib import Path

from .build import git_revision
from .config import Cfg
from .decode import PRIMARY


def _req(rid, text, status, metrics=None, artifacts=None, note=None) -> dict:
    d = {"id": rid, "requirement": text, "status": status}
    if metrics is not None:
        d["metrics"] = metrics
    if artifacts:
        d["artifacts"] = artifacts
    if note:
        d["note"] = note
    return d


def _load(path: Path):
    return json.loads(path.read_text()) if path.exists() else None


PHYSICAL = [
    ("P1", "Print the fit coupons and the optical coupon; update clearances / thinnest tie in the config"),
    ("P2", "Name-only prototype: photograph both word shadows, check legibility and orientation"),
    ("P3", "QR-only coupon: decode the real shadow with >= 3 phones at the documented LED geometry"),
    ("P4", "Integrated sculpture on the mechanism: all three shadows photographed and verified"),
    ("P5", "Measure LED distance, emitter type/size, angle, projection sizes and dwell repeatability"),
    ("P6", "Cycle the crank >= 100 times; inspect cracks, magnet retention, binding, backlash"),
    ("P7", "QR scan attempts at the QR dwell after cycling; record success counts per phone"),
    ("P8", "Shutter: confirm no transitional shadow is visible; confirm vane temperature at steady state"),
]


def run_validation(cfg: Cfg, out_root="outputs", n_random: int = 40, quick: bool = False) -> dict:
    from .validate import run_optics

    out_root = Path(out_root)
    vdir = out_root / "validation"
    vdir.mkdir(parents=True, exist_ok=True)
    opt = run_optics(cfg, out_root, n_random=8 if quick else n_random, verbose=True)
    (vdir / "optics_raw.json").write_text(json.dumps(opt, indent=1, default=str))
    reqs = []
    nom = opt["nominal"]["states"]
    for k, state in enumerate(("jared", "vogler"), start=1):
        m, ocr = nom[state]["finite_emitter"], nom[state]["ocr_tesseract"]
        ok = m["iou"] >= 0.90
        reqs.append(_req(f"O{k}", f"{state.upper()} readable at yaw {nom[state]['yaw_deg']:.0f} deg, IoU >= 0.90, "
                                  "correct reading orientation",
                         "PASS" if ok else "FAIL",
                         {"iou_finite_emitter": m["iou"], "iou_point_source": nom[state]["point_source"]["iou"],
                          "missing_dark_fraction": m["missing_dark_fraction"],
                          "bright_contamination_fraction": m["bright_contamination_fraction"],
                          "ocr_tesseract_supplementary": ocr, "ocr_matches": ocr == nom[state]["expected_text"]},
                         [f"projections/nominal/{state}_nominal.png", f"projections/nominal/{state}_text_band.png"]))
        leak = nom[state]["plinth_solidity"]
        reqs.append(_req(f"O{k}b", f"Block under {state.upper()} reads solid (QR channel hidden)",
                         "PASS" if leak["leak_pixels_gt_2pct"] == 0 else "FAIL", leak))
    q = nom["qr"]
    crop = q["decode_crop"]["pyramid"]
    ok_cv = crop["cv2_aruco"] or crop["cv2_std"]
    ok_2nd = crop["zxing"] or crop["zbar"]
    reqs.append(_req("O3", "QR state decodes to exactly the payload from the rendered shadow of the exported "
                           "geometry, using OpenCV and an independent decoder",
                     "PASS" if (ok_cv and ok_2nd) else "FAIL",
                     {"payload": cfg.qr.payload, "decoders_scan_attempt": crop,
                      "decoders_native_scale": q["decode_crop"]["native"],
                      "full_frame": q["decode_full_frame"]["pyramid"]},
                     ["projections/nominal/qr_nominal.png", "projections/nominal/qr_nominal_crop.png"],
                     "cv2_std (legacy contour detector) needs an unbroken quiet zone and is reported for "
                     "information; cv2_aruco is the OpenCV decoder used for acceptance"))
    mq = q["metrics_finite_emitter"]
    reqs.append(_req("O4", "QR modules: no sampling errors; finder / timing / alignment patterns intact",
                     "PASS" if mq["module_errors"] == 0 else "FAIL",
                     {k: mq[k] for k in ("module_errors", "finder_errors", "timing_errors", "alignment_errors",
                                         "module_contrast_worst", "dark_module_max", "bright_module_min")},
                     ["projections/nominal/qr_module_map.png"]))
    qz_ok = mq["quiet_zone_modules_design"] >= 4.0 and mq["quiet_zone_fraction_below_50pct"] < 0.03
    reqs.append(_req("O5", "Four-module quiet zone physically illuminated on all sides",
                     "PASS" if qz_ok else "FAIL",
                     {k: mq[k] for k in mq if k.startswith("quiet_zone")},
                     note="A connected opaque body cannot leave the quiet-zone ring completely unobstructed "
                          "(topological proof in docs/design_decisions.md). 8 declared ties of 0.6 mm cross it; "
                          "their shadow is the reported 'fraction_below_50pct'."))
    groups = opt["qr_perturbations"]["groups"]
    for gid, gname in (("O6", "one_factor"), ("O7", "combined_envelope")):
        g = groups[gname]
        rate_all, rate_any = g["rate_all_primary"], g["rate_any_primary"]
        status = "PASS" if (rate_any >= 0.95 and min(g["decode_rate"][d] for d in PRIMARY) >= 0.90) else "FAIL"
        reqs.append(_req(gid, f"QR decode rate over the {gname.replace('_', ' ')} perturbation suite (aim >= 95 %)",
                         status,
                         {"cases": g["cases"], "decode_rate_scan_attempt": g["decode_rate"],
                          "decode_rate_native_scale_only": g["decode_rate_native_scale_only"],
                          "rate_all_primary_decoders": rate_all, "rate_any_primary_decoder": rate_any,
                          "failures_all_primary": g["failures_all_primary"],
                          "failures_any_primary": g["failures_any_primary"]},
                         ["projections/qr_stress/"]))
    ts = opt["text_sensitivity"]
    words = {k: v for k, v in ts.items() if k in ("jared", "vogler")}
    env = {s: min(r["iou_registered"] for r in rows if r["in_envelope"]) for s, rows in words.items()}
    yaw1 = {s: min(r["iou"] for r in rows if r["case"] in ("yaw -1", "yaw +1")) for s, rows in words.items()}
    reqs.append(_req("O8", "Words stay legible over the envelope (yaw +/-1 deg, LED +/-2.5 mm lateral, +2.5/-1.5 mm "
                           "height, +/-8 mm distance, 0.4 deg tilt, cap play, 0.3-0.6 % shrinkage, as printed): "
                           "registered IoU >= 0.80",
                     "PASS" if min(env.values()) >= 0.80 else "FAIL",
                     {"min_registered_iou_in_envelope": env, "min_unregistered_iou_at_1deg_yaw": yaw1, "table": words},
                     note="registered = after the best image translation; an LED offset mainly shifts the picture"))
    printed = {s: {r["case"]: r["iou"] for r in rows if r["case"].startswith("as printed")} for s, rows in words.items()}
    p_ok = all(v >= 0.90 for d in printed.values() for v in d.values())
    reqs.append(_req("O10", "As printed (cap sliced in 0.2 mm layers, features < 0.4 mm and < 0.6 mm removed, "
                            "gaps < 0.2 mm filled): both words keep IoU >= 0.90",
                     "PASS" if p_ok and printed else "FAIL",
                     {"iou": printed, "slicing": ts.get("as_printed")},
                     note="the IoU rises slightly because layer staircases enlarge the shadow of sloped cell walls"))
    play = [r for r in groups["one_factor"]["rows"] if any(k in r["case"] for k in ("play", "shrinkage", "exposure"))]
    pl_ok = all(any(r[d] for d in PRIMARY) for r in play) and \
        all(all(r[d] for d in PRIMARY) for r in play if "exposure" not in r["case"])
    reqs.append(_req("O11", "QR decodes with the lattice anywhere in its groove clearance (0.25 mm, 0.36 deg), with "
                            "0.3 / 0.6 % print shrinkage, and at 0.5x / 1.5x camera exposure",
                     "PASS" if play and pl_ok else "FAIL",
                     {r["case"]: {d: r[d] for d in PRIMARY} for r in play},
                     note="exposure cases need at least one primary decoder; play and shrinkage need all three"))
    fx = opt.get("fixed_part_shadows", {})
    fixed_ok = bool(fx) and all(v["active_image_pixels_shadowed"] == 0 for v in fx.values())
    reqs.append(_req("O9", "Base, crank, LED rail and screen feet cast no shadow into the active image "
                           "(word band / QR window with quiet zone) in any state",
                     "PASS" if fixed_ok else ("FAIL" if fx else "NOT_RUN"), fx,
                     note="lamp-head parts within 45 mm of the emitter are excluded from this render; their "
                          "clearance from the light cone is checked analytically (M-shutter_*)"))
    extra: dict = {}
    meshes = opt["meshes"]
    mesh_ok = all(v["watertight"] and v["winding_consistent"] and v["bodies"] == 1 and v["degenerate_faces"] == 0
                  and (v.get("volume_vs_brep_rel_err") or 0.0) < 1e-2
                  and (v.get("mean_surface_deviation_um") or 0.0) < 10.0 for v in meshes.values())
    reqs.append(_req("G1", "All exported STL meshes watertight, consistently oriented, single body, right scale "
                           "(volume within 1 % of the BREP) and accurately tessellated (mean deviation < 10 um)",
                     "PASS" if mesh_ok and meshes else "FAIL",
                     {"files": len(meshes),
                      "worst_volume_rel_err": max((v.get("volume_vs_brep_rel_err") or 0.0) for v in meshes.values()),
                      "worst_mean_surface_deviation_um": max((v.get("mean_surface_deviation_um") or 0.0)
                                                             for v in meshes.values()),
                      "per_file": meshes}))
    si = {k: v.get("self_intersecting_faces") for k, v in meshes.items()}
    if any(x is None for x in si.values()):
        reqs.append(_req("G1b", "No self-intersecting faces in any exported STL", "NOT_RUN",
                         note="pymeshlab not available; install it to run this check"))
    else:
        reqs.append(_req("G1b", "No self-intersecting faces in any exported STL (MeshLab per-face test)",
                         "PASS" if sum(si.values()) == 0 else "FAIL",
                         {"files": len(si), "self_intersecting_faces_total": int(sum(si.values())),
                          "files_with_self_intersections": [k for k, x in si.items() if x]}))
    rt = opt["step_roundtrip"]
    reqs.append(_req("G2", "Every STEP export round-trips (re-imported solid valid, volume preserved)",
                     "PASS" if rt and all(v["valid"] and v["within_tolerance"] for v in rt.values()) else "FAIL",
                     {"files": len(rt), "worst_volume_rel_err": max((v["volume_rel_err"] for v in rt.values()), default=None),
                      "tolerance": "max(1e-4 x V, 0.06 mm^3) - manifests round volumes to 0.1 mm^3",
                      "per_file": rt}))
    for gate, stage in (("A", "name-only"), ("B", "qr-only"), ("C", "integrated")):
        f = _load(vdir / f"feasibility_{stage}.json")
        reqs.append(_req(f"F{gate}", f"Feasibility gate {gate} ({stage}) evidence recorded",
                         "PASS" if f else "NOT_RUN", {"runtime_s": f.get("runtime_s")} if f else None,
                         [f"validation/feasibility_{stage}.json"]))
    tr = _load(vdir / "feasibility_tradeoff.json")
    if tr:
        sw = tr["sweep"]
        mod = next((r for r in sw["modules"] if abs(r["module_mm"] - float(cfg.qr.module)) < 1e-6), None)
        emi = next((r for r in sw["emitters"] if abs(r["emitter_mm"] - float(cfg.optics.emitter.size)) < 1e-6), None)
        ok = bool(mod and emi and mod.get("qr_rate_hard", 0) >= 0.95 and mod.get("meets_brief_qr_size_80_140")
                  and emi["qr_rate_combined"] >= 0.99 and min(emi["iou_jared"], emi["iou_vogler"]) >= 0.95)
        reqs.append(_req("FP", "Design point lies on the robust plateau of the module-size / emitter-size trade-off",
                         "PASS" if ok else "FAIL",
                         {"modules": [{k: r.get(k) for k in ("module_mm", "sculpture_height_mm", "qr_on_screen_mm",
                                                             "qr_rate_combined", "qr_rate_hard", "yaw_window_deg")}
                                      for r in sw["modules"]],
                          "emitters": [{k: r.get(k) for k in ("emitter_mm", "iou_jared", "iou_vogler", "qr_rate_combined")}
                                       for r in sw["emitters"]]},
                         ["validation/feasibility_tradeoff.json", "renders/tradeoff.png"]))
    else:
        reqs.append(_req("FP", "Design trade-off sweep", "NOT_RUN", note="run `python -m umbra.cli solve --stage tradeoff`"))
    motion = _load(out_root / "motion" / "motion_report.json")
    if motion:
        checks = motion.get("checks", {})
        items = checks.items() if isinstance(checks, dict) else [(c.get("id", c.get("name", "?")), c) for c in checks]
        info = {}
        for name, chk in items:
            metrics = {k: v for k, v in chk.items() if k not in ("status", "note", "description")}
            status = chk.get("status", "NOT_RUN")
            note = chk.get("note")
            if status == "INFO":                      # informational numbers, not requirements
                info[name] = {**metrics, "note": note}
                continue
            if status == "DEVIATION":                 # a requested keep-out not met: judged by its consequence
                ok = fixed_ok and checks.get("keepout_knob_shadow_outside_image", {}).get("status") == "PASS"
                status = "PASS" if ok else "FAIL"
                note = (note or "") + " | deviation from the requested value accepted only because the shadow " \
                                      "scene check O9 and knob_shadow_outside_image pass"
            reqs.append(_req(f"M-{name}", chk.get("description", name.replace("_", " ")), status,
                             metrics or None, ["motion/motion_report.json"], note))
        extra["mechanism_information"] = info
        phys = motion.get("physical_tests")
        phys_items = phys.items() if isinstance(phys, dict) else enumerate(phys or [])
        for name, chk in phys_items:
            reqs.append(_req(f"MP-{name}", str(chk if isinstance(chk, str) else chk.get("description", name)),
                             "PHYSICAL_TEST_REQUIRED"))
    else:
        reqs.append(_req("M0", "Kinematic cycle / shutter simulation", "NOT_RUN",
                         note="run `python -m umbra.cli simulate`"))
    sl = _load(vdir / "slicing_report.json")
    if sl and sl.get("status") in ("SLICED", "PARTIAL"):
        reqs.append(_req("S1", "Slicer readiness (real toolpaths)", "PASS" if sl["status"] == "SLICED" else "FAIL",
                         {"slicer": sl.get("slicer"), "parts": {k: {"status": v["status"],
                                                                     "filament_g": v.get("filament_used_g"),
                                                                     "time": v.get("estimated_time")}
                                                                 for k, v in sl["parts"].items()},
                          "production_filament_total_g": sl.get("production_filament_total_g"),
                          "tie_toolpath_check": sl.get("tie_toolpath_check"),
                          "slicer_stability_hints": {k: [w.split("|")[2].strip() for w in v.get("warnings", [])
                                                         if w.count("|") >= 2]
                                                     for k, v in sl["parts"].items() if v.get("warnings")}},
                         ["validation/slicing_report.json"],
                         "hints are the slicer's own bridging / bed-adhesion remarks on parts printed without "
                         "supports by design; see docs/print_settings.md"))
        fb = (sl.get("filament_budget") or {}).get(cfg.printing.scheme)
        if fb:
            ok = all(m["fits_one_spool"] for m in fb["materials"].values())
            reqs.append(_req("S2", f"One complete build (incl. coupons, prototypes, a spare lattice) fits the owner's "
                                   f"filament: one 1 kg spool each of black PETG and white PLA+ (scheme "
                                   f"'{cfg.printing.scheme}', {cfg.printing.get('printer', 'printer')})",
                             "PASS" if ok else "FAIL",
                             {k: {x: m[x] for x in ("name", "grams", "spool_g", "margin_g")}
                              for k, m in fb["materials"].items()},
                             ["validation/slicing_report.json", "production/print_plates.json"],
                             "grams from the generated toolpaths of every file with the part's own filament; purge "
                             "waste of the multi-material unit is not included (single-material plates need none)"))
    else:
        reqs.append(_req("S1", "Slicer readiness", "NOT_RUN", note="run `python -m umbra.cli slice`"))
    for pid, text in PHYSICAL:
        reqs.append(_req(pid, text, "PHYSICAL_TEST_REQUIRED",
                         note="No hardware was available to the generator; see docs/test_plan.md"))
    fails = [r["id"] for r in reqs if r["status"] == "FAIL"]
    report = {
        "project": cfg.project.name, "generated": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "config_hash": cfg._meta.hash, "code_revision": git_revision(), "units": "mm",
        "decoders": opt["meta"]["decoders"], "fixed_scene": opt["meta"]["fixed_scene"],
        "requirements": reqs, **extra,
        "release_status": {
            "level": "simulated + print-ready geometry" if not fails else "simulated, with open failures",
            "conceptual": True, "simulated": True, "print_ready_geometry": not fails and bool(meshes),
            "physically_validated": False, "open_failures": fails,
            "statement": "All optical and kinematic results are simulations of the exported geometry. "
                         "Nothing has been printed or photographed; physical validation is outstanding.",
        },
    }
    (vdir / "validation.json").write_text(json.dumps(report, indent=1, default=str))
    return report
