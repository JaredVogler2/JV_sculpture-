"""Optical validation on the EXPORTED sculpture meshes (nominal + perturbations)."""
from __future__ import annotations

import dataclasses
from pathlib import Path

import cv2
import numpy as np

from . import metrics as M
from .config import Cfg
from .decode import DECODERS, PRIMARY, decode_flags, scan_attempt
from .layout import Layout, compute_layout
from .optics import (ScreenGrid, camera_image, default_grid, render_illumination, view_homography)
from .scene import Scene


def qr_grid(lay: Layout, px: float, margin: float = 22.0) -> ScreenGrid:
    g = M.qr_geometry(lay)
    half = (g["n"] / 2 + g["quiet"]) * g["pitch"] + margin
    return ScreenGrid.around(g["u"] - half, g["u"] + half, g["v"] - half, g["v"] + half, px)


def render_state(scene: Scene, state: str, grid: ScreenGrid, emitter, yaw_err: float = 0.0, pose=None,
                 src_shift=(0, 0, 0), lay: Layout | None = None, body=None) -> np.ndarray:
    lay = lay or scene.lay
    return render_illumination(body or scene.body_meshes(), lay.yaw[state] + yaw_err, lay, grid, emitter,
                               pose=pose, static_meshes=scene.fixed_meshes(grid), src_shift=src_shift)


def nominal(cfg: Cfg, scene: Scene, words: dict, matrix: np.ndarray, outdir: Path) -> dict:
    """Nominal three-state renders (finite emitter) + acceptance metrics."""
    lay, px = scene.lay, float(cfg.optics.render_px)
    em = dict(cfg.optics.emitter)
    grid = default_grid(lay, px)
    outdir.mkdir(parents=True, exist_ok=True)
    res: dict = {"render_px_mm": px, "emitter": em, "fixed_scene": scene.fixed_source, "states": {}}
    for state in ("jared", "vogler", "qr"):
        illum = render_state(scene, state, grid, em)
        point = render_state(scene, state, grid, None)
        photo = camera_image(illum, lay, grid, ambient=float(cfg.optics.ambient))
        cv2.imwrite(str(outdir / f"{state}_nominal.png"), photo)
        cv2.imwrite(str(outdir / f"{state}_point_source.png"), (point * 255).astype(np.uint8))
        entry: dict = {"image": f"{state}_nominal.png", "yaw_deg": lay.yaw[state]}
        if state != "qr":
            tgt = M.word_target(words[state], lay, grid)
            entry["finite_emitter"] = M.text_metrics(illum, tgt, lay, grid)
            entry["point_source"] = M.text_metrics(point, tgt, lay, grid)
            entry["plinth_solidity"] = M.plinth_leak(illum, lay, grid, state)
            band = M.crop_text_band(photo, lay, grid)
            cv2.imwrite(str(outdir / f"{state}_text_band.png"), band)
            entry["ocr_tesseract"] = M.ocr_line(band)
            entry["expected_text"] = words[state].text
        else:
            entry["decode_full_frame"] = scan_attempt(photo, cfg.qr.payload)
            gq = qr_grid(lay, px)
            iq = render_state(scene, "qr", gq, em)
            pq = camera_image(iq, lay, gq, ambient=float(cfg.optics.ambient))
            cv2.imwrite(str(outdir / "qr_nominal_crop.png"), pq)
            entry["decode_crop"] = scan_attempt(pq, cfg.qr.payload)
            entry["metrics_finite_emitter"] = M.qr_metrics(iq, matrix, lay, gq)
            entry["metrics_point_source"] = M.qr_metrics(render_state(scene, "qr", gq, None), matrix, lay, gq)
            vals = M.qr_module_values(iq, lay, gq)
            err = ((vals < 0.5) != matrix)
            vis = cv2.resize((np.clip(vals, 0, 1) * 255).astype(np.uint8), None, fx=16, fy=16,
                             interpolation=cv2.INTER_NEAREST)
            vis = cv2.cvtColor(vis, cv2.COLOR_GRAY2BGR)
            for r, c in zip(*np.nonzero(err)):
                cv2.rectangle(vis, (c * 16, r * 16), (c * 16 + 15, r * 16 + 15), (0, 0, 255), 2)
            cv2.imwrite(str(outdir / "qr_module_map.png"), vis)
        res["states"][state] = entry
    return res


def _tilt_pose(rx_deg: float, ry_deg: float) -> np.ndarray:
    rx, ry = np.deg2rad([rx_deg, ry_deg])
    Rx = np.array([[1, 0, 0], [0, np.cos(rx), -np.sin(rx)], [0, np.sin(rx), np.cos(rx)]])
    Ry = np.array([[np.cos(ry), 0, np.sin(ry)], [0, 1, 0], [-np.sin(ry), 0, np.cos(ry)]])
    T = np.eye(4)
    T[:3, :3] = Ry @ Rx
    return T


def _scale_pose(s: float) -> np.ndarray:
    """Uniform print shrinkage about the platter centre (the dowel pins fix the floor there)."""
    T = np.eye(4)
    T[:3, :3] *= float(s)
    return T


def _rodrigues(axis: np.ndarray, deg: float) -> np.ndarray:
    k = np.asarray(axis, float) / np.linalg.norm(axis)
    a = np.deg2rad(deg)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K


def lattice_play(mesh, lay: Layout, dt: float = 0.0, dz: float = 0.0, rz_deg: float = 0.0, tilt_deg: float = 0.0):
    """Rigid displacement of the lattice plate inside its floor / lid grooves.

    dt along the plate (QR image-right), dz vertical, rz about the vertical axis
    through the plate centre, tilt about the plate's horizontal in-plane axis.
    """
    v, f = mesh
    eh, th = lay.qr_axes()
    t3 = np.array([th[0], th[1], 0.0])
    c0 = np.array([lay.e_L * eh[0], lay.e_L * eh[1], 0.5 * (lay.z_wb + lay.z_wt)])
    R = _rodrigues(t3, tilt_deg) @ _rodrigues([0.0, 0.0, 1.0], rz_deg)
    return (v - c0) @ R.T + c0 + dt * t3 + np.array([0.0, 0.0, dz]), f


def cap_play(mesh, dx: float = 0.0, dy: float = 0.0, rz_deg: float = 0.0):
    """Rigid displacement of the cap on the plinth within the lid-screw clearance."""
    v, f = mesh
    return v @ _rodrigues([0.0, 0.0, 1.0], rz_deg).T + np.array([dx, dy, 0.0]), f


def as_printed_mesh(mesh, layer: float = 0.2, min_feature: float = 0.4, gap_fill: float = 0.2):
    """What an FDM printer can reproduce of a part printed with layers normal to body z.

    The part is sliced at mid-layer heights; each slice is morphologically opened
    with a disc of diameter ``min_feature`` (thinner walls/tips vanish) and closed
    with ``gap_fill`` (narrower slots fill in); the slices are re-extruded as 0.2 mm
    prisms.  Returns ((vertices, faces), report).
    """
    import trimesh

    from .coneprism import cone_prism_mesh

    v, f = mesh
    tm = trimesh.Trimesh(v, f, process=False)
    z0, z1 = float(v[:, 2].min()), float(v[:, 2].max())
    flat = lambda uv, d: np.column_stack([uv[:, 0], uv[:, 1], np.full(len(uv), d)])
    verts, faces, base = [], [], 0
    area_in = area_out = 0.0
    for h in np.arange(z0 + layer / 2, z1, layer):
        sec = tm.section(plane_origin=[0.0, 0.0, h], plane_normal=[0.0, 0.0, 1.0])
        if sec is None:
            continue
        to2d = np.eye(4)
        to2d[2, 3] = -h
        planar, _ = sec.to_2D(to_2D=to2d, check=False)
        geom = None
        for ring in planar.polygons_closed:          # even-odd: nested rings become holes
            if ring is None or ring.is_empty:
                continue
            ring = ring if ring.is_valid else ring.buffer(0)
            geom = ring if geom is None else geom.symmetric_difference(ring)
        if geom is None or geom.is_empty:
            continue
        r, g = min_feature / 2.0, gap_fill / 2.0
        printed = geom.buffer(-r).buffer(r)
        if g > 0:
            printed = printed.buffer(g).buffer(-g)
        area_in += geom.area
        area_out += printed.area
        if printed.is_empty or printed.area < 1e-6:
            continue
        pv, pf = cone_prism_mesh(printed, flat, h - layer / 2, h + layer / 2)
        verts.append(pv)
        faces.append(pf + base)
        base += len(pv)
    rep = {"layer_mm": layer, "min_feature_mm": min_feature, "gap_fill_mm": gap_fill,
           "cross_section_area_kept_fraction": float(area_out / max(area_in, 1e-9))}
    return (np.vstack(verts), np.vstack(faces)), rep


NOMINAL_CASE = dict(yaw=0.0, tilt=(0.0, 0.0), src=(0.0, 0.0, 0.0), emitter=None, L2=None, feature=0.0,
                    ambient=None, blur=0.5, noise=0.006, cam=(0.0, 0.0, 0.0), module_px=11.0,
                    lattice_play=(0.0, 0.0, 0.0, 0.0), shrink=1.0, exposure=1.0)


def one_factor_cases(cfg: Cfg) -> list[tuple[str, dict]]:
    """Documented one-factor-at-a-time perturbations of the QR state."""
    cases = [("nominal", {})]
    cases += [(f"yaw {d:+.1f} deg", {"yaw": d}) for d in (-2, -1, -0.5, 0.5, 1, 2)]
    cases += [(f"tilt x {d:+.1f} deg", {"tilt": (d, 0.0)}) for d in (-0.5, 0.5)]
    cases += [(f"tilt y {d:+.1f} deg", {"tilt": (0.0, d)}) for d in (-0.5, 0.5)]
    cases += [(f"source lateral {d:+.0f} mm", {"src": (0.0, d, 0.0)}) for d in (-3, 3)]
    cases += [(f"source height {d:+.0f} mm", {"src": (0.0, 0.0, d)}) for d in (-3, 3)]
    cases += [(f"source distance {d:+.0f} mm", {"src": (d, 0.0, 0.0)}) for d in (-10, 10)]
    cases += [(f"emitter {s:.1f} mm", {"emitter": s}) for s in (1.0, 2.0, 2.4, 3.6, 4.2)]
    cases += [(f"screen distance {d:.0f} mm", {"L2": d}) for d in (200.0, 300.0, 400.0)]
    cases += [(f"print feature offset {d:+.2f} mm", {"feature": d}) for d in (-0.10, -0.05, 0.05, 0.10)]
    cases += [(f"ambient ratio {a:.2f}", {"ambient": a}) for a in (0.15, 0.40)]
    cases += [(f"camera blur {b:.1f} px", {"blur": b}) for b in (0.0, 1.5)]
    cases += [("camera noise 2 %", {"noise": 0.02})]
    cases += [(f"camera oblique yaw {a:+.0f} pitch {b:+.0f} roll {c:+.0f}", {"cam": (a, b, c)})
              for a, b, c in ((20, 0, 0), (0, 15, 0), (-15, 10, 8))]
    cases += [(f"camera sampling {s:.0f} px/module", {"module_px": s}) for s in (6.0, 20.0)]
    cases += [(f"camera exposure x{e:.2f}", {"exposure": e}) for e in (0.5, 1.5)]
    cases += [(f"print shrinkage {100 * (1 - s):.1f} %", {"shrink": s}) for s in (0.997, 0.994)]
    c = float(cfg.sculpture.plate_clearance)
    rot = float(np.rad2deg(2 * c / (2 * (compute_layout(cfg).a_w + float(cfg.qr.frame_rail)))))
    cases += [(f"lattice play: {c:.2f} mm sideways in its groove", {"lattice_play": (c, 0.0, 0.0, 0.0)}),
              (f"lattice play: lifted {c:.2f} mm", {"lattice_play": (0.0, c, 0.0, 0.0)}),
              (f"lattice play: turned {rot:.2f} deg in its groove", {"lattice_play": (0.0, 0.0, rot, 0.0)}),
              (f"lattice play: tilted {rot:.2f} deg in its groove", {"lattice_play": (0.0, 0.0, 0.0, rot)})]
    return cases


def random_cases(n: int, seed: int) -> list[tuple[str, dict]]:
    """Seeded combined perturbations inside the declared operating envelope."""
    rng = np.random.default_rng(seed)
    out = []
    for k in range(n):
        out.append((f"combined #{k:02d}", {
            "yaw": float(rng.uniform(-1.0, 1.0)), "tilt": tuple(float(x) for x in rng.uniform(-0.4, 0.4, 2).round(3)),
            "src": (float(rng.uniform(-8, 8)), float(rng.uniform(-2.5, 2.5)), float(rng.uniform(-2.5, 2.5))),
            "emitter": float(rng.uniform(2.4, 3.6)), "L2": float(rng.uniform(220, 320)),
            "feature": float(rng.choice([-0.05, 0.0, 0.05])), "ambient": float(rng.uniform(0.02, 0.25)),
            "blur": float(rng.uniform(0.3, 1.2)), "noise": float(rng.uniform(0.002, 0.015)),
            "cam": tuple(float(x) for x in rng.uniform(-12, 12, 3).round(2)),
            "module_px": float(rng.uniform(7.0, 16.0)),
            "lattice_play": (float(rng.uniform(-0.25, 0.25)), float(rng.uniform(0.0, 0.25)),
                             float(rng.uniform(-0.36, 0.36)), float(rng.uniform(-0.36, 0.36))),
            "shrink": float(rng.uniform(0.995, 1.0)), "exposure": float(rng.uniform(0.7, 1.3))}))
    return out


def run_case(cfg: Cfg, scene: Scene, lattice_variants: dict, case: dict, px: float, seed: int = 0):
    """Render one perturbed QR state, photograph it and run a scan attempt."""
    c = dict(NOMINAL_CASE, **case)
    lay = scene.lay if c["L2"] is None else dataclasses.replace(scene.lay, L2=float(c["L2"]))
    em = dict(cfg.optics.emitter)
    if c["emitter"] is not None:
        em["size"] = float(c["emitter"])
    body = dict(scene.body)
    lat = lattice_variants[round(float(c["feature"]), 3)]
    if any(abs(x) > 0 for x in c["lattice_play"]):
        lat = lattice_play(lat, scene.lay, *c["lattice_play"])
    body["sculpture_lattice"] = lat
    grid = qr_grid(lay, px * (lay.L1 + lay.L2) / (scene.lay.L1 + scene.lay.L2))
    pose = _tilt_pose(*c["tilt"]) @ _scale_pose(c["shrink"])
    illum = render_state(scene, "qr", grid, em, yaw_err=c["yaw"], pose=pose,
                         src_shift=c["src"], lay=lay, body=list(body.values()))
    # camera sampling: resample so one module spans module_px camera pixels
    scale = float(c["module_px"]) / (M.qr_geometry(lay)["pitch"] / grid.px)
    H = None
    if any(abs(a) > 1e-9 for a in c["cam"]):
        H = view_homography(grid.width, grid.height, *c["cam"])
    amb = float(cfg.optics.ambient) if c["ambient"] is None else float(c["ambient"])
    lin = camera_image(illum, lay, grid, ambient=amb, gamma=1.0, homography=H,          # linear, full res
                       exposure=0.92 * float(c["exposure"]))
    small = cv2.resize(lin, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA).astype(np.float32) / 255.0
    photo = camera_image(small, None, None, ambient=0.0, exposure=1.0, blur_px=c["blur"], noise=c["noise"], seed=seed)
    return scan_attempt(photo, cfg.qr.payload), photo


def perturbation_suite(cfg: Cfg, scene: Scene, lattice_variants: dict, outdir: Path, n_random: int = 40,
                       px: float | None = None) -> dict:
    px = px or max(float(cfg.optics.render_px), 0.2)
    outdir.mkdir(parents=True, exist_ok=True)
    for stale in outdir.glob("*.png"):          # keep only this run's evidence
        stale.unlink()
    seed = int(cfg.project.seed)
    groups = {"one_factor": one_factor_cases(cfg), "combined_envelope": random_cases(n_random, seed)}
    report: dict = {"render_px_mm": px, "payload": cfg.qr.payload, "decoders": list(DECODERS),
                    "primary_decoders": list(PRIMARY),
                    "scan_attempt": "decoder run on a 4-level image pyramid (1.0/0.7/0.5/0.35); "
                                    "native-scale-only results are reported separately",
                    "nominal_case": NOMINAL_CASE, "groups": {}}
    for gname, cases in groups.items():
        rows = []
        cnt = {d: 0 for d in DECODERS}
        cnt_native = {d: 0 for d in DECODERS}
        any_ok = all_ok = 0
        for k, (label, case) in enumerate(cases):
            res, photo = run_case(cfg, scene, lattice_variants, case, px, seed + k)
            flags = res["pyramid"]
            for d in DECODERS:
                cnt[d] += bool(flags[d])
                cnt_native[d] += bool(res["native"][d])
            a, b = any(flags[d] for d in PRIMARY), all(flags[d] for d in PRIMARY)
            any_ok += a
            all_ok += b
            rows.append({"case": label, "params": case, **{d: bool(flags[d]) for d in DECODERS},
                         "native_scale": {d: bool(res["native"][d]) for d in DECODERS}})
            if not b or label == "nominal" or k % 10 == 0:
                name = f"{gname}_{k:02d}_{'PASS' if b else ('PARTIAL' if a else 'FAIL')}.png"
                cv2.imwrite(str(outdir / name), photo)
                rows[-1]["image"] = name
        n = len(cases)
        report["groups"][gname] = {
            "cases": n, "decode_rate": {d: cnt[d] / n for d in DECODERS},
            "decode_rate_native_scale_only": {d: cnt_native[d] / n for d in DECODERS},
            "rate_any_primary": any_ok / n, "rate_all_primary": all_ok / n,
            "failures_all_primary": [r["case"] for r in rows if not all(r[d] for d in PRIMARY)],
            "failures_any_primary": [r["case"] for r in rows if not any(r[d] for d in PRIMARY)],
            "rows": rows}
    return report


def text_sensitivity(cfg: Cfg, scene: Scene, words: dict, px: float = 0.25) -> dict:
    """Word IoU versus pose, source, assembly play, shrinkage and printability (finite emitter)."""
    lay, em = scene.lay, dict(cfg.optics.emitter)
    grid = default_grid(lay, px)
    printed = {}
    for mf in (0.4, 0.6):
        printed[mf] = as_printed_mesh(scene.body["sculpture_cap"], min_feature=mf)
    # (label, perturbation, inside the declared envelope?)
    cases = [("nominal", {}, True),
             ("yaw -1", {"yaw": -1}, True), ("yaw -0.5", {"yaw": -0.5}, True),
             ("yaw +0.5", {"yaw": 0.5}, True), ("yaw +1", {"yaw": 1}, True),
             ("source lateral +2.5", {"src": (0, 2.5, 0)}, True), ("source lateral -2.5", {"src": (0, -2.5, 0)}, True),
             ("source height +2.5", {"src": (0, 0, 2.5)}, True), ("source height -1.5", {"src": (0, 0, -1.5)}, True),
             ("source distance +8", {"src": (8, 0, 0)}, True), ("source distance -8", {"src": (-8, 0, 0)}, True),
             ("tilt x +0.4", {"tilt": (0.4, 0)}, True), ("tilt y +0.4", {"tilt": (0, 0.4)}, True),
             ("cap play +0.2 mm x", {"cap": (0.2, 0.0, 0.0)}, True), ("cap play +0.2 mm y", {"cap": (0.0, 0.2, 0.0)}, True),
             ("cap play 0.15 deg", {"cap": (0.0, 0.0, 0.15)}, True),
             # alignment sets the LED to the printed baseline (docs/optical_calibration.md step 3)
             ("print shrinkage 0.3 % (LED set to the printed baseline)",
              {"shrink": 0.997, "src": (0, 0, -0.003 * lay.h_s)}, True),
             ("print shrinkage 0.6 % (LED set to the printed baseline)",
              {"shrink": 0.994, "src": (0, 0, -0.006 * lay.h_s)}, True),
             ("print shrinkage 0.3 %, LED not re-aligned", {"shrink": 0.997}, True),
             ("print shrinkage 0.6 %, LED not re-aligned (outside)", {"shrink": 0.994}, False),
             ("as printed: features < 0.4 mm lost", {"printed": 0.4}, True),
             ("as printed: features < 0.6 mm lost (pessimistic)", {"printed": 0.6}, True),
             ("yaw -2 (outside)", {"yaw": -2}, False), ("yaw +2 (outside)", {"yaw": 2}, False),
             ("source height -3 (outside)", {"src": (0, 0, -3)}, False),
             ("source height +4 (outside)", {"src": (0, 0, 4)}, False),
             ("source distance +15 (outside)", {"src": (15, 0, 0)}, False)]
    out = {"as_printed": {str(mf): rep for mf, (_, rep) in printed.items()}}
    for state in ("jared", "vogler"):
        tgt = M.word_target(words[state], lay, grid)
        rows = []
        for label, c, inside in cases:
            body = dict(scene.body)
            if "cap" in c:
                body["sculpture_cap"] = cap_play(body["sculpture_cap"], *c["cap"])
            if "printed" in c:
                body["sculpture_cap"] = printed[c["printed"]][0]
            pose = _tilt_pose(*c.get("tilt", (0, 0))) @ _scale_pose(c.get("shrink", 1.0))
            illum = render_state(scene, state, grid, em, yaw_err=c.get("yaw", 0.0), pose=pose,
                                 src_shift=c.get("src", (0, 0, 0)), body=list(body.values()))
            m = M.text_metrics(illum, tgt, lay, grid)
            band = np.broadcast_to(M.text_band(lay, grid), illum.shape)
            reg, (dy, dx) = M.registered_iou((illum < 0.5) & band, tgt & band, int(10.0 / px))
            rows.append({"case": label, "in_envelope": inside, "iou": round(m["iou"], 4),
                         "iou_registered": round(reg, 4),
                         "image_shift_mm": [round(dx * px, 2), round(-dy * px, 2)],
                         "plinth_leak_px": M.plinth_leak(illum, lay, grid, state)["leak_pixels_gt_2pct"]})
        out[state] = rows
    return out


def fixed_part_shadows(cfg: Cfg, scene: Scene, px: float = 0.3) -> dict:
    """Do the stationary parts (base, crank, rail, screen feet) shadow the active image?

    Renders ONLY the fixed-frame meshes with the finite emitter and counts shadowed
    pixels inside the word band (name states) or the QR window incl. quiet zone.
    """
    lay, em = scene.lay, dict(cfg.optics.emitter)
    grid = default_grid(lay, px)
    u, v = grid.centres()
    uu, vv = np.meshgrid(u, v)
    out = {}
    ill = render_illumination([], 0.0, lay, grid, em, static_meshes=scene.fixed_meshes(grid))
    shadow = ill < 0.98
    for state in ("jared", "vogler", "qr"):
        if state == "qr":
            g = M.qr_geometry(lay)
            half = (g["n"] / 2 + g["quiet"]) * g["pitch"]
            region = (np.abs(uu - g["u"]) <= half) & (np.abs(vv - g["v"]) <= half)
        else:
            lo, hi = lay.u_plinth if state == "jared" else (-lay.u_plinth[1], -lay.u_plinth[0])
            region = (uu >= lo * lay.M0 - 10) & (uu <= hi * lay.M0 + 10) & (vv > lay.h_s) & \
                     (vv < lay.h_s + lay.cap * lay.M0 + 12)
        out[state] = {"active_image_pixels": int(region.sum()),
                      "active_image_pixels_shadowed": int((shadow & region).sum()),
                      "lowest_active_row_mm": float(vv[region].min()),
                      "highest_fixed_shadow_row_mm": float(vv[shadow].max()) if shadow.any() else None}
    return out
