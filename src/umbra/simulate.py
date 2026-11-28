"""Kinematic / load simulation of the UMBRA MECHANICA drive.

``run(cfg, outdir)`` samples one full exhibition cycle (cam step 0.05 deg =
0.33 deg of crank), evaluates every mechanism requirement of CLAUDE.md section
3.5 that can be checked numerically, writes plots, a CSV motion table, an
optional GIF preview and ``motion_report.json`` with a PASS / FAIL status per
check.  Loads are analytical estimates with stated assumptions; nothing here
replaces the physical tests (those are tagged PHYSICAL_TEST_REQUIRED).

Run:  python -m umbra.simulate --config configs/default.yaml
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from .config import load_config
from .mechanism import (CamGeometry, DetentModel, LAW_PEAKS, backlash_budget, drive_layout, follower_travel,
                        levels, load_estimate, motion_program, pinion_pitch_radius)


def _chk(ok, value=None, limit=None, note: str = "") -> dict:
    out = {"status": "PASS" if ok else "FAIL"}
    if value is not None:
        out["value"] = value
    if limit is not None:
        out["limit"] = limit
    if note:
        out["note"] = note
    return out


def _r(x, n=4):
    if isinstance(x, (list, tuple, np.ndarray)):
        return [_r(v, n) for v in x]
    if isinstance(x, (float, np.floating)):
        return round(float(x), n)
    if isinstance(x, (np.integer,)):
        return int(x)
    if isinstance(x, (np.bool_,)):
        return bool(x)
    return x


# ------------------------------------------------------------- kinematics ---
def motion_table(cfg, step: float = 0.05) -> dict:
    prog = motion_program(cfg)
    cam = CamGeometry(cfg, prog)
    phi = prog.phi0 + np.arange(0.0, 360.0, step)
    w_cam = 2 * np.pi * float(cfg.mechanism.nominal_crank_rev_per_s) / prog.crank_to_cam_ratio
    rate = prog.output_rate(phi)
    return {"cam_deg": phi, "crank_deg": (phi - prog.phi0) * prog.crank_to_cam_ratio,
            "yaw_deg": prog.output_yaw_deg(phi), "yaw_rate": rate,
            "yaw_vel_deg_s": rate * np.degrees(w_cam),
            "yaw_acc_deg_s2": prog.output_accel(phi) * np.degrees(w_cam) ** 2,
            "shutter_open": prog.shutter_open_fraction(phi),
            "follower_s": cam.follower_s(phi), "shutter_r": cam.shutter_r(phi),
            "pressure_main": np.interp(phi, cam.phi, cam.main.pressure_deg, period=360.0),
            "pressure_shutter": np.interp(phi, cam.phi, cam.shutter.pressure_deg, period=360.0)}


def kinematic_checks(cfg) -> dict:
    mech = cfg.mechanism
    prog = motion_program(cfg)
    cam = CamGeometry(cfg, prog)
    tab = motion_table(cfg)
    phi, yaw, rate, sh = tab["cam_deg"], tab["yaw_deg"], tab["yaw_rate"], tab["shutter_open"]
    out = {}
    out["cam_segments_sum_360"] = _chk(abs(sum(s.span for s in prog.segments) - 360.0) < 1e-9,
                                       _r(sum(s.span for s in prog.segments)))
    # exact dwell angles (cam-defined) over the whole shutter-open window of every state
    errs = {}
    for state, target in prog.states.items():
        seg = next(d for d in prog.dwells if d.name == f"dwell_{state}")
        a, b = prog.open_window(seg)
        m = (phi >= a) & (phi <= b)
        errs[state] = float(np.abs(yaw[m] - target).max())
    out["dwell_angles_exact"] = _chk(max(errs.values()) < 1e-9, _r(errs, 9), 0.0,
                                     "cam-defined output angle inside each shutter-open window")
    Rp = pinion_pitch_radius(cfg)
    travel = cam.summary()["follower_travel"]
    out["follower_travel_matches_R_dtheta"] = _chk(abs(travel - follower_travel(cfg)) < 1e-6,
                                                   _r(travel), _r(follower_travel(cfg)), "travel = R_pitch * delta_theta")
    cs = cam.summary()
    out["pressure_angle_main"] = _chk(cs["main_pressure_max_deg"] <= 30.0, _r(cs["main_pressure_max_deg"], 2), 30.0)
    out["pressure_angle_shutter"] = _chk(cs["shutter_pressure_max_deg"] <= 30.0,
                                         _r(cs["shutter_pressure_max_deg"], 2), 30.0)
    rr = 0.5 * mech.cam.roller_d
    out["undercut_free_main"] = _chk(cs["main_undercut_free"],
                                     {"min_convex_radius": _r(cs["main_min_convex_radius"], 2),
                                      "min_concave_radius": _r(cs["main_min_concave_radius"], 2)}, rr + 1.0,
                                     "pitch-curve radius of curvature must exceed roller radius + 1 mm")
    out["undercut_free_shutter"] = _chk(cs["shutter_undercut_free"],
                                        {"min_convex_radius": _r(cs["shutter_min_convex_radius"], 2),
                                         "min_concave_radius": _r(cs["shutter_min_concave_radius"], 2)}, rr + 1.0)
    # shutter closed whenever the output moves, with a guard on both sides (=> reverse cranking is equally safe)
    moving = np.abs(rate) > 1e-12
    open_while_moving = float(sh[moving].max()) if moving.any() else 0.0
    step = phi[1] - phi[0]
    guards = []
    for mv in prog.moves:
        before = phi[(phi < mv.start) & (sh > 1e-9)]
        after = phi[(phi > mv.end) & (sh > 1e-9)]
        lead = mv.start - (before.max() if before.size else prog.phi0 - 1e9)
        lag = ((after.min() if after.size else prog.phi0 + 360.0 + (prog.dwells[0].start + prog.guard - prog.phi0))
               - mv.end)
        guards += [lead - step, lag - step]
    out["shutter_closed_during_motion"] = _chk(open_while_moving < 1e-12, _r(open_while_moving, 9), 0.0)
    out["shutter_guard_both_sides"] = _chk(min(guards) >= prog.guard - 2 * step, _r(min(guards), 3), prog.guard,
                                           "minimum cam angle between any shutter opening and any output motion "
                                           "(symmetric: forward and reverse cranking)")
    wins = {d.name: prog.open_window(d)[1] - prog.open_window(d)[0] for d in prog.dwells}
    out["shutter_open_windows"] = _chk(min(wins.values()) >= 12.0,
                                       {k: {"cam_deg": _r(v, 2), "crank_deg": _r(v * prog.crank_to_cam_ratio, 1)}
                                        for k, v in wins.items()}, 12.0, "fully open window per state")
    out["stack_levels"] = _chk(all(levels(cfg)["checks"].values()), levels(cfg)["checks"])
    return out, tab, cam, prog


# -------------------------------------------------------------- gear train ---
def gear_checks(cfg) -> dict:
    """2-D involute mesh verification (interference / flank gap) over a tooth pitch + rack engagement."""
    from .cad.base import drive_angles, drive_gears
    from .cad.gears import gear_outline, interference_area, min_gap, rack_outline, rotate
    from .cad.turntable import pinion_data, rack_pitch_offset, slider_extents

    mech = cfg.mechanism
    lay, g = drive_layout(cfg), drive_gears(cfg)
    out = {}
    worst, gap = 0.0, np.inf
    pitch_cam = 360.0 / mech.drive.cam_teeth
    for cam_deg in np.linspace(0.0, 3 * pitch_cam, 73):
        ang = drive_angles(cfg, cam_deg)
        A = rotate(gear_outline(g["cam"]), ang["cam"])
        I = rotate(gear_outline(g["idler"]), ang["idler"], lay["idler"])
        Cr = rotate(gear_outline(g["crank"]), ang["crank"], lay["crank"])
        worst = max(worst, interference_area(A, I), interference_area(I, Cr))
        gap = min(gap, min_gap(A, I), min_gap(I, Cr))
    out["drive_gears_mesh"] = _chk(worst < 1e-6 and gap > 0.02, {"interference_mm2": _r(worst, 6), "min_flank_gap_mm": _r(gap)},
                                   note="cam z80 / idler z22 / crank z12 (x=+0.35), m1.5, sampled over 3 tooth pitches")
    out["crank_pinion_undercut_free"] = _chk(g["crank"].teeth >= g["crank"].min_teeth_no_undercut,
                                             {"teeth": g["crank"].teeth, "min_teeth": _r(g["crank"].min_teeth_no_undercut, 2),
                                              "tip_land_mm": _r(g["crank"].tip_land(), 3)})
    # rack / pinion
    pn = pinion_data(cfg)
    ext = slider_extents(cfg)
    off = rack_pitch_offset(cfg)
    rk = rack_outline(pn.module, ext["n_teeth"], 20.0, pn.backlash, 5.0, ext["c_first"])
    worst, gap = 0.0, np.inf
    Rp = pn.pitch_r
    for th in np.linspace(0.0, np.radians(90.0), 181):
        s = ext["s0"] + Rp * th
        P = rotate(gear_outline(pn), np.pi / 2 + 0.5 * pn.angular_pitch - th, (0.0, -off))
        Rk = rk + np.array([s, 0.0])          # mesh point (x = 0) is at slider coordinate -s
        worst = max(worst, interference_area(P, Rk))
        gap = min(gap, min_gap(P, Rk))
    out["rack_pinion_mesh"] = _chk(worst < 1e-6 and gap > 0.02, {"interference_mm2": _r(worst, 6), "min_flank_gap_mm": _r(gap)},
                                   note="pinion z16 x=+0.2 on a standard rack, full 0..90 deg travel")
    out["pinion_undercut_free"] = _chk(pn.teeth >= pn.min_teeth_no_undercut,
                                       {"teeth": pn.teeth, "min_teeth": _r(pn.min_teeth_no_undercut, 2)})
    # teeth beyond the mesh point at both ends of travel
    p = ext["pitch"]
    margin_lo = (-ext["s_max"] - (ext["c_first"] - 0.5 * p)) / p
    margin_hi = ((ext["c_first"] + (ext["n_teeth"] - 0.5) * p) + ext["s_min"]) / p
    out["rack_engagement_margin"] = _chk(min(margin_lo, margin_hi) >= 1.5, {"pitches_beyond_low_end": _r(margin_lo, 2),
                                                                         "pitches_beyond_high_end": _r(margin_hi, 2)}, 1.5)
    a = pn.alpha
    recess = np.sqrt(pn.tip_r**2 - pn.base_r**2) - pn.pitch_r * np.sin(a)
    approach = min(pn.module * (1.0 - pn.profile_shift) / np.sin(a), pn.pitch_r * np.sin(a))
    eps = (approach + recess) / (np.pi * pn.module * np.cos(a))
    out["rack_contact_ratio"] = _chk(eps >= 1.2, _r(eps, 3), 1.2)
    out["crank_ratio"] = _chk(True, {"cam_teeth": mech.drive.cam_teeth, "crank_teeth": mech.drive.crank_teeth,
                                     "crank_turns_per_cycle": _r(lay["ratio"], 3)})
    return out


# ------------------------------------------------------ loads and detents ---
def load_checks(cfg, cam: CamGeometry, prog) -> tuple[dict, dict, DetentModel]:
    mech = cfg.mechanism
    det = DetentModel(cfg)
    ds = det.summary()
    loads = load_estimate(cfg, prog, cam, det)
    ls = loads["summary"]
    bb = backlash_budget(cfg)
    out = {}
    k_min = min(ds[f"stiffness_{s}_Nm_per_rad"] for s in ("jared", "qr", "vogler"))
    drag = 2.0 * float(mech.friction.bearing_torque)             # two 608 in the hub, light load
    dead = float(np.degrees(drag / k_min))
    bias = max(abs(ds[f"equilibrium_offset_{s}_deg"]) for s in ("jared", "qr", "vogler"))
    pocket_tol = float(np.degrees(0.1 / mech.magnet.radius))      # +/-0.1 mm pocket position
    out["detent_accuracy_estimate"] = _chk(dead + bias <= mech.detent_accuracy_deg,
                                           {"friction_dead_band_deg": _r(dead, 3), "neighbour_bias_deg": _r(bias, 3),
                                            "pocket_tolerance_deg_per_0p1mm": _r(pocket_tol, 3)},
                                           mech.detent_accuracy_deg,
                                           "dead band = bearing drag / detent stiffness; PHYSICAL_TEST_REQUIRED")
    out["detent_strength"] = _chk(0.03 <= ds["peak_detent_torque_Nm"] <= 0.15,
                                  {k: _r(v) for k, v in ds.items()}, [0.03, 0.15],
                                  "Coulombian surface-charge model, Br from config; felt but far below drive capability")
    out["free_play_covers_cam_error"] = _chk(bb["cam_radius_error_absorbed_mm"] >= 0.2, _r(bb), 0.2,
                                             "groove clearance + rack backlash let the magnets, not the cam, set the "
                                             "dwell angle for cam radius errors up to this value")
    out["yaw_window_without_detent"] = {"status": "INFO", "value": _r(bb["free_play_dwell_deg"], 3),
                                        "limit": mech.yaw_tolerance_deg,
                                        "note": "+/- free play at a dwell if the magnets were omitted; with detents the "
                                                "angle is the detent accuracy above"}
    out["hand_torque"] = _chk(ls["peak_crank_torque_Nm"] <= 0.15, {k: _r(v) for k, v in ls.items()}, 0.15,
                              "peak crank torque; analytical estimate (inertia + detent + friction), "
                              "PHYSICAL_TEST_REQUIRED")
    out["guide_cannot_jam"] = _chk(ls["guide_jam_margin_min"] > 0.5, _r(ls["guide_jam_margin_min"], 3), 0.5,
                                   "1 - mu * k_geo * tan(pressure angle) for the rack slider guide")
    # tooth strength (Lewis, PLA 50 MPa / safety 4) against the peak rack force
    pn = mech.pinion
    lewis = 50.0 / 4.0 * pn.face_width * 0.8 * pn.module * 0.30
    out["rack_tooth_strength"] = _chk(ls["peak_rack_force_N"] < lewis,
                                      {"peak_force_N": _r(ls["peak_rack_force_N"], 2), "allowable_N": _r(lewis, 1)},
                                      note="Lewis bending, Y = 0.30, 80 % of face width engaged, safety factor 4")
    law = mech.motion.law
    other = "cycloidal" if law == "quintic" else "quintic"
    out["motion_law"] = {"status": "INFO", "value": {"selected": law, "peak_velocity_coeff": LAW_PEAKS[law][0],
                                                      "peak_accel_coeff": LAW_PEAKS[law][1],
                                                      f"{other}_velocity_coeff": LAW_PEAKS[other][0],
                                                      f"{other}_accel_coeff": LAW_PEAKS[other][1]},
                         "note": "quintic 3-4-5 has the lower peak velocity => lower pressure angle for the same cam"}
    return out, loads, det


# --------------------------------------------------------- shutter optics ---
def shutter_optics(cfg, n_src: int = 24, n_open: int = 21) -> dict:
    """Ray check of the vane: closed must block every direct ray through the snoot
    opening, open must block none (also at the LED height-adjust extremes)."""
    from .cad.lighting import field_opening
    from .cad.shutter import shutter_geometry

    sh, li = cfg.mechanism.shutter, cfg.mechanism.lighting
    g = shutter_geometry(cfg)
    fo = field_opening(cfg)
    led = g["led"]
    re = 0.5 * li.emitter_d
    th = np.linspace(0, 2 * np.pi, n_src, endpoint=False)
    src = np.array([[g["x_aperture"], re * np.cos(t), re * np.sin(t)] for t in th] + [[g["x_aperture"], 0.0, 0.0]])
    oy = np.linspace(fo["y0"], fo["y1"], n_open)
    oz = np.linspace(fo["z0"], fo["z1"], n_open)
    opening = np.array([[g["x_face"], y, z] for y in oy for z in oz])
    post, rho, hw = g["post"], g["vane_r"], 0.5 * sh.vane_w

    def trace(angle_deg: float, dz: float):
        """(hit fraction, min lateral overlap, min vertical overlap, min lateral clearance)."""
        a = np.radians(angle_deg)
        d = np.array([np.cos(a), np.sin(a)])              # plate normal (arm direction)
        n = np.array([-np.sin(a), np.cos(a)])             # along the plate, horizontal
        c = post + rho * d
        hits, m_lat, m_z, clear = [], np.inf, np.inf, np.inf
        for s_ in src:
            dirs = opening - s_                            # rays in the LED-head frame (z relative to the axis)
            denom = dirs[:, 0] * d[0] + dirs[:, 1] * d[1]
            tt = ((c[0] - s_[0]) * d[0] + (c[1] - s_[1]) * d[1]) / denom
            p = s_[None, :] + tt[:, None] * dirs
            lat = (p[:, 0] - c[0]) * n[0] + (p[:, 1] - c[1]) * n[1]
            z_abs = led[2] + dz + p[:, 2]
            hits.append((np.abs(lat) <= hw) & (z_abs >= g["z_vane0"]) & (z_abs <= g["z_vane1"]))
            m_lat = min(m_lat, float((hw - np.abs(lat)).min()))
            m_z = min(m_z, float(np.minimum(z_abs - g["z_vane0"], g["z_vane1"] - z_abs).min()))
            clear = min(clear, float((np.abs(lat) - hw).min()))
        return float(np.mean(hits)), m_lat, m_z, clear

    res = {}
    worst_closed, worst_open, lat_closed, z_closed, m_open = 1.0, 0.0, np.inf, np.inf, np.inf
    for dz in (-li.height_adjust, 0.0, li.height_adjust):
        fc, ml, mz, _ = trace(g["vane_angle_closed"], dz)
        fo_, _, _, mo = trace(g["vane_angle_open"], dz)
        worst_closed, worst_open = min(worst_closed, fc), max(worst_open, fo_)
        lat_closed, z_closed, m_open = min(lat_closed, ml), min(z_closed, mz), min(m_open, mo)
    res["closed_blocks_all_direct_rays"] = _chk(worst_closed >= 1.0, {"blocked_fraction": _r(worst_closed, 4),
                                                                    "min_lateral_overlap_mm": _r(lat_closed, 2),
                                                                    "min_vertical_overlap_mm": _r(z_closed, 2)}, 1.0,
                                                f"rays from the {li.emitter_d:.1f} mm source through the snoot field stop; "
                                                "LED height -15 / 0 / +15 mm")
    res["open_clears_light_cone"] = _chk(worst_open <= 0.0, {"obstructed_fraction": _r(worst_open, 4),
                                                             "min_clearance_mm": _r(m_open, 2)}, 0.0)
    # linkage play at the vane (+/-) against the lateral margins above
    play = 0.5 * (cfg.mechanism.cam.groove_clearance + 0.2) / sh.crank_r * rho
    res["linkage_play_vs_margin"] = _chk(play < min(lat_closed, m_open),
                                         {"play_at_vane_pm_mm": _r(play, 2), "closed_lateral_overlap_mm": _r(lat_closed, 2),
                                          "open_clearance_mm": _r(m_open, 2)},
                                         note="+/- (0.3 mm groove clearance + 0.2 mm joints) / 2, amplified by "
                                              "vane_r / crank_r")
    # vane hub / post must stay below the illuminated field
    x_hub = post[0]
    z_field = led[2] - ((x_hub - 7.5 - g["x_aperture"]) * np.tan(np.radians(li.field_down_deg)) + re)
    res["vane_hub_below_field"] = _chk(g["hub_z1"] <= z_field - 1.0, {"hub_top_z": _r(g["hub_z1"], 2),
                                                                     "field_lower_edge_z": _r(z_field, 2)})
    res["geometry"] = {"status": "INFO", "value": {"swing_deg": _r(g["swing_deg"], 2), "vane_r": rho,
                                                     "vane_w": sh.vane_w, "post_xy": _r(post, 2),
                                                     "vane_centre_closed": _r(g["vane_centre_closed"], 2),
                                                     "vane_centre_open": _r(g["vane_centre_open"], 2),
                                                     "snoot_opening_yz": _r([fo["y0"], fo["y1"], fo["z0"], fo["z1"]], 2)}}
    return res


# ------------------------------------------------------ optical keep-outs ---
def keepout_checks(cfg, shapes: dict | None = None) -> dict:
    """Constraints handed over by the optics workstream, checked on the CAD."""
    from .cad import mech_assembly as MA

    shapes = shapes or MA.fixed_frame_shapes(cfg, 0.0)
    base_names = ["base_shell", "mid_plate", "deck", "cam", "turntable", "rack_slider", "idler_gear", "crank_shaft",
                  "crank_knob", "shutter_follower", "hw_m8_bolt", "hw_magnet_platter"]
    verts = {}
    for n in base_names:
        v, _ = shapes[n].val().tessellate(0.2, 0.3)
        verts[n] = np.array([[p.x, p.y, p.z] for p in v])
    out = {}
    tt = verts["turntable"]
    r_pl = float(np.hypot(tt[:, 0], tt[:, 1]).max())
    out["platter_radius"] = _chk(r_pl <= 60.0 + 1e-6, _r(r_pl, 3), 60.0)
    out["platter_top_is_z0"] = _chk(abs(tt[:, 2].max()) < 1e-6 and max(verts["hw_m8_bolt"][:, 2].max(),
                                                                      verts["hw_magnet_platter"][:, 2].max()) < 0.0,
                                    {"platter_top": _r(tt[:, 2].max(), 3), "bolt_head_top": _r(verts["hw_m8_bolt"][:, 2].max(), 3)})
    zmax_screen = max(float(v[(v[:, 0] > 0) & (np.abs(v[:, 1]) < 60.0), 2].max()) for n, v in verts.items()
                      if n not in ("turntable", "hw_m8_bolt", "hw_magnet_platter") and ((v[:, 0] > 0) & (np.abs(v[:, 1]) < 60)).any())
    out["screen_side_height"] = _chk(zmax_screen <= -4.0, _r(zmax_screen, 3), -4.0,
                                     "highest base point for x > 0, |y| < 60 (platter excluded)")
    crank = np.vstack([verts["crank_knob"], verts["crank_shaft"]])
    others = np.vstack([v for n, v in verts.items() if n not in ("crank_knob", "crank_shaft", "turntable",
                                                                  "hw_m8_bolt", "hw_magnet_platter")])
    near = others[np.hypot(others[:, 0], others[:, 1]) < 100.0]
    out["nothing_above_platter_plane"] = _chk(float(near[:, 2].max()) <= 0.0, _r(float(near[:, 2].max()), 3), 0.0,
                                              "all base parts except the crank, within r < 100")
    above = crank[crank[:, 2] > -5.0]
    r_min = float(np.hypot(above[:, 0], above[:, 1]).min())
    out["crank_outside_sculpture_sweep"] = _chk(r_min >= 84.0, _r(r_min, 2), 84.0,
                                                "closest point of the knob / finger pin to the turntable axis")
    out["crank_top_height"] = _chk(float(crank[:, 2].max()) < 25.0, _r(float(crank[:, 2].max()), 2), 25.0)
    out["crank_led_side"] = _chk(float(above[:, 0].max()) < -40.0, _r(float(above[:, 0].max()), 2), -40.0)
    y_min = float(np.abs(above[:, 1]).min())
    out["crank_lateral_offset"] = {"status": "PASS" if y_min >= 70.0 else "DEVIATION", "value": _r(y_min, 2), "limit": 70.0,
                                   "note": "requested |y| > 70; a 12-tooth pinion needs 12.5 mm to the wall, so the "
                                           "28 mm knob spans |y| 55.5..83.5.  Its shadow still falls outside the "
                                           "image (see knob_shadow_outside_image)."}
    # where does the knob shadow land on the screen?  (point-source projection)
    L1, L2 = float(cfg.optics.source_distance), float(cfg.optics.screen_distance)
    hs = float(cfg.mechanism.led_height_above_platter)
    lam = (L1 + L2) / (above[:, 0] + L1)
    u_scr, v_scr = np.abs(above[:, 1] * lam), hs + (above[:, 2] - hs) * lam
    # image limits from the optical layout (not hard-coded: they scale with the screen distance)
    from .layout import compute_layout
    lay = compute_layout(cfg)
    half_w = max(abs(lay.u_plinth[0]), abs(lay.u_plinth[1])) * lay.M0
    platter_line = hs - hs * (L1 + L2) / (L1 + float(cfg.mechanism.turntable.platter_r))
    out["knob_shadow_outside_image"] = _chk(float(u_scr.min()) > half_w or float(v_scr.max()) < platter_line,
                                            {"min_lateral_on_screen_mm": _r(float(u_scr.min()), 1),
                                             "max_height_on_screen_mm": _r(float(v_scr.max()), 1)},
                                            {"plinth_shadow_half_width_mm": _r(half_w, 1),
                                             "platter_shadow_top_mm": _r(platter_line, 1)},
                                            "knob shadow must miss the image: beyond the plinth shadow laterally "
                                            "or below the platter shadow line")
    return out


def hard_stop_check(cfg) -> dict:
    """The hub key must run free over the whole travel and hit the deck relief just beyond it."""
    from .cad import mech_assembly as MA

    parts = MA.all_parts(cfg)
    tt, dk = parts["turntable"].body, parts["deck"].body
    over = float(cfg.mechanism.turntable.stop_overtravel_deg)
    ys = [float(cfg.states[k]) for k in ("jared", "vogler", "qr")]
    lo, hi = min(ys), max(ys)

    def overlap(yaw):
        inter = tt.rotate((0, 0, 0), (0, 0, 1), yaw).intersect(dk)
        return float(sum(s.Volume() for s in inter.solids().vals()))

    free = max(overlap(lo - over + 0.5), overlap(hi + over - 0.5))
    hit = min(overlap(lo - over - 1.0), overlap(hi + over + 1.0))
    return _chk(free < 1e-3 and hit > 0.1, {"free_at_overtravel_minus_0p5deg_mm3": _r(free, 4),
                                           "contact_at_overtravel_plus_1deg_mm3": _r(hit, 3),
                                           "stop_angles_deg": [_r(lo - over - 0.2, 1), _r(hi + over + 0.2, 1)]},
                note="hub key against the ends of the deck relief; rack keeps >= 2 teeth of margin at the stops")


# ------------------------------------------------------------------ plots ---
def make_plots(cfg, outdir: Path, tab: dict, cam: CamGeometry, prog, loads: dict, det: DetentModel) -> list[str]:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    files = []
    turns = tab["crank_deg"] / 360.0
    shade = lambda ax: [ax.axvspan((d.start - prog.phi0) * prog.crank_to_cam_ratio / 360.0,
                                   (d.end - prog.phi0) * prog.crank_to_cam_ratio / 360.0, color="0.92", lw=0)
                        for d in prog.dwells]
    # 1 timing chart
    fig, ax = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
    shade(ax[0]); shade(ax[1]); shade(ax[2])
    ax[0].plot(turns, tab["yaw_deg"], "k")
    ax[0].set_ylabel("output yaw [deg]")
    ax[0].set_yticks(sorted(prog.states.values()))
    for name, y in prog.states.items():
        ax[0].annotate(name.upper(), (0.01, y), xycoords=("axes fraction", "data"), fontsize=8, va="bottom")
    ax[1].plot(turns, tab["shutter_open"], "C1")
    ax[1].set_ylabel("shutter open fraction")
    ax[2].plot(turns, tab["yaw_vel_deg_s"], "C0", label="velocity [deg/s]")
    ax2 = ax[2].twinx()
    ax2.plot(turns, tab["yaw_acc_deg_s2"], "C3", lw=0.8, label="acceleration [deg/s^2]")
    ax[2].set_ylabel("yaw velocity [deg/s]")
    ax2.set_ylabel("yaw acceleration [deg/s^2]")
    ax[2].set_xlabel(f"crank turns (1 cycle = {prog.crank_to_cam_ratio:.3f} turns; grey = output dwell)")
    ax[0].set_title(f"UMBRA MECHANICA timing chart - {prog.law_name} law, "
                    f"{cfg.mechanism.nominal_crank_rev_per_s:g} crank rev/s")
    fig.tight_layout(); f = outdir / "timing_chart.png"; fig.savefig(f, dpi=110); plt.close(fig); files.append(str(f))
    # 2 pressure angle
    fig, ax = plt.subplots(figsize=(11, 4))
    shade(ax)
    ax.plot(turns, tab["pressure_main"], label="turntable groove")
    ax.plot(turns, tab["pressure_shutter"], label="shutter groove")
    ax.axhline(30.0, color="r", ls="--", lw=0.8, label="30 deg target")
    ax.set_xlabel("crank turns"); ax.set_ylabel("pressure angle [deg]"); ax.legend(); ax.set_title("Cam pressure angles")
    fig.tight_layout(); f = outdir / "pressure_angle.png"; fig.savefig(f, dpi=110); plt.close(fig); files.append(str(f))
    # 3 cam profile (cam frame)
    fig, ax = plt.subplots(figsize=(7.5, 7.5))
    for curve, c, lab in ((cam.main, "C0", "top groove (turntable)"), (cam.shutter, "C1", "bottom groove (shutter)")):
        inner, outer = curve.walls()
        ax.plot(*np.vstack([curve.xy, curve.xy[:1]]).T, c + "--", lw=0.8, label=lab + " pitch curve")
        ax.plot(*np.vstack([inner, inner[:1]]).T, c, lw=1.0)
        ax.plot(*np.vstack([outer, outer[:1]]).T, c, lw=1.0)
    t = np.linspace(0, 2 * np.pi, 361)
    from .cad.cam import cam_gear_data
    gd = cam_gear_data(cfg)
    ax.plot(gd.root_r * np.cos(t), gd.root_r * np.sin(t), "0.6", lw=0.6)
    ax.plot(gd.tip_r * np.cos(t), gd.tip_r * np.sin(t), "0.6", lw=0.6)
    ax.plot(cfg.mechanism.cam.centre_recess_r * np.cos(t), cfg.mechanism.cam.centre_recess_r * np.sin(t), "0.6", lw=0.6)
    ax.set_aspect("equal"); ax.legend(fontsize=7, loc="upper right"); ax.set_title("Cam grooves (cam frame, mm)")
    fig.tight_layout(); f = outdir / "cam_profiles.png"; fig.savefig(f, dpi=110); plt.close(fig); files.append(str(f))
    # 4 crank torque
    fig, ax = plt.subplots(2, 1, figsize=(11, 6), sharex=True)
    tl = (loads["cam_deg"] - prog.phi0) * prog.crank_to_cam_ratio / 360.0
    shade(ax[0]); shade(ax[1])
    ax[0].plot(tl, loads["T_out"], "k"); ax[0].set_ylabel("torque at turntable [N m]")
    ax[1].plot(tl, loads["T_crank"], "C3"); ax[1].set_ylabel("crank torque [N m]"); ax[1].set_xlabel("crank turns")
    ax[0].set_title("Load estimate (inertia + magnetic detents + friction; analytical, see report assumptions)")
    fig.tight_layout(); f = outdir / "crank_torque.png"; fig.savefig(f, dpi=110); plt.close(fig); files.append(str(f))
    # 5 detent torque
    fig, ax = plt.subplots(figsize=(9, 4))
    yaw = np.linspace(-15, 105, 1201)
    ax.plot(yaw, det.torque(yaw), "k")
    for name, y in prog.states.items():
        ax.axvline(y, color="C2", lw=0.8); ax.annotate(name.upper(), (y, 0.0), fontsize=8, rotation=90, va="bottom")
    ax.axhline(0, color="0.7", lw=0.6); ax.set_xlabel("output yaw [deg]"); ax.set_ylabel("detent torque [N m]")
    ax.set_title(f"Magnetic detent torque (Coulomb model, gap {det.gap:.1f} mm)")
    fig.tight_layout(); f = outdir / "detent_torque.png"; fig.savefig(f, dpi=110); plt.close(fig); files.append(str(f))
    return files


def make_gif(cfg, outdir: Path, cam: CamGeometry, prog, frames: int = 96) -> str | None:
    """Top-view schematic animation of one cycle (cam, follower, pinion, shutter state)."""
    try:
        import imageio.v2 as imageio
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from .cad.turntable import follower_frame
    except Exception:  # pragma: no cover
        return None
    u, w = follower_frame(cfg)
    Rp = cam.Rp
    imgs = []
    t = np.linspace(0, 2 * np.pi, 121)
    for i in range(frames):
        phi = prog.phi0 + 360.0 * i / frames
        rot = np.radians(prog.cam_sense * phi)
        c, s = np.cos(rot), np.sin(rot)
        R = np.array([[c, -s], [s, c]])
        yaw = float(prog.output_yaw_deg(phi))
        f_open = float(prog.shutter_open_fraction(phi))
        fig, ax = plt.subplots(figsize=(4.6, 4.9), dpi=80)
        for curve, col in ((cam.main, "C0"), (cam.shutter, "C1")):
            inner, outer = curve.walls()
            for wall in (inner, outer):
                p = np.vstack([wall, wall[:1]]) @ R.T
                ax.plot(p[:, 0], p[:, 1], col, lw=0.9)
        ax.plot(61.5 * np.cos(t), 61.5 * np.sin(t), "0.6", lw=0.6)
        sf = float(cam.follower_s(phi))
        ax.plot(*(sf * u), "ko", ms=5)
        ax.plot([sf * u[0] - 60 * u[0] + 14 * w[0], sf * u[0] + 6 * u[0] + 14 * w[0]],
                [sf * u[1] - 60 * u[1] + 14 * w[1], sf * u[1] + 6 * u[1] + 14 * w[1]], "k", lw=3, alpha=0.5)
        rs = float(cam.shutter_r(phi))
        ax.plot(-rs, 0, "s", color="C1", ms=5)
        ax.plot(Rp * np.cos(t), Rp * np.sin(t), "C2", lw=1.2)
        a = np.radians(yaw)
        ax.arrow(0, 0, 26 * np.cos(a + np.pi), 26 * np.sin(a + np.pi), color="C3", width=1.2, length_includes_head=True)
        ax.set_xlim(-70, 70); ax.set_ylim(-70, 78); ax.set_aspect("equal"); ax.axis("off")
        state = next((n.upper() for n, y in prog.states.items() if abs(yaw - y) < 1e-6 and f_open > 0.999), "")
        ax.set_title(f"cam {phi - prog.phi0:5.1f} deg  yaw {yaw:5.1f} deg\nshutter {'OPEN' if f_open > 0.999 else 'closed' if f_open < 1e-3 else 'moving'}  {state}",
                     fontsize=9)
        fig.canvas.draw()
        imgs.append(np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy())
        plt.close(fig)
    f = outdir / "motion_preview.gif"
    imageio.mimsave(f, imgs, duration=0.09, loop=0)
    return str(f)


# -------------------------------------------------------------------- run ---
def run(cfg, outdir="outputs/motion", plots: bool = True, gif: bool = True, cad_checks: bool = True) -> dict:
    """Run every mechanism check; write plots, CSV and motion_report.json; return the report."""
    outdir = Path(outdir)
    outdir.mkdir(parents=True, exist_ok=True)
    kin, tab, cam, prog = kinematic_checks(cfg)
    checks = dict(kin)
    checks.update(gear_checks(cfg))
    lc, loads, det = load_checks(cfg, cam, prog)
    checks.update(lc)
    checks.update({f"shutter_{k}": v for k, v in shutter_optics(cfg).items()})
    report = {"config_hash": cfg.get("_meta", {}).get("hash"), "units": "mm, deg, N, N m",
              "states_deg": prog.states, "segments": _r(prog.segment_table(), 3),
              "crank_turns_per_cycle": _r(prog.crank_to_cam_ratio, 4)}
    if cad_checks:
        from .cad import mech_assembly as MA
        from .cad.cam import cam_report
        cr = cam_report(cfg)
        checks["cam_wall_thickness"] = _chk(min(cr["top_groove_to_gear_root"], cr["bottom_groove_to_gear_root"]) >= 2.5
                                            and cr["web_between_grooves"] >= 3.0, _r(cr, 3), {"wall": 2.5, "web": 3.0})
        checks.update({f"keepout_{k}": v for k, v in keepout_checks(cfg).items()})
        ir = MA.interference_report(cfg)
        checks["interference_3d"] = _chk(ir["pass"], {"worst_mm3": ir["worst_mm3"], "pairs_checked": ir["pairs_checked"],
                                                      "cam_degs": ir["cam_degs"], "interferences": ir["interferences"]},
                                         ir["threshold_mm3"], "CadQuery boolean intersections of neighbouring parts")
        checks["hard_stops"] = hard_stop_check(cfg)
        recs = [MA.check_part(cfg, n) for n in MA.all_parts(cfg)]
        bad = [r["name"] for r in recs if not (r["valid"] and r["solids"] == 1 and r["fits_bed"])]
        checks["parts_valid_single_solid_fit_bed"] = _chk(not bad, {"parts": len(recs), "failing": bad},
                                                          list(cfg.printing.bed))
        report["mass_estimate_g"] = {r["name"]: r["mass_g_est"] for r in recs}
    physical = ["100-cycle crank wear screen", "measured dwell repeatability (+/- deg) at the three detents",
                "measured crank torque", "detent strength / magnet polarity check", "shutter light leak in a dark room",
                "print-fit coupons (clearance, bearing, magnet, rack)"]
    report["physical_tests"] = {k: "PHYSICAL_TEST_REQUIRED" for k in physical}
    report["checks"] = checks
    fails = [k for k, v in checks.items() if v["status"] == "FAIL"]
    report["summary"] = {"pass": sum(v["status"] == "PASS" for v in checks.values()), "fail": len(fails),
                         "info": sum(v["status"] in ("INFO", "DEVIATION") for v in checks.values()),
                         "failed_checks": fails, "status": "PASS" if not fails else "FAIL",
                         "release": "simulated (kinematics + CAD); not physically validated"}
    # motion table CSV (crank resolution 0.33 deg)
    cols = ["crank_deg", "cam_deg", "yaw_deg", "yaw_vel_deg_s", "yaw_acc_deg_s2", "shutter_open", "follower_s",
            "shutter_r", "pressure_main", "pressure_shutter"]
    arr = np.column_stack([tab[c] for c in cols])
    np.savetxt(outdir / "motion_table.csv", arr, delimiter=",", header=",".join(cols), comments="", fmt="%.5f")
    report["files"] = {"motion_table": str(outdir / "motion_table.csv")}
    if plots:
        report["files"]["plots"] = make_plots(cfg, outdir, tab, cam, prog, loads, det)
    if gif:
        report["files"]["gif"] = make_gif(cfg, outdir, cam, prog)
    (outdir / "motion_report.json").write_text(json.dumps(report, indent=1, default=str))
    return report


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="UMBRA MECHANICA kinematic / load simulation")
    ap.add_argument("--config", default="configs/default.yaml")
    ap.add_argument("--out", default="outputs/motion")
    ap.add_argument("--no-cad", action="store_true", help="skip CadQuery based checks (fast)")
    ap.add_argument("--no-gif", action="store_true")
    args = ap.parse_args(argv)
    rep = run(load_config(args.config), args.out, gif=not args.no_gif, cad_checks=not args.no_cad)
    for k, v in rep["checks"].items():
        print(f"{v['status']:9s} {k}")
    print(rep["summary"])
    return 0 if rep["summary"]["status"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
