"""Turntable (platter + hub + pinion), rack slider, spacers and magnet caps."""
from __future__ import annotations

import numpy as np

from ..mechanism import CamGeometry, levels, motion_program, pinion_pitch_radius
from . import M3, Part, box, cyl, hexagon, prism, ring, rounded_rect
from .gears import GearData, gear_solid, rack_outline


def pinion_data(cfg) -> GearData:
    p = cfg.mechanism.pinion
    return GearData(p.module, int(p.teeth), 20.0, p.profile_shift, p.backlash)


def follower_frame(cfg):
    """(u, w): unit travel direction of the roller and the rack-side normal."""
    az = np.radians(float(cfg.mechanism.cam.follower_azimuth_deg))
    u = np.array([np.cos(az), np.sin(az)])
    w = int(cfg.mechanism.pinion.rack_side) * np.array([u[1], -u[0]])     # Rz(-90) u
    return u, w


def rack_pitch_offset(cfg) -> float:
    p = cfg.mechanism.pinion
    return pinion_pitch_radius(cfg) + p.profile_shift * p.module


def pinion_phase(cfg) -> float:
    """Angle of pinion tooth 0 (body frame, yaw 0): a tooth space faces the rack."""
    _, w = follower_frame(cfg)
    return float(np.arctan2(w[1], w[0]) + 0.5 * pinion_data(cfg).angular_pitch)


def slider_extents(cfg) -> dict:
    """Rack / slider extents in slider coordinates (c along travel, roller at c = 0)."""
    pn = cfg.mechanism.pinion
    geo = CamGeometry(cfg)
    s0, s_lo, s_hi = float(geo.follower_s(0.0)), float(geo.main.s.min()), float(geo.main.s.max())
    p = np.pi * pn.module
    k_before = int(np.ceil((s0 - s_lo) / p)) + 2          # teeth beyond the mesh point at min travel
    n_teeth = int(np.ceil((s_hi - s_lo) / p)) + 5
    c_first = -s0 - (n_teeth - 1 - k_before) * p          # centre of the first tooth
    return {"s0": s0, "s_min": s_lo, "s_max": s_hi, "pitch": p, "n_teeth": n_teeth, "c_first": c_first,
            "c_min": c_first - 0.5 * p, "c_max": 6.0, "foot_c0": -5.5, "foot_n0": -5.5}


def turntable(cfg) -> Part:
    mech = cfg.mechanism
    tt, mg, mt, b = mech.turntable, mech.magnet, mech.mount, mech.base
    L = levels(cfg)
    pr = 0.5 * (tt.bearing_od + tt.bearing_fit)
    body = cyl(tt.platter_r, L["platter_bot"], 0.0)
    body = body.union(cyl(tt.boss_r, L["pinion_top"], L["platter_bot"]))
    gear = gear_solid(pinion_data(cfg), L["pinion_bot"], L["pinion_top"], pinion_phase(cfg))
    body = body.union(gear).union(cyl(tt.lower_boss_r, L["hub_bot"], L["pinion_bot"]))
    # tipping limiter ring just above the deck
    z_ring = L["deck_top"] + tt.safety_ring_gap
    body = body.union(ring(53.0, 50.0, z_ring, L["platter_bot"]))
    # hard-stop key on the upper boss, inside the deck thickness
    key = box(tt.boss_r - 0.8, tt.boss_r + 2.5, -2.0, 2.0, L["deck_bot"] + 0.3, L["platter_bot"])
    body = body.union(key.rotate((0, 0, 0), (0, 0, 1), float(tt.stop_key_azimuth_deg)))
    # bearing pockets and the bore for the dead-shaft spacer
    body = body.cut(cyl(pr, L["ubrg_bot"], 0.01))
    body = body.cut(cyl(0.5 * tt.hub_bore, L["hub_bot"] - 0.01, L["ubrg_bot"] + 0.01))
    body = body.cut(cyl(pr, L["hub_bot"] - 0.01, L["lbrg_top"]))
    # magnet pocket (from the top) with a recess for the screw-fastened cap
    az = np.radians(float(mg.body_azimuth_deg))
    mx, my = mg.radius * np.cos(az), mg.radius * np.sin(az)
    z_floor = L["platter_bot"] + mg.platter_skin
    body = body.cut(cyl(0.5 * mg.pocket_d, z_floor, 0.01, mx, my))
    cw, cl = mg.cap_size
    rec = rounded_rect(cw + 0.3, cl + 0.3, 2.0, -mg.cap_t, 0.01)
    rec = rec.rotate((0, 0, 0), (0, 0, 1), float(mg.body_azimuth_deg)).translate((mx, my, 0))
    body = body.cut(rec)
    for sgn in (-1, 1):                              # cap screws (self-tapping pilot)
        sx, sy = mx - sgn * 9.5 * np.sin(az), my + sgn * 9.5 * np.cos(az)
        body = body.cut(cyl(0.5 * M3["tap"], L["platter_bot"] + 0.9, 0.0, sx, sy))
    # sculpture interface: two asymmetric dowel holes + two M3 screws with nut traps below
    for x, y in mt.pin_positions:
        body = body.cut(cyl(0.5 * (mt.pin_diameter + 0.1), -mt.pin_hole_depth, 0.01, x, y))
    for x, y in mt.screw_positions:
        body = body.cut(cyl(0.5 * M3["clear"], L["platter_bot"] - 0.01, 0.01, x, y))
        body = body.cut(hexagon(M3["nut_af"], L["platter_bot"] - 0.01, L["platter_bot"] + M3["nut_h"], x, y))
    # pointer notch on the rim (reads against the JARED / QR / VOGLER marks on the deck)
    notch = prism([(tt.platter_r + 0.1, -1.6), (tt.platter_r + 0.1, 1.6), (tt.platter_r - 1.8, 0.0)],
                  L["platter_bot"] - 0.01, 0.01)
    body = body.cut(notch.rotate((0, 0, 0), (0, 0, 1), float(mech.base.indicator_azimuth_deg)))

    def place(shape, cam_deg, cfg=cfg):
        yaw = float(motion_program(cfg).output_yaw_deg(cam_deg))
        return shape.rotate((0, 0, 0), (0, 0, 1), yaw)

    return Part("turntable", body, [("rx", 180.0)], place,
                print_orientation="platter top face on the bed (hub and pinion upwards)",
                supports="none; 22 mm bridge at the upper bearing-pocket shoulder",
                notes="4 perimeters, 30 % infill; pinion m1.5 z16 x+0.2 integral with the hub", infill=0.45)


def rack_slider(cfg) -> Part:
    """Cam follower slider with the rack; built at cam angle 0 (output yaw of JARED)."""
    import cadquery as cq
    mech = cfg.mechanism
    sl, pn, cam = mech.slider, mech.pinion, mech.cam
    L = levels(cfg)
    ext = slider_extents(cfg)
    s0, n_teeth, c_first = ext["s0"], ext["n_teeth"], ext["c_first"]
    m = pn.module
    off = rack_pitch_offset(cfg)
    ded = 1.25 * m
    out = rack_outline(m, n_teeth, 20.0, pn.backlash, sl.back - off - ded, c_first)
    out = np.column_stack([out[:, 0], out[:, 1] + off])   # pitch line at n = off
    zb, zt = L["slider_bot"], L["slider_top"]
    body = prism(out, zb, zt)
    c_end = float(out[:, 0].max())
    c_min = float(out[:, 0].min())
    body = body.union(box(c_end - 0.01, 6.0, off + ded, sl.back, zb, zt))          # plain bar to the foot
    body = body.union(box(-5.5, 6.0, -5.5, off + ded + 0.01, zb, zt))               # foot carrying the roller
    body = body.union(box(c_min, 6.0, sl.rib_offset, sl.rib_offset + sl.rib_w, zb - sl.rib_h, zb))   # guide rib
    z_roller_top = L["cam_top"] - 0.2
    body = body.union(cyl(2.7, z_roller_top, zb))                                   # spacer boss above the roller
    body = body.cut(cyl(0.5 * M3["tap"], z_roller_top - 0.01, zb + 7.0))            # M3 self-tapping pilot
    # map slider coordinates (c, n) to the fixed frame at cam angle 0
    u, w = follower_frame(cfg)
    ang = float(np.degrees(np.arctan2(u[1], u[0])))
    if u[0] * w[1] - u[1] * w[0] < 0:                     # w = Rz(-90) u  -> mirror n
        body = body.mirror("XZ")
    body = body.rotate((0, 0, 0), (0, 0, 1), ang).translate((s0 * u[0], s0 * u[1], 0.0))

    def place(shape, cam_deg, cfg=cfg, s0=s0, u=u):
        ds = float(CamGeometry(cfg).follower_s(cam_deg)) - s0
        return shape.translate((ds * u[0], ds * u[1], 0.0))

    return Part("rack_slider", body, [("rx", 180.0)], place,
                print_orientation="top face on the bed (guide rib and roller boss upwards)",
                notes="5 perimeters / 100 % infill; roller = 2 x MR63ZZ on an M3x16 button-head screw", infill=1.0)


def roller_stack(cfg):
    """Envelope of the follower roller (hardware, for interference checks), at cam angle 0."""
    L = levels(cfg)
    geo = CamGeometry(cfg)
    u, _ = follower_frame(cfg)
    s0 = float(geo.follower_s(0.0))
    r = 0.5 * cfg.mechanism.cam.roller_d
    return cyl(r, L["cam_top"] - 0.2 - 5.0, L["cam_top"] - 0.2, s0 * u[0], s0 * u[1])


def spacer(cfg, which: str) -> Part:
    tt = cfg.mechanism.turntable
    L = levels(cfg)
    z0, z1 = (L["lbrg_top"], L["ubrg_bot"]) if which == "a" else (L["cbrg_top"], L["lbrg_bot"])
    body = ring(0.5 * tt.spacer_od, 0.5 * (tt.bearing_id + 0.3), z0, z1)
    return Part(f"spacer_{which}", body, [], None, print_orientation="axis vertical",
                notes="100 % infill; clamps between the 608 inner races on the M8 dead shaft", infill=1.0)


def magnet_cap(cfg) -> Part:
    """Screw-fastened retaining cap (countersunk M3), used on the platter and under the deck."""
    import cadquery as cq
    mg = cfg.mechanism.magnet
    cw, cl = mg.cap_size
    body = rounded_rect(cw, cl, 2.0, 0.0, mg.cap_t)
    for sgn in (-1, 1):
        body = body.cut(cyl(0.5 * 3.2, -0.01, mg.cap_t + 0.01, 0.0, sgn * 9.5))
        csk = (cq.Workplane("XY").workplane(offset=mg.cap_t - 1.7).center(0.0, sgn * 9.5)
               .circle(1.6).workplane(offset=1.71).circle(3.3).loft(combine=True))
        body = body.cut(csk)
    return Part("magnet_cap", body, [("rx", 180.0)], None, quantity=4,
                print_orientation="countersunk face on the bed", notes="100 % infill", infill=1.0)
