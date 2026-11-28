"""Base shell, mid plate, deck and the crank train (idler, crank shaft, knob).

All bodies are built in the fixed optical frame (origin on the turntable axis
at the platter top).  Stack levels come from :func:`umbra.mechanism.levels`.
"""
from __future__ import annotations

import numpy as np

from ..config import resolve_path
from ..mechanism import CamGeometry, drive_layout, levels, motion_program
from . import M3, Part, arc_sector, box, cyl, hexagon, prism, ring, rounded_rect, text_cut
from .gears import GearData, gear_solid, mesh_phase

FONT = "assets/fonts/Inter-Bold.otf"


def drive_gears(cfg) -> dict:
    d = cfg.mechanism.drive
    mk = lambda z, x=0.0: GearData(d.module, int(z), d.pressure_angle, x, d.backlash)
    return {"cam": mk(d.cam_teeth), "idler": mk(d.idler_teeth),
            "crank": mk(d.crank_teeth, float(d.get("crank_profile_shift", 0.0)))}


def drive_angles(cfg, cam_deg: float = 0.0) -> dict:
    """Tooth-0 angles (radians) of cam gear, idler and crank pinion at a cam angle."""
    lay, g = drive_layout(cfg), drive_gears(cfg)
    a_cam = np.radians(motion_program(cfg).cam_sense * cam_deg)
    d_i = np.arctan2(lay["idler"][1], lay["idler"][0])
    a_idl = mesh_phase(g["cam"], g["idler"], a_cam, d_i)
    v = lay["crank"] - lay["idler"]
    a_crk = mesh_phase(g["idler"], g["crank"], a_idl, np.arctan2(v[1], v[0]))
    return {"cam": float(a_cam), "idler": float(a_idl), "crank": float(a_crk)}


def follower_guide_section(cfg) -> dict:
    """Dovetail geometry shared by the shutter follower and its floor rails."""
    L = levels(cfg)
    z0 = L["floor_top"] + 0.2
    return {"half_w": 8.0, "z0": z0, "z1": z0 + 5.0, "chamfer": 1.3, "clear": 0.2,
            "rod_z": z0 + 3.2, "x_in": -38.0, "x_out": -82.0}


def base_shell(cfg) -> Part:
    import cadquery as cq
    mech = cfg.mechanism
    b, tt = mech.base, mech.turntable
    L = levels(cfg)
    lay = drive_layout(cfg)
    sx, sy = b.size
    zf, zb, zt = L["floor_top"], L["floor_bot"], L["deck_bot"]
    body = rounded_rect(sx, sy, b.corner_r, zb, zt)
    body = body.cut(rounded_rect(sx - 2 * b.wall, sy - 2 * b.wall, b.corner_r - b.wall, zf, zt + 0.01))
    # dead-shaft boss: carries the inner race of the cam bearing, M8 nut captured from below
    body = body.union(cyl(12.0, zf, L["cam_bot"] - 1.0)).union(cyl(0.5 * tt.spacer_od, zf, L["cbrg_bot"]))
    body = body.cut(cyl(4.2, zb - 0.01, L["cbrg_bot"] + 0.01))
    body = body.cut(hexagon(13.3, zb - 0.01, zb + 6.6))
    # screw posts (M3 x 40 from the deck top into nuts captured under the floor)
    for x, y in b.posts:
        body = body.union(cyl(0.5 * b.post_d, zf, L["mid_bot"], x, y))
        body = body.cut(cyl(0.5 * M3["clear"], zb - 0.01, L["mid_bot"] + 0.01, x, y))
        body = body.cut(hexagon(M3["nut_af"], zb - 0.01, zb + 8.0, x, y))        # nut seat 8 mm up: M3 x 40 reaches it
    # idler pin (double supported: its tip enters the mid plate)
    ix, iy = lay["idler"]
    body = body.union(cyl(6.5, zf, L["cam_bot"] - 0.3, ix, iy)).union(cyl(4.0, zf, L["mid_top"] - 0.2, ix, iy))
    # crank journal: a pin on the floor enters the bore of the crank pinion
    cx, cy = lay["crank"]
    body = body.union(cyl(8.0, zf, L["cam_bot"] - 0.3, cx, cy)).union(cyl(5.0, zf, L["cam_bot"] + 4.5, cx, cy))
    # dovetail rails for the shutter follower (along -X under the cam)
    g = follower_guide_section(cfg)
    hw, ch, cl = g["half_w"] + g["clear"], g["chamfer"], g["clear"]
    for sgn in (1, -1):
        sec = [(sgn * hw, zf - 0.01), (sgn * (hw + 3.8), zf - 0.01), (sgn * (hw + 3.8), g["z1"] + cl),
               (sgn * (hw - ch), g["z1"] + cl), (sgn * hw, g["z1"] + cl - ch)]
        rail = (cq.Workplane("YZ").workplane(offset=g["x_out"]).polyline(sec).close()
                .extrude(g["x_in"] - g["x_out"]))
        body = body.union(rail)
    body = body.cut(cq.Workplane("YZ").workplane(offset=-0.5 * sx - 1.0).center(0.0, g["rod_z"])
                    .circle(2.1).extrude(b.wall + 4.0))
    # LED rail attachment: two M3 screws from below into nuts captured inside
    for y in (-22.0, 22.0):
        body = body.union(cyl(5.0, zf, zf + 4.0, -76.0, y))
        body = body.cut(cyl(0.5 * M3["clear"], zb - 0.01, zf + 4.01, -76.0, y))
        body = body.cut(hexagon(M3["nut_af"], zf + 1.2, zf + 4.01, -76.0, y))
    # feet, indicator window (-X wall) and a finger-safe inspection grille (-Y wall)
    for x in (-56.0, 56.0):
        for y in (-56.0, 56.0):
            body = body.cut(cyl(6.3, zb - 0.01, zb + 0.6, x, y))
    wy0, wy1 = b.window_y
    body = body.cut(box(-0.5 * sx - 1, -0.5 * sx + b.wall + 1, wy0, wy1, L["cam_top"] - 8.5, L["cam_top"] + 0.5))
    for k in range(-4, 5):
        body = body.cut(box(k * 8.0 - 1.5, k * 8.0 + 1.5, -0.5 * sy - 1, -0.5 * sy + b.wall + 1,
                            L["cam_bot"] + 1.0, L["mid_bot"] - 1.0))
    return Part("base_shell", body, [], None,
                print_orientation="floor on the bed, walls up",
                supports="none (dovetail lips are 45 deg; windows bridge <= 24 mm)",
                notes="3 perimeters, 15 % infill; 170 x 170 footprint fits a 180 mm bed with 5 mm margin",
                infill=0.35)


def mid_plate(cfg) -> Part:
    mech = cfg.mechanism
    b, sl, cam = mech.base, mech.slider, mech.cam
    L = levels(cfg)
    lay = drive_layout(cfg)
    geo = CamGeometry(cfg)
    sx, sy = b.size
    gap = 0.4
    body = rounded_rect(sx - 2 * b.wall - 2 * gap, sy - 2 * b.wall - 2 * gap, b.corner_r - b.wall - gap,
                        L["mid_bot"], L["mid_top"])
    body = body.cut(cyl(15.75, L["mid_bot"] - 0.01, L["mid_top"] + 0.01))
    for x, y in b.posts:
        body = body.cut(cyl(0.5 * M3["clear"], L["mid_bot"] - 0.01, L["mid_top"] + 0.01, x, y))
    ix, iy = lay["idler"]
    body = body.cut(cyl(4.15, L["mid_bot"] - 0.01, L["mid_top"] + 0.01, ix, iy))
    cx, cy = lay["crank"]
    body = body.cut(cyl(0.5 * mech.crank.shaft_d + 0.3, L["mid_bot"] - 0.01, L["mid_top"] + 0.01, cx, cy))
    # slot for the follower roller / spacer boss and blind groove for the slider guide rib
    s_min, s_max = float(geo.main.s.min()), float(geo.main.s.max())
    az = float(cam.follower_azimuth_deg)
    slot = box(s_min - 4.2, s_max + 4.2, -3.6, 3.6, L["mid_bot"] - 0.01, L["mid_top"] + 0.01)
    body = body.cut(slot.rotate((0, 0, 0), (0, 0, 1), az))
    from .turntable import slider_extents
    ext = slider_extents(cfg)
    c_min = ext["c_min"] - 1.5
    rs = int(mech.pinion.rack_side)
    n0, n1 = sl.rib_offset - sl.running_clearance, sl.rib_offset + sl.rib_w + sl.running_clearance
    groove = box(s_min + c_min, s_max + ext["c_max"] + 1.5, -rs * n1, -rs * n0, L["mid_top"] - sl.rib_h - 0.3, L["mid_top"] + 0.01)
    body = body.cut(groove.rotate((0, 0, 0), (0, 0, 1), az))
    # inspection slots above the idler / cam mesh (3 mm: finger safe)
    for k in range(-2, 3):
        body = body.cut(box(ix - 9, ix + 9, iy + k * 6.0 - 1.5, iy + k * 6.0 + 1.5,
                            L["mid_bot"] - 0.01, L["mid_top"] + 0.01))
    return Part("mid_plate", body, [], None, print_orientation="flat, guide groove up",
                notes="solid (5 perimeters); separates the rack slider from the rotating cam", infill=1.0)


def deck(cfg) -> Part:
    import cadquery as cq
    mech = cfg.mechanism
    b, tt, mg, sl = mech.base, mech.turntable, mech.magnet, mech.slider
    L = levels(cfg)
    lay = drive_layout(cfg)
    from .turntable import slider_extents
    ext = slider_extents(cfg)
    sx, sy = b.size
    zt, zb = L["deck_top"], L["deck_bot"]
    body = rounded_rect(sx, sy, b.corner_r, zb, zt)
    # hanging posts clamp the mid plate; anti-lift pads sit just above the rack slider
    for x, y in b.posts:
        body = body.union(cyl(0.5 * b.post_d, L["mid_top"], zb, x, y))
    z_pad = L["slider_top"] + 0.5
    az = float(mech.cam.follower_azimuth_deg)
    rs = int(mech.pinion.rack_side)
    s_min, s_max = ext["s_min"], ext["s_max"]
    pad_a = box(s_min + ext["c_min"] - 2, s_max + ext["c_max"] + 2, -rs * 16.4, -rs * (sl.back + 1.0), z_pad, zb)
    pad_b = box(s_min + ext["foot_c0"] - 1, s_max + ext["c_max"] + 2, -rs * ext["foot_n0"] + rs * 0.5,
                -rs * 16.4, z_pad, zb)
    body = body.union(pad_a.rotate((0, 0, 0), (0, 0, 1), az)).union(pad_b.rotate((0, 0, 0), (0, 0, 1), az))
    # magnet bosses under the deck: one per state, opposite the platter magnet
    z_m_top = zt - mg.deck_cover
    z_boss = z_m_top - mg.pocket_depth
    cw, cl = mg.cap_size
    pockets = []
    for state in ("jared", "qr", "vogler"):
        comp = (mg.get("angle_comp_deg", {}) or {}).get(state, 0.0)
        a = float(mg.body_azimuth_deg) + float(cfg.states[state]) + float(comp)
        ar = np.radians(a)
        mx, my = mg.radius * np.cos(ar), mg.radius * np.sin(ar)
        boss = rounded_rect(cw + 6.0, cl + 6.0, 3.0, z_boss, zb).rotate((0, 0, 0), (0, 0, 1), a).translate((mx, my, 0))
        body = body.union(boss)
        pockets.append(cyl(0.5 * mg.pocket_d, z_boss - 0.01, z_m_top, mx, my))
        for sgn in (-1, 1):
            pockets.append(cyl(0.5 * M3["tap"], z_boss - 0.01, zb - 0.6,
                               mx - sgn * 9.5 * np.sin(ar), my + sgn * 9.5 * np.cos(ar)))
    for p in pockets:
        body = body.cut(p)
    # centre hole with the hard-stop relief for the hub key
    body = body.cut(cyl(tt.boss_r + 0.7, zb - 6.0, zt + 0.01))
    key_half = np.degrees(np.arctan2(2.0, tt.boss_r + 2.5)) + 0.8
    y_lo = min(float(cfg.states[k]) for k in ("jared", "vogler", "qr")) - tt.stop_overtravel_deg
    y_hi = max(float(cfg.states[k]) for k in ("jared", "vogler", "qr")) + tt.stop_overtravel_deg
    a0 = tt.stop_key_azimuth_deg + y_lo - key_half
    a1 = tt.stop_key_azimuth_deg + y_hi + key_half
    body = body.cut(arc_sector(tt.boss_r, tt.boss_r + 3.3, a0, a1, zb - 0.01, zt + 0.01))
    # post screws (countersunk M3 x 40), crank shaft bore
    for x, y in b.posts:
        body = body.cut(cyl(0.5 * M3["clear"], L["mid_top"] - 0.01, zt + 0.01, x, y))
        csk = (cq.Workplane("XY").workplane(offset=zt - 1.7).center(x, y).circle(1.7)
               .workplane(offset=1.71).circle(3.3).loft(combine=True))
        body = body.cut(csk)
    cx, cy = lay["crank"]
    body = body.cut(cyl(0.5 * mech.crank.shaft_d + 0.3, zb - 0.01, zt + 0.01, cx, cy))
    # finger-safe inspection slots above the idler / cam mesh
    ix, iy = lay["idler"]
    for k in range(-2, 3):
        body = body.cut(box(ix - 9, ix + 9, iy + k * 6.0 - 1.5, iy + k * 6.0 + 1.5, zb - 0.01, zt + 0.01))
    # state marks (the platter rim notch points at them), angle ticks, branding
    font = str(resolve_path(FONT))
    r0 = tt.platter_r + 1.5
    for k, a in enumerate(np.arange(0.0, 90.0 + 1e-6, 15.0)):
        ang = b.indicator_azimuth_deg + a
        ln = 5.0 if abs(a % 45.0) < 1e-6 else 2.5
        tick = box(r0, r0 + ln, -0.4, 0.4, zt - 0.6, zt + 0.01).rotate((0, 0, 0), (0, 0, 1), ang)
        body = body.cut(tick)
    for label, state in (("J", "jared"), ("QR", "qr"), ("V", "vogler")):
        ang = b.indicator_azimuth_deg + float(cfg.states[state])
        r = r0 + 9.0
        body = text_cut(body, label, 5.0, 0.6, r * np.cos(np.radians(ang)), r * np.sin(np.radians(ang)),
                        zt, ang - 90.0, font)
    # forward-cranking arrow around the knob (knob turns the same way as the cam)
    sense = motion_program(cfg).cam_sense
    ra = 0.5 * mech.crank.knob_d + 4.5
    a_mid = np.degrees(np.arctan2(-cy, -cx))                      # side facing the turntable
    arc = arc_sector(ra - 0.5, ra + 0.5, a_mid - 55.0, a_mid + 55.0, zt - 0.6, zt + 0.01).translate((cx, cy, 0))
    a_tip = np.radians(a_mid + sense * 55.0)
    t_dir = sense * np.array([-np.sin(a_tip), np.cos(a_tip)])
    r_dir = np.array([np.cos(a_tip), np.sin(a_tip)])
    c0 = np.array([cx, cy]) + ra * r_dir
    head = prism([c0 + 2.0 * r_dir, c0 - 2.0 * r_dir, c0 + 3.5 * t_dir], zt - 0.6, zt + 0.01)
    body = body.cut(arc).cut(head)
    body = text_cut(body, "UMBRA", 7.0, 0.6, 24.0, 72.0, zt, 0.0, font)
    body = text_cut(body, "JV", 7.0, 0.6, 52.0, -71.0, zt, 0.0, font)
    return Part("deck", body, [("rx", 180.0)], None,
                print_orientation="top face on the bed (posts, pads and magnet bosses upwards)",
                notes="4 perimeters, 20 % infill; engraving prints in the first 3 layers", infill=0.5)


def idler_gear(cfg) -> Part:
    L = levels(cfg)
    lay, g = drive_layout(cfg), drive_gears(cfg)
    fw = cfg.mechanism.drive.face_width
    z0 = L["cam_bot"]
    body = gear_solid(g["idler"], z0, z0 + fw).union(cyl(6.0, z0 + fw, L["mid_bot"] - 0.3))
    body = body.cut(cyl(4.15, z0 - 0.01, L["mid_bot"]))

    def place(shape, cam_deg, cfg=cfg, lay=lay):
        a = np.degrees(drive_angles(cfg, cam_deg)["idler"])
        return shape.rotate((0, 0, 0), (0, 0, 1), a).translate((lay["idler"][0], lay["idler"][1], 0))

    return Part("idler_gear", body, [], place, print_orientation="gear face on the bed, hub up",
                notes="5 perimeters, 40 % infill; runs on the printed 8 mm pin of the base", infill=0.7)


def crank_shaft(cfg) -> Part:
    """Crank pinion with integral shaft (square drive for the knob)."""
    mech = cfg.mechanism
    L = levels(cfg)
    lay, g = drive_layout(cfg), drive_gears(cfg)
    fw, d = mech.drive.face_width, mech.crank.shaft_d
    z0 = L["cam_bot"]
    z_top = L["deck_top"] + 1.0
    body = gear_solid(g["crank"], z0, z0 + fw).union(cyl(0.5 * d, z0 + fw, z_top))
    # retaining collar under the mid plate (45 deg underside so it prints without support)
    import cadquery as cq
    zc = L["mid_bot"] - 0.4
    collar = (cq.Workplane("XY").workplane(offset=zc - 4.5).circle(0.5 * d).workplane(offset=2.0)
              .circle(0.5 * d + 2.0).loft(combine=True)).union(cyl(0.5 * d + 2.0, zc - 2.5, zc))
    body = body.union(collar)
    body = body.union(box(-3.5, 3.5, -3.5, 3.5, z_top, z_top + 8.0))            # square drive
    body = body.cut(cyl(5.2, z0 - 0.01, z0 + 5.0))                               # bore for the floor pin
    body = body.cut(cyl(0.5 * M3["tap"], z_top - 4.0, z_top + 8.01))             # knob retaining screw

    def place(shape, cam_deg, cfg=cfg, lay=lay):
        a = np.degrees(drive_angles(cfg, cam_deg)["crank"])
        return shape.rotate((0, 0, 0), (0, 0, 1), a).translate((lay["crank"][0], lay["crank"][1], 0))

    return Part("crank_shaft", body, [], place, print_orientation="pinion on the bed, shaft vertical",
                notes="5 perimeters, 100 % infill; m1.5 z12 x+0.35 pinion", infill=1.0)


def crank_knob(cfg) -> Part:
    import cadquery as cq
    mech = cfg.mechanism
    ck = mech.crank
    L = levels(cfg)
    lay = drive_layout(cfg)
    z0 = L["deck_top"] + 1.5
    r = 0.5 * ck.knob_d
    body = cyl(r, z0, z0 + ck.knob_h)
    for k in range(30):                                   # straight knurl
        a = np.radians(k * 12.0)
        body = body.cut(cyl(1.0, z0 - 0.01, z0 + ck.knob_h + 0.01, (r + 0.35) * np.cos(a), (r + 0.35) * np.sin(a)))
    pin = cyl(0.5 * ck.pin_d, z0 + ck.knob_h, z0 + ck.knob_h + ck.pin_h, ck.pin_r, 0.0)
    body = body.union(pin.faces(">Z").edges().fillet(1.5))
    body = body.cut(box(-3.7, 3.7, -3.7, 3.7, z0 - 0.01, z0 + 7.5))                 # square socket
    body = body.cut(cyl(0.5 * M3["clear"], z0, z0 + ck.knob_h + 0.01))
    body = body.cut(cyl(0.5 * M3["head_d"] + 0.2, z0 + ck.knob_h - 3.4, z0 + ck.knob_h + 0.01))
    body = body.cut(box(-0.4, 0.4, r - 4.0, r + 1.0, z0 + ck.knob_h - 0.6, z0 + ck.knob_h + 0.01))   # index mark

    def place(shape, cam_deg, cfg=cfg, lay=lay):
        a = np.degrees(drive_angles(cfg, cam_deg)["crank"])
        return shape.rotate((0, 0, 0), (0, 0, 1), a).translate((lay["crank"][0], lay["crank"][1], 0))

    return Part("crank_knob", body, [], place, print_orientation="socket face on the bed, finger pin up",
                notes="3 perimeters, 20 % infill; M3 x 12 cap screw into the shaft", infill=0.5)
