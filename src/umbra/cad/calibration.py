"""FDM calibration coupons for the mechanism fits (CLAUDE.md section 5).

Print these first, pick the best fit of every feature and write the result
back into ``configs/mechanism.yaml`` (keys named in each coupon's notes).
Variants are identified by 1..N notches cut next to them.
"""
from __future__ import annotations

import numpy as np

from . import M3, Part, box, cyl, hexagon, prism
from .gears import GearData, gear_solid, rack_outline

CLEARANCES = (0.15, 0.20, 0.25, 0.30, 0.35)


def _notches(body, x, y0, count, z1, pitch=2.2):
    for k in range(count):
        body = body.cut(box(x + k * pitch - 0.5, x + k * pitch + 0.5, y0 - 0.01, y0 + 1.6, z1 - 0.8, z1 + 0.01))
    return body


def clearance_plate(cfg) -> Part:
    """Round holes and slots with 0.15 .. 0.35 mm running clearance per side for an 8 mm plug."""
    n, pitch, t = len(CLEARANCES), 15.0, 6.0
    body = box(0, n * pitch + 4, 0, 36, 0, t)
    for i, c in enumerate(CLEARANCES):
        x = 9.5 + i * pitch
        body = body.cut(cyl(4.0 + c, -0.01, t + 0.01, x, 26.0))
        body = body.cut(box(x - 4.0 - c, x + 4.0 + c, 6.0, 18.0, -0.01, t + 0.01))
        body = _notches(body, x - 4.0, 0.0, i + 1, t)
    return Part("coupon_clearance_plate", body, [], None, print_orientation="flat",
                notes="sets slider.running_clearance and the bushing fits; notches 1..5 = 0.15..0.35 mm per side",
                infill=0.5)


def clearance_plug(cfg) -> Part:
    """8 mm round pin on an 8 x 6 mm tongue: test piece for the clearance plate."""
    body = box(-4.0, 4.0, 0, 26, 0, 6.0).union(cyl(4.0, 0, 16.0, 0, 34.0)).union(box(-4.0, 4.0, 26, 34, 0, 3.0))
    return Part("coupon_clearance_plug", body, [], None, print_orientation="flat, pin vertical",
                notes="slide the tongue through the slots and the pin through the holes", infill=1.0)


def bearing_coupon(cfg) -> Part:
    """608 pockets 22.0 / 22.1 / 22.2 mm and M8 shaft holes 8.2 / 8.3 / 8.4 mm."""
    tt = cfg.mechanism.turntable
    t = 9.0
    body = box(0, 96, 0, 34, 0, t)
    for i, fit in enumerate((0.0, 0.1, 0.2)):
        x = 17.0 + i * 31.0
        body = body.cut(cyl(0.5 * (tt.bearing_od + fit), t - tt.bearing_w, t + 0.01, x, 19.0))
        body = body.cut(cyl(4.1 + 0.05 * i, -0.01, t, x, 19.0))
        body = _notches(body, x - 3.0, 0.0, i + 1, t)
    return Part("coupon_bearing", body, [], None, print_orientation="flat, pockets up",
                notes="sets turntable.bearing_fit (0.0/0.1/0.2) and the M8 shaft hole (8.2/8.3/8.4)", infill=0.4)


def magnet_coupon(cfg) -> Part:
    """Magnet cavities 12.9 / 13.0 / 13.1 mm x 3.4 deep over a 0.8 mm skin, plus the cap seat."""
    mg = cfg.mechanism.magnet
    t = mg.platter_skin + mg.pocket_depth + mg.cap_t
    body = box(0, 66, 0, 34, 0, t)
    for i, d in enumerate((12.9, 13.0, 13.1)):
        x = 12.0 + i * 21.0
        body = body.cut(cyl(0.5 * d, mg.platter_skin, t + 0.01, x, 19.0))
        body = body.cut(box(x - 6.65, x + 6.65, 19.0 - 13.15, 19.0 + 13.15, t - mg.cap_t, t + 0.01))
        for s in (-1, 1):
            body = body.cut(cyl(0.5 * M3["tap"], 0.6, t, x, 19.0 + s * 9.5))
        body = _notches(body, x - 3.0, 0.0, i + 1, t - mg.cap_t - 0.01)
    return Part("coupon_magnet", body, [], None, print_orientation="flat, cavities up",
                notes="sets magnet.pocket_d; also checks the 0.8 mm skin and the cap seat / screws", infill=0.5)


def fastener_coupon(cfg) -> Part:
    """M3 clearance, self-tapping pilots, nut traps and the M8 nut pocket."""
    t = 8.0
    body = box(0, 70, 0, 26, 0, t)
    for i, d in enumerate((3.2, 3.4, 3.6)):                       # clearance
        body = body.cut(cyl(0.5 * d, -0.01, t + 0.01, 7.0 + i * 8.0, 19.0))
    for i, d in enumerate((2.4, 2.6, 2.8)):                       # self-tap pilots
        body = body.cut(cyl(0.5 * d, 1.0, t + 0.01, 7.0 + i * 8.0, 8.0))
    for i, af in enumerate((5.5, 5.7, 5.9)):                      # M3 nut traps
        x = 34.0 + i * 9.0
        body = body.cut(hexagon(af, t - 2.6, t + 0.01, x, 19.0)).cut(cyl(1.7, -0.01, t, x, 19.0))
    for i, af in enumerate((13.2, 13.4)):                         # M8 nut pocket
        x = 39.0 + i * 18.0
        body = body.cut(hexagon(af, t - 5.0, t + 0.01, x, 7.5)) if i == 0 else body
    body = body.cut(hexagon(13.4, t - 5.0, t + 0.01, 60.0, 9.0))
    return Part("coupon_fasteners", body, [], None, print_orientation="flat",
                notes="M3 clearance 3.2/3.4/3.6, pilots 2.4/2.6/2.8, nut traps 5.5/5.7/5.9 AF, M8 nut 13.2/13.4 AF",
                infill=0.5)


def rack_coupon_bed(cfg) -> Part:
    """Bed with an 8 mm pin and a guide wall: checks rack/pinion engagement and backlash."""
    pn = cfg.mechanism.pinion
    off = 0.5 * pn.module * pn.teeth + pn.profile_shift * pn.module
    back = off + 1.25 * pn.module + 5.0                 # rack back face
    c = cfg.mechanism.slider.running_clearance
    body = box(-32, 32, -18, back + 5.0, 0, 3.0)
    body = body.union(cyl(4.0, 3.0, 10.0, 0, 0))
    body = body.union(box(-32, 32, back + c, back + 5.0, 3.0, 10.0))          # guide wall behind the rack
    return Part("coupon_rack_bed", body, [], None, print_orientation="flat",
                notes="pinion on the pin, rack between pinion and wall: must roll freely with ~0.1 mm backlash",
                infill=0.5)


def rack_coupon_rack(cfg) -> Part:
    pn = cfg.mechanism.pinion
    off = 0.5 * pn.module * pn.teeth + pn.profile_shift * pn.module
    out = rack_outline(pn.module, 9, 20.0, pn.backlash, 5.0, -4 * np.pi * pn.module)
    body = prism(np.column_stack([out[:, 0], out[:, 1] + off]), 0, 6.0)
    return Part("coupon_rack", body, [], None, print_orientation="flat", notes="m1.5 rack sample, 9 teeth",
                infill=1.0)


def rack_coupon_pinion(cfg) -> Part:
    pn = cfg.mechanism.pinion
    data = GearData(pn.module, int(pn.teeth), 20.0, pn.profile_shift, pn.backlash)
    body = gear_solid(data, 0.0, 6.0).cut(cyl(4.15, -0.01, 6.01))
    body = body.cut(cyl(1.0, 3.0, 6.01, 7.0, 0.0))                             # index dot
    return Part("coupon_pinion", body, [], None, print_orientation="flat",
                notes="m1.5 z16 x+0.2 pinion sample (same profile as the turntable hub)", infill=1.0)


def all_coupons(cfg) -> list[Part]:
    return [clearance_plate(cfg), clearance_plug(cfg), bearing_coupon(cfg), magnet_coupon(cfg),
            fastener_coupon(cfg), rack_coupon_bed(cfg), rack_coupon_rack(cfg), rack_coupon_pinion(cfg)]
