"""Face cam disc: gear rim, top (turntable) groove, bottom (shutter) groove.

Local frame = rotating cam frame, bottom face on z = 0 (print orientation:
bottom face on the bed).  Groove walls are the swept roller envelope of the
pitch curves from :class:`umbra.mechanism.CamGeometry` (roller radius plus
clearance, plus the dwell relief), built as periodic splines.
"""
from __future__ import annotations

import numpy as np

from ..mechanism import CamGeometry, levels, motion_program
from .gears import GearData, gear_solid


def cam_gear_data(cfg) -> GearData:
    d = cfg.mechanism.drive
    return GearData(d.module, int(d.cam_teeth), d.pressure_angle, 0.0, d.backlash)


def _closed_spline_solid(pts: np.ndarray, z0: float, height: float, step: int = 1):
    import cadquery as cq
    p = [tuple(map(float, q)) for q in pts[::step]]
    wp = cq.Workplane("XY").workplane(offset=z0).spline(p, periodic=True).close()
    return wp.extrude(height)


def groove_band(curve, z0: float, depth: float, step: int = 3):
    """Solid of a groove (region between the inner and outer wall) from z0 to z0 + depth."""
    inner, outer = curve.walls()
    return _closed_spline_solid(outer, z0, depth, step).cut(_closed_spline_solid(inner, z0, depth, step))


def indicator_marks(cfg, prog, r_band: float, z0: float, h: float):
    """Recesses on the smooth rim band, read through the wall window.

    A shallow arc marks each shutter-open window; 1 / 2 / 3 deeper slots at the
    dwell centre identify JARED / VOGLER / QR.
    """
    import cadquery as cq
    cam = cfg.mechanism.cam
    az, sense = float(cam.indicator_azimuth_deg), prog.cam_sense
    cut = None

    def add(shape):
        nonlocal cut
        cut = shape if cut is None else cut.union(shape)

    def arc_recess(a0: float, a1: float, depth: float, zz0: float, hh: float):
        n = max(3, int(abs(a1 - a0) / 2.0) + 1)
        ang = np.radians(np.linspace(a0, a1, n))
        ro, ri = r_band + 1.0, r_band - depth
        pts = [(ro * np.cos(a), ro * np.sin(a)) for a in ang] + [(ri * np.cos(a), ri * np.sin(a)) for a in ang[::-1]]
        return cq.Workplane("XY").workplane(offset=zz0).polyline(pts).close().extrude(hh)

    for count, state in ((1, "jared"), (2, "vogler"), (3, "qr")):
        seg = next(d for d in prog.dwells if d.name == f"dwell_{state}")
        a, b = prog.open_window(seg)
        # cam-frame angle of the rim point that sits at the window azimuth at cam angle phi
        f = lambda phi: az - sense * phi
        add(arc_recess(f(a), f(b), 0.6, z0 + 0.25 * h, 0.5 * h))
        centre = f(0.5 * (a + b))
        for k in range(count):
            off = (k - 0.5 * (count - 1)) * 4.0
            add(arc_recess(centre + off - 0.8, centre + off + 0.8, 1.4, z0, h))
    return cut


def cam_disc(cfg):
    """The cam disc in the cam frame, bottom face at z = 0."""
    import cadquery as cq
    mech = cfg.mechanism
    cam, drv, tt = mech.cam, mech.drive, mech.turntable
    L = levels(cfg)
    prog = motion_program(cfg)
    geo = CamGeometry(cfg, prog)
    gd = cam_gear_data(cfg)
    T, fw = float(cam.thickness), float(drv.face_width)
    r_band = gd.root_r - 0.4
    body = gear_solid(gd, 0.0, fw)
    body = body.union(cq.Workplane("XY").workplane(offset=fw).circle(r_band).extrude(T - fw))
    # grooves
    body = body.cut(groove_band(geo.main, T - cam.groove_depth, cam.groove_depth + 0.01))
    body = body.cut(groove_band(geo.shutter, -0.01, cam.shutter_groove_depth + 0.01))
    # centre: recess for the turntable hub, bearing pocket from below, spacer bore
    body = body.cut(cq.Workplane("XY").workplane(offset=T - cam.centre_recess_depth)
                    .circle(cam.centre_recess_r).extrude(cam.centre_recess_depth + 0.01))
    pocket_h = L["cbrg_top"] - L["cam_bot"]
    body = body.cut(cq.Workplane("XY").workplane(offset=-0.01)
                    .circle(0.5 * (tt.bearing_od + tt.bearing_fit)).extrude(pocket_h + 0.01))
    body = body.cut(cq.Workplane("XY").circle(0.5 * tt.hub_bore).extrude(T))
    marks = indicator_marks(cfg, prog, r_band, fw + 0.8, T - fw - 1.6)
    if marks is not None:
        body = body.cut(marks)
    # home dot on the top face (cam angle 0 at the follower azimuth)
    az0 = np.radians(float(cam.follower_azimuth_deg))
    body = body.cut(cq.Workplane("XY").workplane(offset=T - 0.6)
                    .center(22.0 * np.cos(az0), 22.0 * np.sin(az0)).circle(1.2).extrude(0.7))
    return body


def cam_placement(cfg, cam_deg: float = 0.0) -> tuple[float, tuple[float, float, float]]:
    """(rotation about Z [deg], translation) of the cam frame in the fixed frame."""
    prog = motion_program(cfg)
    return prog.cam_sense * float(cam_deg), (0.0, 0.0, levels(cfg)["cam_bot"])


def cam_report(cfg) -> dict:
    """Wall thickness / web checks of the cam body."""
    mech = cfg.mechanism
    cam = mech.cam
    geo = CamGeometry(cfg)
    gd = cam_gear_data(cfg)
    inner, outer = geo.main.walls()
    s_in, s_out = geo.shutter.walls()
    return {
        "top_groove_to_centre_recess": float(np.linalg.norm(inner, axis=1).min() - cam.centre_recess_r),
        "top_groove_to_gear_root": float(gd.root_r - np.linalg.norm(outer, axis=1).max()),
        "bottom_groove_to_gear_root": float(gd.root_r - np.linalg.norm(s_out, axis=1).max()),
        "bottom_groove_to_bearing_pocket": float(np.linalg.norm(s_in, axis=1).min()
                                                 - 0.5 * mech.turntable.bearing_od),
        "web_between_grooves": float(cam.thickness - cam.groove_depth - cam.shutter_groove_depth),
        "gear_tip_r": gd.tip_r, "gear_root_r": gd.root_r,
    }
