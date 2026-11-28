"""Mechanical light shutter: cam follower, push rod linkage, vane shaft and vane.

Chain: bottom cam groove -> dovetail follower (translates along -X under the
cam) -> M3 threaded push rod along the LED rail -> barrel trunnion on the
crank arm of a vertical torsion shaft -> vane swinging across the snoot
opening 1.5 mm in front of it.  Bodies are built in the fixed frame with the
shutter CLOSED unless noted; ``shutter_state`` gives the kinematics.
"""
from __future__ import annotations

import numpy as np

from ..mechanism import CamGeometry, levels
from . import M3, Part, box, cyl, cyl_x, hexagon, prism, ring
from .base import follower_guide_section


def led_point(cfg) -> np.ndarray:
    return np.array([-float(cfg.optics.source_distance), 0.0, float(cfg.mechanism.led_height_above_platter)])


def shutter_geometry(cfg) -> dict:
    """Static geometry of the shutter linkage (fixed frame, nominal LED distance).

    The vane plate is perpendicular to its arm.  The shaft axis sits ``vane_r``
    from the closed vane centre (which is on the optical axis) at lateral
    offset ``post_y``; the plate plane is pushed forward until its closest
    point stays ``vane_gap`` clear of the snoot face over the whole swing.
    """
    sh, li, cam = cfg.mechanism.shutter, cfg.mechanism.lighting, cfg.mechanism.cam
    led = led_point(cfg)
    x_ap = led[0] + li.aperture_ahead                  # aperture plane
    x_face = x_ap + li.snoot_ahead                     # snoot front face
    rho, py, hw, t = float(sh.vane_r), float(sh.post_y), 0.5 * sh.vane_w, float(sh.vane_t)
    swing = float(np.degrees(2 * np.arcsin(0.5 * cam.shutter_travel / sh.crank_r)))
    a_closed = 180.0 + np.degrees(np.arcsin(py / rho))            # arm direction post -> vane, closed
    a_open = a_closed - swing

    def back_edge_min_x(a_deg):                        # lowest x of the plate for a post at x = 0
        a = np.radians(a_deg)
        d, n = np.array([np.cos(a), np.sin(a)]), np.array([-np.sin(a), np.cos(a)])
        return min((rho + s * 0.5 * t) * d[0] + e * hw * n[0] for s in (-1, 1) for e in (-1, 1))

    x_min_rel = min(back_edge_min_x(a) for a in np.linspace(a_open, a_closed, 31))
    px = x_face + sh.vane_gap - x_min_rel
    post = np.array([px, py])
    c_closed = post + rho * np.array([np.cos(np.radians(a_closed)), np.sin(np.radians(a_closed))])
    c_open = post + rho * np.array([np.cos(np.radians(a_open)), np.sin(np.radians(a_open))])
    g = follower_guide_section(cfg)
    z_p0, z_p1 = led[2] + sh.vane_z[0], led[2] + sh.vane_z[1]
    return {"led": led, "x_aperture": x_ap, "x_face": x_face, "post": post, "vane_r": rho,
            "vane_angle_closed": float(a_closed), "vane_angle_open": float(a_open), "swing_deg": swing,
            "vane_centre_closed": c_closed, "vane_centre_open": c_open,
            "crank_mid_deg": 270.0, "rod_z_base": g["rod_z"], "rod_z_mast": levels(cfg)["table"] + 4.5 + 7.0,
            "z_vane0": z_p0, "z_vane1": z_p1, "hub_z0": z_p0 - 4.0, "hub_z1": z_p0 + 6.0,
            "x_rod0": -(cam.shutter_r_open - cam.shutter_travel) - 20.0}


def rod_z(cfg, x) -> float:
    """Height of the push rod axis at x (straight between the follower block and the trunnion)."""
    g = shutter_geometry(cfg)
    t = np.clip((g["x_rod0"] - x) / (g["x_rod0"] - g["post"][0]), 0.0, 1.0)
    return float(g["rod_z_base"] + t * (g["rod_z_mast"] - g["rod_z_base"]))


def shutter_state(cfg, cam_deg: float = 0.0) -> dict:
    """Follower position, rod shift and vane rotation at a cam angle."""
    cam, sh = cfg.mechanism.cam, cfg.mechanism.shutter
    geo = CamGeometry(cfg)
    r = float(geo.shutter_r(cam_deg))
    r_closed = cam.shutter_r_open - cam.shutter_travel
    dx = -(r - r_closed)                               # rod shift from the closed position (towards -X)
    half = 0.5 * cam.shutter_travel
    psi_closed = np.degrees(np.arcsin(half / sh.crank_r))
    psi = np.degrees(np.arcsin(np.clip((half + dx) / sh.crank_r, -1, 1)))
    return {"follower_r": r, "rod_dx": dx, "vane_rot_deg": float(psi - psi_closed),
            "open_fraction": float((r - r_closed) / cam.shutter_travel)}


def shutter_follower(cfg) -> Part:
    """Dovetail slider under the cam (built with the shutter closed)."""
    import cadquery as cq
    cam = cfg.mechanism.cam
    L = levels(cfg)
    g = follower_guide_section(cfg)
    az = np.radians(float(cam.shutter_azimuth_deg))
    r_closed = cam.shutter_r_open - cam.shutter_travel
    hw, ch, z0, z1 = g["half_w"], g["chamfer"], g["z0"], g["z1"]
    sec = [(-hw, z0), (hw, z0), (hw, z1 - ch), (hw - ch, z1), (-(hw - ch), z1), (-hw, z1 - ch)]
    x_pin = -r_closed
    x_out, x_in = x_pin - 27.6, x_pin + 8.0
    body = cq.Workplane("YZ").workplane(offset=x_out).polyline(sec).close().extrude(x_in - x_out)
    # roller pin: 1 x MR63ZZ on an M3 x 8 button-head screw (boss keeps the bearing off the plate)
    z_brg = z1 + 0.5
    body = body.union(cyl(2.7, z1, z_brg, x_pin, 0.0))
    body = body.cut(cyl(0.5 * M3["tap"], z0 - 0.01, z_brg + 0.01, x_pin, 0.0))
    # end block outside the cam radius with a captured M3 nut for the threaded push rod
    zr = z0 + 3.2
    xb0, xb1 = x_out, x_out + 8.0
    body = body.union(box(xb0, xb1, -6.5, 6.5, z0, z0 + 7.5))
    body = body.cut(cq.Workplane("YZ").workplane(offset=xb0 - 0.01).center(0.0, zr).circle(1.7).extrude(12.0))
    body = body.cut(box(xb0 + 2.6, xb0 + 5.4, -2.9, 2.9, zr - 3.3, z0 + 7.51))            # nut slot from the top
    if abs(np.degrees(az) - 180.0) > 1e-6:
        body = body.rotate((0, 0, 0), (0, 0, 1), float(np.degrees(az) - 180.0))

    def place(shape, cam_deg, cfg=cfg, az=az):
        dx = shutter_state(cfg, cam_deg)["rod_dx"]
        return shape.translate((-dx * np.cos(az), -dx * np.sin(az), 0.0))

    return Part("shutter_follower", body, [], place, print_orientation="flat face on the bed",
                notes="100 % infill; M3 nut captured in the end block for the push rod", infill=1.0)


def push_rod(cfg):
    """M3 threaded rod envelope (hardware), shutter closed: follower block -> trunnion."""
    import cadquery as cq
    g = shutter_geometry(cfg)
    p0 = np.array([g["x_rod0"] - 6.0, 0.0, g["rod_z_base"]])
    half = 0.5 * cfg.mechanism.cam.shutter_travel
    p1 = np.array([g["post"][0] + half - 16.0, g["post"][1] - cfg.mechanism.shutter.crank_r, g["rod_z_mast"]])
    v = p1 - p0
    ln = float(np.linalg.norm(v))
    solid = cq.Solid.makeCylinder(1.5, ln, cq.Vector(*p0), cq.Vector(*(v / ln)))
    return cq.Workplane("XY").newObject([solid])


def vane_shaft(cfg) -> Part:
    """Vertical torsion shaft with integral crank arm (built closed)."""
    sh = cfg.mechanism.shutter
    g = shutter_geometry(cfg)
    L = levels(cfg)
    px, py = g["post"]
    z_bot, z_top = L["table"] + 4.5, g["hub_z1"]
    r = 3.95
    body = cyl(r, z_bot, z_top)
    a_pin = g["crank_mid_deg"] + np.degrees(np.arcsin(0.5 * cfg.mechanism.cam.shutter_travel / sh.crank_r))
    arm = box(-3.4, sh.crank_r + 4.5, -3.4, 3.4, z_bot, z_bot + 3.5)
    arm = arm.cut(cyl(3.1, z_bot - 0.01, z_bot + 3.51, sh.crank_r, 0.0))
    body = body.union(arm.rotate((0, 0, 0), (0, 0, 1), float(a_pin)))
    # full-length flat: print face and anti-rotation flat for the vane hub clamp
    flat_dir = a_pin + 90.0        # flat normal is perpendicular to the crank arm (print face)
    cutter = box(3.4, 6.0, -8.0, 8.0, z_bot - 0.01, z_top + 0.01).rotate((0, 0, 0), (0, 0, 1), float(flat_dir))
    body = body.cut(cutter).translate((px, py, 0.0))

    def place(shape, cam_deg, cfg=cfg, px=px, py=py):
        rot = shutter_state(cfg, cam_deg)["vane_rot_deg"]
        return shape.rotate((px, py, 0), (px, py, 1), rot)

    return Part("vane_shaft", body, [("ry", 90.0), ("rx", float(-flat_dir))], place,
                print_orientation="lying on its flat, crank arm in the bed plane",
                notes="100 % infill, 4 perimeters", infill=1.0)


def vane(cfg) -> Part:
    """Shutter vane with arm and clamp hub (built closed; plate perpendicular to the arm)."""
    sh = cfg.mechanism.shutter
    g = shutter_geometry(cfg)
    px, py = g["post"]
    rho, hw, t = g["vane_r"], 0.5 * sh.vane_w, sh.vane_t
    z0, z1, hz0, hz1 = g["z_vane0"], g["z_vane1"], g["hub_z0"], g["hub_z1"]
    # local frame: +x from the shaft axis towards the vane
    body = box(rho - 0.5 * t, rho + 0.5 * t, -hw, hw, z0, z1)
    body = body.union(box(0.0, rho, -3.0, 3.0, z0, z0 + 3.0))                         # arm
    body = body.union(prism([(rho - 14.0, 3.0), (rho, hw), (rho, -hw), (rho - 14.0, -3.0)], z0, z0 + 3.0))
    body = body.union(cyl(7.5, hz0, hz1)).union(box(-12.0, 0.0, -4.0, 4.0, hz0, hz1))  # hub + screw boss
    # flare from the arm section to the hub so the hub prints without support (arm vertical in print)
    import cadquery as cq
    flare = (cq.Workplane("YZ").workplane(offset=5.0).center(0.0, 0.5 * (hz0 + hz1)).rect(15.0, hz1 - hz0)
             .workplane(offset=13.0).center(0.0, z0 + 1.5 - 0.5 * (hz0 + hz1)).rect(6.0, 3.0).loft(combine=True))
    body = body.union(flare)
    body = body.cut(cyl(4.1, hz0 - 0.01, hz1 + 0.01))
    body = body.cut(cyl_x(0.5 * M3["tap"], -12.01, -3.0, 0.0, 0.5 * (hz0 + hz1)))      # M3 set screw on the flat
    a_c = g["vane_angle_closed"]
    body = body.rotate((0, 0, 0), (0, 0, 1), a_c).translate((px, py, 0.0))

    def place(shape, cam_deg, cfg=cfg, px=px, py=py):
        rot = shutter_state(cfg, cam_deg)["vane_rot_deg"]
        return shape.rotate((px, py, 0), (px, py, 1), rot)

    return Part("shutter_vane", body, [("rz", -a_c), ("ry", 90.0)], place,
                print_orientation="vane plate flat on the bed, arm and hub upwards",
                supports="none (hub bore is an 8 mm horizontal hole)",
                notes="3 perimeters; optional aluminium tape on the LED-facing side (labelled option)", infill=0.6)


def rod_trunnion(cfg) -> Part:
    """Barrel that pivots in the crank arm; the push rod passes through and is set with two M3 nuts."""
    import cadquery as cq
    body = cyl(2.95, 0.0, 3.8).union(cyl(4.5, 3.8, 10.5))
    body = body.cut(cq.Workplane("YZ").workplane(offset=-6.0).center(0.0, 7.0).circle(1.7).extrude(12.0))
    return Part("rod_trunnion", body, [("rx", 180.0)], None, print_orientation="head on the bed, journal up",
                notes="100 % infill", infill=1.0)
