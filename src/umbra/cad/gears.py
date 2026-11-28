"""Involute spur gears and racks (real involute flanks, profile shift, backlash).

Conventions: module m [mm], z teeth, pressure angle alpha, profile shift x.
pitch radius r = m z / 2, base radius rb = r cos(alpha), tip radius
ra = r + m (1 + x), root radius rf = r - m (1.25 - x).  Circular tooth
thickness on the pitch circle s = m (pi / 2 + 2 x tan(alpha)) - backlash / 2
(each gear of a pair is thinned by half the mesh backlash).  A profile-shifted
pinion meshes with a standard rack whose pitch line sits r + x m from the axis.
"""
from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache

import numpy as np


def inv(a: float) -> float:
    return np.tan(a) - a


@dataclass(frozen=True)
class GearData:
    module: float
    teeth: int
    pressure_angle: float = 20.0
    profile_shift: float = 0.0
    backlash: float = 0.0

    @property
    def alpha(self) -> float:
        return np.radians(self.pressure_angle)

    @property
    def pitch_r(self) -> float:
        return 0.5 * self.module * self.teeth

    @property
    def base_r(self) -> float:
        return self.pitch_r * np.cos(self.alpha)

    @property
    def tip_r(self) -> float:
        return self.pitch_r + self.module * (1.0 + self.profile_shift)

    @property
    def root_r(self) -> float:
        return self.pitch_r - self.module * (1.25 - self.profile_shift)

    @property
    def tooth_thickness(self) -> float:
        return self.module * (np.pi / 2 + 2 * self.profile_shift * np.tan(self.alpha)) - 0.5 * self.backlash

    @property
    def angular_pitch(self) -> float:
        return 2 * np.pi / self.teeth

    @property
    def min_teeth_no_undercut(self) -> float:
        return 2.0 * (1.0 - self.profile_shift) / np.sin(self.alpha) ** 2

    def half_angle(self, radius: float) -> float:
        """Half tooth angle at a radius >= base radius."""
        a_r = np.arccos(np.clip(self.base_r / radius, -1.0, 1.0))
        return self.tooth_thickness / (2 * self.pitch_r) + inv(self.alpha) - inv(a_r)

    def tip_land(self) -> float:
        return 2 * self.tip_r * self.half_angle(self.tip_r)


def _tooth(data: GearData, flank_pts: int):
    """One tooth centred on angle 0 as polar (r, angle) groups: pre, right flank, tip, left flank, post."""
    rb, ra, rf = data.base_r, data.tip_r, data.root_r
    if data.half_angle(ra) <= 0:
        raise ValueError("pointed tooth: reduce profile shift or tip radius")
    r_start = max(rb, rf)
    radii = np.linspace(r_start, ra, flank_pts)
    half = np.array([data.half_angle(r) for r in radii])
    fillet = min(0.3 * data.module, 0.45 * (data.angular_pitch * rf - 2 * half[0] * rf))
    a0 = half[0]
    if rf < rb - 1e-9:              # radial run below the base circle, chamfered into the root
        pre = [(rf, -(a0 + fillet / rf * 0.5)), (rf + 0.5 * (rb - rf), -a0)]
        post = [(rf + 0.5 * (rb - rf), a0), (rf, a0 + fillet / rf * 0.5)]
    else:
        pre = [(rf, -(a0 + fillet / rf))]
        post = [(rf, a0 + fillet / rf)]
    right = [(r, -h) for r, h in zip(radii, half)]
    left = [(r, h) for r, h in zip(radii[::-1], half[::-1])]
    post = post + [(rf, 0.5 * data.angular_pitch)]        # middle of the root land
    return pre, right, (ra, 0.0), left, post


@lru_cache(maxsize=64)
def gear_outline(data: GearData, flank_pts: int = 7) -> np.ndarray:
    """Closed polyline outline (N, 2), CCW, tooth 0 centred on the +X axis."""
    pre, right, tip, left, post = _tooth(data, flank_pts)
    tooth = pre + right + [tip] + left + post
    pts = []
    for k in range(data.teeth):
        th = k * data.angular_pitch
        pts += [(r * np.cos(a + th), r * np.sin(a + th)) for r, a in tooth]
    return np.array(pts)


def gear_solid(data: GearData, z0: float, z1: float, angle: float = 0.0, origin=(0.0, 0.0), flank_pts: int = 7):
    """Gear prism with true spline flanks (same vertices as ``gear_outline``); tooth 0 at ``angle`` [rad]."""
    import cadquery as cq
    pre, right, tip, left, post = _tooth(data, flank_pts)
    ox, oy = origin

    def V(r, a):
        return cq.Vector(ox + r * np.cos(a), oy + r * np.sin(a), z0)

    edges, last = [], None
    for k in range(data.teeth + 1):
        th = angle + k * data.angular_pitch
        groups = [("line", pre), ("spline", right), ("line", [tip]), ("spline", left), ("line", post)]
        for kind, grp in groups:
            pts = [V(r, a + th) for r, a in grp]
            if k == data.teeth:                      # close the loop back to the very first vertex
                edges.append(cq.Edge.makeLine(last, first))
                break
            if last is None:
                first = pts[0]
                last = pts[0]
                pts = pts[1:]
            if kind == "spline":
                edges.append(cq.Edge.makeLine(last, pts[0]))
                edges.append(cq.Edge.makeSpline(pts))
            else:
                prev = last
                for q in pts:
                    edges.append(cq.Edge.makeLine(prev, q))
                    prev = q
            last = pts[-1] if pts else last
        if k == data.teeth:
            break
    wire = cq.Wire.assembleEdges(edges)
    face = cq.Face.makeFromWires(wire)
    solid = cq.Solid.extrudeLinear(face, cq.Vector(0, 0, z1 - z0))
    return cq.Workplane("XY").newObject([solid])


def rotate(pts: np.ndarray, angle: float, origin=(0.0, 0.0)) -> np.ndarray:
    c, s = np.cos(angle), np.sin(angle)
    return pts @ np.array([[c, s], [-s, c]]) + np.asarray(origin)


def rack_outline(module: float, n_teeth: int, pressure_angle: float = 20.0, backlash: float = 0.0,
                 back: float = 6.0, tooth_centre0: float = 0.0) -> np.ndarray:
    """Rack outline; pitch line on y = 0, teeth towards -y, back at y = +dedendum + back.

    Tooth k is centred at x = tooth_centre0 + k * pi * m.
    """
    a = np.radians(pressure_angle)
    p = np.pi * module
    s = 0.5 * p - 0.5 * backlash          # tooth thickness on the pitch line
    add, ded = module, 1.25 * module
    pts = [(tooth_centre0 - 0.5 * p, ded + back), (tooth_centre0 - 0.5 * p, ded)]
    for k in range(n_teeth):
        xc = tooth_centre0 + k * p
        pts += [(xc - 0.5 * s - ded * np.tan(a), ded), (xc - 0.5 * s + add * np.tan(a), -add),
                (xc + 0.5 * s - add * np.tan(a), -add), (xc + 0.5 * s + ded * np.tan(a), ded)]
    xe = tooth_centre0 + (n_teeth - 1) * p + 0.5 * p
    pts += [(xe, ded), (xe, ded + back)]
    return np.array(pts)


def centre_distance(a: GearData, b: GearData, allowance: float = 0.0) -> float:
    """Working centre distance of two (possibly profile-shifted) gears plus an allowance.

    inv(alpha_w) = inv(alpha) + 2 tan(alpha) (x1 + x2) / (z1 + z2),
    a_w = m (z1 + z2) / 2 * cos(alpha) / cos(alpha_w).
    """
    xs = a.profile_shift + b.profile_shift
    if abs(xs) < 1e-12:
        return a.pitch_r + b.pitch_r + allowance
    target = inv(a.alpha) + 2 * np.tan(a.alpha) * xs / (a.teeth + b.teeth)
    aw = a.alpha
    for _ in range(60):                       # Newton: d inv / d alpha = tan^2
        aw -= (inv(aw) - target) / np.tan(aw) ** 2
    return (a.pitch_r + b.pitch_r) * np.cos(a.alpha) / np.cos(aw) + allowance


def mesh_phase(a: GearData, b: GearData, angle_a: float, direction: float) -> float:
    """Rotation of gear b (tooth 0 from +X) meshing with gear a.

    Gear a is rotated by angle_a; b sits at polar angle `direction` from a.
    A tooth of a on the line of centres meets a tooth space of b.
    """
    rel = angle_a - direction                              # tooth 0 of a relative to the centre line
    return direction + np.pi + 0.5 * b.angular_pitch - rel * a.teeth / b.teeth


def interference_area(outline_a: np.ndarray, outline_b: np.ndarray) -> float:
    from shapely.geometry import Polygon
    pa, pb = Polygon(outline_a), Polygon(outline_b)
    return float(pa.intersection(pb).area)


def min_gap(outline_a: np.ndarray, outline_b: np.ndarray) -> float:
    from shapely.geometry import Polygon
    return float(Polygon(outline_a).distance(Polygon(outline_b)))


# ----------------------------------------------------------- CadQuery ---
def _prism(outline: np.ndarray, height: float):
    import cadquery as cq
    return cq.Workplane("XY").polyline([tuple(p) for p in outline]).close().extrude(height)


def spur_gear(data: GearData, width: float, bore: float = 0.0, angle: float = 0.0):
    """Spur gear solid on z in [0, width]; tooth 0 at `angle` (radians) from +X."""
    import cadquery as cq
    body = gear_solid(data, 0.0, width, angle)
    if bore > 0:
        body = body.cut(cq.Workplane("XY").circle(0.5 * bore).extrude(width))
    return body


def rack_bar(module: float, n_teeth: int, width: float, pressure_angle: float = 20.0,
             backlash: float = 0.0, back: float = 6.0, tooth_centre0: float = 0.0):
    return _prism(rack_outline(module, n_teeth, pressure_angle, backlash, back, tooth_centre0), width)
