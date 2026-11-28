"""Mechanism kinematics for UMBRA MECHANICA (pure numpy, no CadQuery).

hand crank -> spur reduction -> face cam (one revolution = one exhibition
cycle) -> translating roller follower with rack -> pinion on the turntable,
plus a second cam groove driving the light shutter.

Angles are degrees at the API, radians inside.  Cam angle 0 is the centre of
the JARED dwell; ``cam_sense`` (+1 CCW seen from above) is the physical
rotation direction of the cam for forward cranking.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

J90 = np.array([[0.0, -1.0], [1.0, 0.0]])  # +90 deg rotation


# ------------------------------------------------------------------ laws ---
def law(name: str):
    """Return (s, ds/du, d2s/du2) of a rise law on u in [0, 1]."""
    if name == "quintic":      # 3-4-5 polynomial: zero velocity and acceleration at both ends
        return (lambda u: 10 * u**3 - 15 * u**4 + 6 * u**5,
                lambda u: 30 * u**2 - 60 * u**3 + 30 * u**4,
                lambda u: 60 * u - 180 * u**2 + 120 * u**3)
    if name == "cycloidal":
        tp = 2 * np.pi
        return (lambda u: u - np.sin(tp * u) / tp,
                lambda u: 1 - np.cos(tp * u),
                lambda u: tp * np.sin(tp * u))
    raise ValueError(f"unknown motion law {name!r}")


LAW_PEAKS = {"quintic": (1.875, 5.7735), "cycloidal": (2.0, 6.2832)}  # (vel, acc) coefficients


@dataclass
class Segment:
    name: str
    kind: str            # "dwell" | "move"
    start: float         # cam deg
    end: float
    yaw0: float          # output yaw at start, deg
    yaw1: float

    @property
    def span(self) -> float:
        return self.end - self.start


@dataclass
class MotionProgram:
    """Output yaw and shutter state as functions of the cam angle."""
    segments: list[Segment]
    law_name: str
    guard: float
    ramp: float
    crank_to_cam_ratio: float
    cam_sense: int
    states: dict = field(default_factory=dict)

    def __post_init__(self):
        self._s, self._ds, self._d2s = law(self.law_name)
        self.phi0 = self.segments[0].start
        total = sum(s.span for s in self.segments)
        if abs(total - 360.0) > 1e-9:
            raise ValueError(f"cam segments sum to {total}, not 360 deg")
        for s in self.dwells:
            if s.span < 2 * (self.guard + self.ramp) - 1e-9:
                raise ValueError(f"dwell {s.name} too short for shutter guard + ramps")

    # -- helpers
    @property
    def dwells(self) -> list[Segment]:
        return [s for s in self.segments if s.kind == "dwell"]

    @property
    def moves(self) -> list[Segment]:
        return [s for s in self.segments if s.kind == "move"]

    def wrap(self, cam_deg):
        return (np.asarray(cam_deg, dtype=float) - self.phi0) % 360.0 + self.phi0

    def _eval(self, cam_deg, order: int):
        phi = self.wrap(cam_deg)
        out = np.zeros_like(phi)
        for s in self.segments:
            m = (phi >= s.start) & (phi < s.end)
            if not m.any():
                continue
            if s.kind == "dwell":
                out[m] = s.yaw0 if order == 0 else 0.0
            else:
                u = (phi[m] - s.start) / s.span
                h = s.yaw1 - s.yaw0
                out[m] = (s.yaw0 + h * self._s(u) if order == 0 else
                          h * self._ds(u) / s.span if order == 1 else
                          h * self._d2s(u) / s.span**2)
        return out

    def output_yaw_deg(self, cam_deg):
        """Output yaw [deg] (vectorised)."""
        return self._eval(cam_deg, 0)

    def output_rate(self, cam_deg):
        """d(yaw)/d(cam) [deg/deg]."""
        return self._eval(cam_deg, 1)

    def output_accel(self, cam_deg):
        """d2(yaw)/d(cam)2 [deg/deg^2]."""
        return self._eval(cam_deg, 2)

    def shutter_open_fraction(self, cam_deg):
        """0 = fully closed, 1 = fully open (vectorised)."""
        phi = self.wrap(cam_deg)
        f = np.zeros_like(phi)
        g, r = self.guard, self.ramp
        for s in self.dwells:
            a, b = s.start + g, s.end - g
            m = (phi >= a) & (phi <= b)
            u_open = np.clip((phi[m] - a) / r, 0.0, 1.0)
            u_close = np.clip((b - phi[m]) / r, 0.0, 1.0)
            f[m] = np.minimum(self._s(u_open), self._s(u_close))
        return f

    def shutter_rate(self, cam_deg, eps: float = 1e-3):
        return (self.shutter_open_fraction(np.asarray(cam_deg) + eps)
                - self.shutter_open_fraction(np.asarray(cam_deg) - eps)) / (2 * eps)

    def open_window(self, seg: Segment) -> tuple[float, float]:
        """Cam-degree interval in which the shutter is fully open."""
        return seg.start + self.guard + self.ramp, seg.end - self.guard - self.ramp

    def dwell_centre(self, state: str) -> float:
        s = next(d for d in self.dwells if d.name == f"dwell_{state}")
        return 0.5 * (s.start + s.end)

    def segment_table(self) -> list[dict]:
        rows = []
        for s in self.segments:
            row = {"name": s.name, "kind": s.kind, "cam_start": s.start, "cam_end": s.end,
                   "cam_span": s.span, "crank_span": s.span * self.crank_to_cam_ratio,
                   "yaw_start": s.yaw0, "yaw_end": s.yaw1}
            if s.kind == "dwell":
                a, b = self.open_window(s)
                row.update(shutter_open_cam=[a, b], shutter_open_cam_span=b - a,
                           shutter_open_crank_span=(b - a) * self.crank_to_cam_ratio)
            rows.append(row)
        return rows


def motion_program(cfg) -> MotionProgram:
    """Build the motion program from the merged config."""
    mo = cfg.mechanism.motion
    dr = cfg.mechanism.drive
    yj, yv, yq = float(cfg.states.jared), float(cfg.states.vogler), float(cfg.states.qr)
    spans = [("dwell_jared", "dwell", mo.dwell_jared, yj, yj),
             ("move_jared_vogler", "move", mo.move_jared_vogler, yj, yv),
             ("dwell_vogler", "dwell", mo.dwell_vogler, yv, yv),
             ("move_vogler_qr", "move", mo.move_vogler_qr, yv, yq),
             ("dwell_qr", "dwell", mo.dwell_qr, yq, yq),
             ("move_qr_jared", "move", mo.move_qr_jared, yq, yj)]
    segs, phi = [], -0.5 * float(mo.dwell_jared)
    for name, kind, span, y0, y1 in spans:
        segs.append(Segment(name, kind, phi, phi + float(span), y0, y1))
        phi += float(span)
    return MotionProgram(segs, mo.law, float(mo.shutter_guard), float(mo.shutter_ramp),
                         dr.cam_teeth / dr.crank_teeth, int(mo.cam_sense),
                         {"jared": yj, "vogler": yv, "qr": yq})


# ------------------------------------------------------------------- cam ---
def _unit(az_deg: float) -> np.ndarray:
    a = np.radians(az_deg)
    return np.array([np.cos(a), np.sin(a)])


def rot2(deg) -> np.ndarray:
    a = np.radians(deg)
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s], [s, c]])


@dataclass
class PitchCurve:
    """Roller-centre curve of one cam groove, in the rotating cam frame."""
    cam_deg: np.ndarray      # sample angles
    xy: np.ndarray           # (N, 2) points in the cam frame
    radius: np.ndarray       # |xy|
    s: np.ndarray            # follower coordinate along its line of travel
    ds: np.ndarray           # ds/dphi [mm/rad]
    pressure_deg: np.ndarray
    curvature: np.ndarray    # signed: > 0 curving around the cam centre
    normal: np.ndarray       # unit normals pointing away from the cam centre
    half_width: np.ndarray   # groove half width at each sample

    def walls(self) -> tuple[np.ndarray, np.ndarray]:
        """(inner, outer) groove wall polylines in the cam frame."""
        off = self.normal * self.half_width[:, None]
        return self.xy - off, self.xy + off

    @property
    def min_convex_radius(self) -> float:
        k = self.curvature[self.curvature > 1e-9]
        return float(1.0 / k.max()) if k.size else np.inf

    @property
    def min_concave_radius(self) -> float:
        k = -self.curvature[self.curvature < -1e-9]
        return float(1.0 / k.max()) if k.size else np.inf


def _pitch_curve(cam_deg, s, ds, d2s, u, offset, sense, half_width) -> PitchCurve:
    """Inverse kinematics of a translating roller follower.

    Fixed frame: roller at q = offset * w + s * u with w = Rz(-90) u.  The cam
    frame is rotated by sense * phi, so p = Rz(-sense * phi) q.
    """
    w = -J90 @ u
    q = offset * w[None, :] + s[:, None] * u[None, :]
    phi = np.radians(cam_deg) * sense
    c, sn = np.cos(-phi), np.sin(-phi)
    xy = np.stack([c * q[:, 0] - sn * q[:, 1], sn * q[:, 0] + c * q[:, 1]], axis=1)
    # derivatives w.r.t. the (unsigned) cam angle, expressed in the fixed frame
    jq = q @ J90.T
    t = ds[:, None] * u[None, :] - sense * jq
    a = d2s[:, None] * u[None, :] - 2 * sense * ds[:, None] * (J90 @ u)[None, :] - q
    speed = np.linalg.norm(t, axis=1)
    kappa = (t[:, 0] * a[:, 1] - t[:, 1] * a[:, 0]) / speed**3
    orient = np.sign(np.mean(q[:, 0] * t[:, 1] - q[:, 1] * t[:, 0]))  # traversal direction
    kappa = kappa * orient
    n_f = (t @ J90.T) / speed[:, None]            # unit normal, fixed frame
    flip = np.sign(np.sum(n_f * q, axis=1))       # make it point away from the centre
    n_f = n_f * flip[:, None]
    normal = np.stack([c * n_f[:, 0] - sn * n_f[:, 1], sn * n_f[:, 0] + c * n_f[:, 1]], axis=1)
    cos_a = np.abs(n_f @ u)
    pressure = np.degrees(np.arccos(np.clip(cos_a, -1.0, 1.0)))
    return PitchCurve(np.asarray(cam_deg, float), xy, np.linalg.norm(xy, axis=1), s, ds,
                      pressure, kappa, normal, half_width)


def pinion_pitch_radius(cfg) -> float:
    p = cfg.mechanism.pinion
    return 0.5 * p.module * p.teeth


def follower_travel(cfg) -> float:
    """Rack/follower travel for the full output range: R_pitch * delta_theta."""
    ys = [float(cfg.states[k]) for k in ("jared", "vogler", "qr")]
    return pinion_pitch_radius(cfg) * np.radians(max(ys) - min(ys))


class CamGeometry:
    """Both groove pitch curves, generated from the motion program."""

    def __init__(self, cfg, prog: MotionProgram | None = None, n: int | None = None):
        self.cfg = cfg
        self.prog = prog or motion_program(cfg)
        cam = cfg.mechanism.cam
        n = int(n or cam.points)
        self.phi = np.arange(n) * 360.0 / n + self.prog.phi0
        self.Rp = pinion_pitch_radius(cfg)
        self.sense = self.prog.cam_sense
        rs = int(cfg.mechanism.pinion.rack_side)
        yaw0 = min(float(cfg.states[k]) for k in ("jared", "vogler", "qr"))
        # main follower: s = s0 + rack_side * Rp * yaw
        e = float(cam.follower_offset)
        s0 = np.sqrt(float(cam.r_yaw0) ** 2 - e**2)
        k = rs * self.Rp * np.pi / 180.0                      # mm per output degree
        yaw = self.prog.output_yaw_deg(self.phi) - yaw0
        s = s0 + k * yaw
        ds = k * self.prog.output_rate(self.phi) * 180.0 / np.pi       # mm / rad of cam
        d2s = k * self.prog.output_accel(self.phi) * (180.0 / np.pi) ** 2
        base_hw = 0.5 * (cam.roller_d + cam.groove_clearance)
        self.main = _pitch_curve(self.phi, s, ds, d2s, _unit(cam.follower_azimuth_deg), e,
                                 self.sense, base_hw + self._dwell_relief(self.phi))
        # shutter follower: r = r_open - travel * (1 - f)
        f = self.prog.shutter_open_fraction(self.phi)
        h = float(cam.shutter_travel)
        dphi = np.radians(360.0 / n)
        s2 = cam.shutter_r_open - h * (1.0 - f)
        ds2 = (np.roll(s2, -1) - np.roll(s2, 1)) / (2 * dphi)
        d2s2 = (np.roll(s2, -1) - 2 * s2 + np.roll(s2, 1)) / dphi**2
        hw2 = np.full(n, 0.5 * (cam.shutter_roller_d + cam.groove_clearance))
        self.shutter = _pitch_curve(self.phi, s2, ds2, d2s2, _unit(cam.shutter_azimuth_deg),
                                    0.0, self.sense, hw2)

    def _dwell_relief(self, phi) -> np.ndarray:
        """Extra groove half-width inside the dwells (smoothly blended)."""
        cam = self.cfg.mechanism.cam
        relief, blend = float(cam.dwell_relief), 4.0
        s_fun = law("quintic")[0]
        out = np.zeros_like(phi)
        ph = self.prog.wrap(phi)
        for d in self.prog.dwells:
            m = (ph >= d.start) & (ph <= d.end)
            u = np.clip(np.minimum(ph[m] - d.start, d.end - ph[m]) / blend, 0.0, 1.0)
            out[m] = relief * s_fun(u)
        return out

    # -- queries
    def roller_radius(self, cam_deg) -> np.ndarray:
        return np.interp(self.prog.wrap(cam_deg), self.phi, self.main.radius, period=360.0)

    def follower_s(self, cam_deg) -> np.ndarray:
        return np.interp(self.prog.wrap(cam_deg), self.phi, self.main.s, period=360.0)

    def shutter_r(self, cam_deg) -> np.ndarray:
        return np.interp(self.prog.wrap(cam_deg), self.phi, self.shutter.s, period=360.0)

    def summary(self) -> dict:
        cam = self.cfg.mechanism.cam
        moving = np.abs(self.main.ds) > 1e-6
        moving2 = np.abs(self.shutter.ds) > 1e-6
        rr, rr2 = 0.5 * cam.roller_d, 0.5 * cam.shutter_roller_d
        inner, outer = self.main.walls()
        return {
            "follower_travel": float(self.main.s.max() - self.main.s.min()),
            "main_r_min": float(self.main.radius.min()), "main_r_max": float(self.main.radius.max()),
            "main_pressure_max_deg": float(self.main.pressure_deg[moving].max()),
            "main_min_convex_radius": self.main.min_convex_radius,
            "main_min_concave_radius": self.main.min_concave_radius,
            "main_undercut_free": bool(min(self.main.min_convex_radius, self.main.min_concave_radius) > rr + 1.0),
            "main_wall_inner_r_min": float(np.linalg.norm(inner, axis=1).min()),
            "main_wall_outer_r_max": float(np.linalg.norm(outer, axis=1).max()),
            "shutter_r_min": float(self.shutter.radius.min()), "shutter_r_max": float(self.shutter.radius.max()),
            "shutter_pressure_max_deg": float(self.shutter.pressure_deg[moving2].max()),
            "shutter_min_convex_radius": self.shutter.min_convex_radius,
            "shutter_min_concave_radius": self.shutter.min_concave_radius,
            "shutter_undercut_free": bool(min(self.shutter.min_convex_radius,
                                              self.shutter.min_concave_radius) > rr2 + 1.0),
        }


# --------------------------------------------------------------- layout ---
def drive_layout(cfg) -> dict:
    """Gear centres of the crank reduction (cam at the origin)."""
    from .cad.gears import GearData, centre_distance        # numpy-only module
    d = cfg.mechanism.drive
    m, ca = float(d.module), float(d.centre_allowance)
    mk = lambda z, x=0.0: GearData(m, int(z), d.pressure_angle, x, d.backlash)
    g_cam, g_idl, g_crk = mk(d.cam_teeth), mk(d.idler_teeth), mk(d.crank_teeth, float(d.get("crank_profile_shift", 0.0)))
    crank = np.array(d.crank_xy, dtype=float)
    dist = float(np.linalg.norm(crank))
    d1, d2 = centre_distance(g_cam, g_idl, ca), centre_distance(g_idl, g_crk, ca)
    if d1 + d2 < dist or abs(d1 - d2) > dist:
        raise ValueError("idler cannot bridge cam gear and crank pinion")
    a = (d1**2 - d2**2 + dist**2) / (2 * dist)
    h = np.sqrt(max(d1**2 - a**2, 0.0))
    uvec = crank / dist
    idler = a * uvec + int(d.idler_side) * h * (J90 @ uvec)
    return {"cam": np.zeros(2), "idler": idler, "crank": crank, "r_cam": g_cam.pitch_r, "r_idler": g_idl.pitch_r,
            "r_crank": g_crk.pitch_r, "ratio": d.cam_teeth / d.crank_teeth, "d_cam_idler": d1,
            "d_idler_crank": d2, "idler_triangle_height": float(h),
            "tip_r": {"cam": g_cam.tip_r, "idler": g_idl.tip_r, "crank": g_crk.tip_r}}


def levels(cfg) -> dict:
    """All z levels of the central stack (single source of truth for CAD)."""
    t, c, b = cfg.mechanism.turntable, cfg.mechanism.cam, cfg.mechanism.base
    sl, pn = cfg.mechanism.slider, cfg.mechanism.pinion
    L = {"platter_top": 0.0, "platter_bot": -float(t.platter_thickness)}
    L["ubrg_top"] = -(float(t.bolt_head_h) + 0.7)
    L["ubrg_bot"] = L["ubrg_top"] - t.bearing_w
    L["pinion_top"] = L["ubrg_bot"] - t.shoulder
    L["pinion_bot"] = L["pinion_top"] - pn.face_width
    L["lbrg_top"] = L["pinion_bot"] - t.shoulder
    L["lbrg_bot"] = L["lbrg_top"] - t.bearing_w
    L["hub_bot"] = L["lbrg_bot"]
    L["deck_top"] = float(b.deck_top)
    L["deck_bot"] = L["deck_top"] - b.deck_thickness
    L["slider_top"] = float(sl.z_top)
    L["slider_bot"] = L["slider_top"] - sl.thickness
    L["mid_top"] = float(b.mid_top)
    L["mid_bot"] = L["mid_top"] - b.mid_thickness
    L["cam_top"] = float(c.z_top)
    L["cam_bot"] = L["cam_top"] - c.thickness
    L["recess_floor"] = L["cam_top"] - c.centre_recess_depth
    L["cbrg_top"] = L["recess_floor"] - t.shoulder
    L["cbrg_bot"] = L["cbrg_top"] - t.bearing_w
    L["floor_top"] = float(b.floor_top)
    L["floor_bot"] = L["floor_top"] - b.floor_thickness
    L["table"] = L["floor_bot"] - b.foot_h
    L["bolt_end"] = L["ubrg_top"] - t.bolt_length
    checks = {
        "platter_clears_deck": L["platter_bot"] - L["deck_top"] >= 0.8,
        "slider_inside_pinion_face": L["slider_top"] <= L["pinion_top"] and L["slider_bot"] >= L["pinion_bot"],
        "slider_clears_mid": L["slider_bot"] - L["mid_top"] >= 0.3,
        "mid_clears_cam": L["mid_bot"] - L["cam_top"] >= 0.3,
        "hub_clears_recess": L["hub_bot"] - L["recess_floor"] >= 0.3,
        "cam_bearing_inside_cam": L["cbrg_bot"] >= L["cam_bot"],
        "follower_layer": L["cam_bot"] - L["floor_top"] >= 5.5,
        "bolt_end_inside_nut": L["floor_bot"] <= L["bolt_end"] <= L["floor_bot"] + 2.0,
    }
    L["checks"] = checks
    return L


# --------------------------------------------------------------- magnets ---
MU0 = 4e-7 * np.pi


def _disc_points(radius: float, rings: int = 10, spokes: int = 36):
    """Equal-area sample points on a disc: (N, 2) coordinates and the element area."""
    r_edges = radius * np.sqrt(np.arange(rings + 1) / rings)
    r_mid = 0.5 * (r_edges[1:] + r_edges[:-1])
    th = (np.arange(spokes) + 0.5) * 2 * np.pi / spokes
    rr, tt = np.meshgrid(r_mid, th, indexing="ij")
    pts = np.stack([rr.ravel() * np.cos(tt.ravel()), rr.ravel() * np.sin(tt.ravel())], axis=1)
    return pts, np.pi * radius**2 / pts.shape[0]


def magnet_pair_force(d_lateral: float, gap: float, diameter: float, thickness: float,
                      Br: float) -> np.ndarray:
    """Force [N] on the upper of two axially magnetised discs (same polarity up).

    Coulombian surface-charge model: each pole face carries +/- M = Br / mu0 and
    the force is the pairwise Coulomb sum (mu0 / 4 pi) q1 q2 r / |r|^3 over the
    four face pairs.  Ideal rigid magnetisation, no demagnetisation or steel
    nearby - an analytical estimate, not a measurement.  Lengths in mm.
    Returns (F_lateral_x, F_y, F_z); F_z < 0 is attraction.
    """
    pts, dA = _disc_points(0.5 * diameter)
    pts = pts * 1e-3
    dA = dA * 1e-6
    g, t, d = gap * 1e-3, thickness * 1e-3, d_lateral * 1e-3
    k = Br**2 / (4 * np.pi * MU0) * dA * dA
    lower = [(0.0, +1.0), (-t, -1.0)]                 # (z, charge sign): top, bottom face
    upper = [(g, -1.0), (g + t, +1.0)]
    F = np.zeros(3)
    for za, qa in upper:
        pa = np.column_stack([pts[:, 0] + d, pts[:, 1], np.full(len(pts), za)])
        for zb, qb in lower:
            pb = np.column_stack([pts[:, 0], pts[:, 1], np.full(len(pts), zb)])
            r = pa[:, None, :] - pb[None, :, :]
            inv = 1.0 / np.linalg.norm(r, axis=2) ** 3
            F += k * qa * qb * (r * inv[:, :, None]).sum(axis=(0, 1))
    return F


class DetentModel:
    """Detent torque of the platter magnet(s) over the stationary deck magnets."""

    def __init__(self, cfg, n_table: int = 49):
        mg = cfg.mechanism.magnet
        t, b = cfg.mechanism.turntable, cfg.mechanism.base
        self.r = float(mg.radius)
        z_platter_magnet = -float(t.platter_thickness) + float(mg.platter_skin)   # bottom face
        z_deck_magnet = float(b.deck_top) - float(mg.deck_cover)                  # top face
        self.gap = z_platter_magnet - z_deck_magnet
        comp = mg.get("angle_comp_deg", {}) or {}
        self.nominal = [float(cfg.states[k]) for k in ("jared", "qr", "vogler")]
        self.states = [float(cfg.states[k]) + float(comp.get(k, 0.0)) for k in ("jared", "qr", "vogler")]
        self.n_platter = int(mg.count_platter)
        self._d = np.linspace(0.0, 70.0, n_table)
        F = np.array([magnet_pair_force(d, self.gap, mg.diameter, mg.thickness, mg.Br_T) for d in self._d])
        self._flat, self._fz = F[:, 0], F[:, 2]      # lateral force is restoring (negative x)

    def lateral_force(self, d):
        return np.interp(np.abs(d), self._d, self._flat, right=0.0)

    def axial_force(self, d=0.0):
        return np.interp(np.abs(d), self._d, self._fz, right=0.0)

    def torque(self, yaw_deg):
        """Detent torque [N m] on the turntable (positive = towards +yaw)."""
        yaw = np.asarray(yaw_deg, dtype=float)
        T = np.zeros_like(yaw)
        for th in self.states:
            delta = np.radians(yaw - th)
            chord = 2 * self.r * np.sin(delta / 2)               # signed lateral offset, mm
            f = self.lateral_force(chord) * np.sign(chord)       # restoring, N
            T += self.n_platter * f * np.cos(delta / 2) * self.r * 1e-3
        return T

    def summary(self) -> dict:
        yaw = np.linspace(-20, 110, 2601)
        T = self.torque(yaw)
        out = {"air_gap_between_magnets": self.gap,
               "axial_attraction_N": float(-self.axial_force(0.0) * self.n_platter),
               "peak_detent_torque_Nm": float(np.abs(T).max())}
        for name, th in zip(("jared", "qr", "vogler"), self.nominal):
            e = 0.25
            k = -(self.torque(th + e) - self.torque(th - e)) / np.radians(2 * e)
            fine = np.linspace(th - 3, th + 3, 6001)
            tf = self.torque(fine)
            zero = fine[np.argmin(np.abs(tf))]
            out[f"stiffness_{name}_Nm_per_rad"] = float(k)
            out[f"equilibrium_offset_{name}_deg"] = float(zero - th)
        return out


# ----------------------------------------------------------------- loads ---
def load_estimate(cfg, prog: MotionProgram | None = None, cam: CamGeometry | None = None,
                  detent: DetentModel | None = None, n: int = 3600) -> dict:
    """Quasi-static + inertial crank torque estimate over one cam revolution.

    Assumptions (all stated in the report): sculpture + turntable inertia from
    config, crank turned at ``nominal_crank_rev_per_s``, Coulomb friction with
    ``friction.mu_slide`` in the slider guide (side thrust from the pressure
    angle and the rack/roller couple), bearing drag constants, and a fixed
    efficiency per printed gear mesh.  Analytical bound, not a force simulation.
    """
    mech = cfg.mechanism
    prog = prog or motion_program(cfg)
    cam = cam or CamGeometry(cfg, prog)
    detent = detent or DetentModel(cfg)
    fr = mech.friction
    phi = prog.phi0 + np.arange(n) * 360.0 / n
    yaw = prog.output_yaw_deg(phi)
    rate = prog.output_rate(phi)                   # deg / deg == rad / rad
    acc = prog.output_accel(phi) * 180.0 / np.pi   # rad / rad^2
    w_cam = 2 * np.pi * float(mech.nominal_crank_rev_per_s) / prog.crank_to_cam_ratio
    inertia = float(mech.sculpture_inertia_kgm2) + 1.2e-4          # + turntable estimate
    Rp = cam.Rp * 1e-3
    T_inertia = inertia * acc * w_cam**2
    T_detent = -detent.torque(yaw)                 # load seen by the drive (resisting = +)
    moving = np.abs(rate) > 1e-9
    T_brg = np.where(moving, float(fr.bearing_torque), 0.0) * np.sign(rate + 1e-12)
    T_out = T_inertia + T_detent + T_brg           # torque the rack must deliver (signed)
    F_rack = T_out / Rp / float(fr.gear_efficiency)
    alpha = np.radians(np.interp(phi, cam.phi, cam.main.pressure_deg, period=360.0))
    # guide friction: side thrust F tan(alpha) + couple from rack offset over the guide length
    guide_len, arm = 60.0, cam.Rp + mech.pinion.profile_shift * mech.pinion.module
    k_geo = 1.0 + 2.0 * arm / guide_len
    denom = np.clip(1.0 - fr.mu_slide * k_geo * np.tan(alpha), 0.2, None)
    F_fol = np.abs(F_rack) / denom
    ds = np.abs(np.interp(phi, cam.phi, cam.main.ds, period=360.0)) * 1e-3      # m / rad
    T_cam = F_fol * ds * (1.0 + float(fr.mu_roller)) + np.where(moving, float(fr.bearing_torque), 0.0)
    # shutter drive: vane + linkage friction lumped as a 0.5 N follower force
    ds2 = np.abs(np.interp(phi, cam.phi, cam.shutter.ds, period=360.0)) * 1e-3
    T_cam = T_cam + 0.5 * ds2
    T_crank = T_cam / (prog.crank_to_cam_ratio * float(fr.gear_efficiency) ** 2) + float(fr.bearing_torque)
    pin_r, knob_r = mech.crank.pin_r * 1e-3, 0.5 * mech.crank.knob_d * 1e-3
    i = int(np.argmax(T_crank))
    return {
        "cam_deg": phi, "yaw_deg": yaw, "T_out": T_out, "F_rack": F_rack, "F_follower": F_fol,
        "T_cam": T_cam, "T_crank": T_crank,
        "summary": {
            "assumed_total_yaw_inertia_kgm2": inertia,
            "cam_speed_rad_s": float(w_cam),
            "peak_output_accel_rad_s2": float(np.abs(acc).max() * w_cam**2),
            "peak_inertial_torque_Nm": float(np.abs(T_inertia).max()),
            "peak_detent_load_Nm": float(np.abs(T_detent).max()),
            "peak_rack_force_N": float(np.abs(F_rack).max()),
            "peak_follower_force_N": float(F_fol.max()),
            "peak_cam_torque_Nm": float(T_cam.max()),
            "peak_crank_torque_Nm": float(T_crank.max()),
            "peak_crank_torque_at_cam_deg": float(phi[i]),
            "mean_crank_torque_Nm": float(T_crank.mean()),
            "hand_force_at_finger_pin_N": float(T_crank.max() / pin_r),
            "hand_force_at_knob_rim_N": float(T_crank.max() / knob_r),
            "guide_jam_margin_min": float(denom.min()),
        },
    }


def backlash_budget(cfg) -> dict:
    """Free play / error budget at the output, degrees."""
    mech = cfg.mechanism
    Rp = pinion_pitch_radius(cfg)
    to_deg = lambda mm: float(np.degrees(mm / Rp))
    groove_move = 0.5 * mech.cam.groove_clearance
    groove_dwell = groove_move + mech.cam.dwell_relief
    rack = 0.5 * mech.pinion.backlash
    return {
        "free_play_moving_deg": to_deg(groove_move + rack),          # +/-
        "free_play_dwell_deg": to_deg(groove_dwell + rack),          # +/-
        "error_per_0p1mm_cam_radius_deg": to_deg(0.1),
        "error_per_0p1mm_rack_pitch_deg": to_deg(0.1),
        "cam_radius_error_absorbed_mm": groove_dwell + rack,
    }
