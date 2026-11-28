"""Derived optical/sculpture layout (single source of truth for geometry).

Frames
------
fixed frame : origin on the turntable axis at the platter top, +X LED->screen,
              +Z up.  Emitter at (-L1, 0, h_s); screen plane x = +L2.
body frame  : sculpture coordinates; p_fixed = Rz(yaw) p_body.
image       : u = -y_fixed (reading direction), v = z_fixed, on the screen.
axis-plane  : image coordinates divided by M0 = (L1 + L2) / L1, i.e. the size
              of the feature if it sat on the turntable axis.  Targets are
              authored in axis-plane mm with v = 0 at the text baseline.
QR frame    : body-fixed axes (e, t): e = depth along the QR-state optical axis
              (towards the screen), t = image-right in the QR state.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from shapely.geometry import Polygon, box

from .config import Cfg


def rz(theta_deg: float) -> np.ndarray:
    t = np.deg2rad(theta_deg)
    c, s = np.cos(t), np.sin(t)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


@dataclass
class Layout:
    L1: float
    L2: float
    h_s: float                     # emitter height = text baseline (body z)
    yaw: dict                      # state name -> yaw deg
    # QR lattice
    n: int
    module: float
    quiet: float
    a_w: float                     # half window (QR + quiet zone) at the lattice mid-plane
    d_L: float                     # lattice depth
    e_f: float                     # screen-side face of the lattice plate (QR-frame depth)
    e_L: float                     # lattice mid-plane
    e_n: float                     # source-side (entrance) face of the plinth
    w_f: float                     # lattice plate width (window + rails)
    w_n: float                     # entrance frame width
    a_n: float                     # entrance aperture half width
    zn_lo: float                   # entrance aperture z range
    zn_hi: float
    # heights (body z)
    z_floor: float
    z_wb: float
    z_wt: float
    z_slab: float
    z_base: float
    # text
    width: float
    cap: float
    o_j: float
    o_v: float
    u_plinth: tuple                # (lo, hi) plinth silhouette in the JARED view, axis-plane
    kite: Polygon = field(repr=False, default=None)      # max plinth footprint (body xy)
    plinth: Polygon = field(repr=False, default=None)    # kite clipped by the two faces
    notes: dict = field(default_factory=dict)

    # ---- frame helpers -------------------------------------------------
    @property
    def M0(self) -> float:
        return (self.L1 + self.L2) / self.L1

    @property
    def source(self) -> np.ndarray:
        return np.array([-self.L1, 0.0, self.h_s])

    def qr_axes(self) -> tuple[np.ndarray, np.ndarray]:
        """Unit vectors (e_hat, t_hat) of the QR frame in body xy."""
        th = np.deg2rad(self.yaw["qr"])
        return np.array([np.cos(th), -np.sin(th)]), np.array([-np.sin(th), -np.cos(th)])

    def et_to_body(self, e, t):
        eh, th = self.qr_axes()
        e, t = np.asarray(e, float), np.asarray(t, float)
        return e[..., None] * eh + t[..., None] * th

    def source_body(self, state: str) -> np.ndarray:
        return rz(-self.yaw[state]) @ self.source

    def lam_qr(self) -> float:
        """Screen magnification of the lattice mid-plane."""
        return (self.L1 + self.L2) / (self.L1 + self.e_L)

    def qr_screen_centre(self) -> tuple[float, float]:
        zc = 0.5 * (self.z_wb + self.z_wt)
        return 0.0, self.h_s + (zc - self.h_s) * self.lam_qr()


def lateral_axis_plane(p_body: np.ndarray, yaw_deg: float, L1: float) -> np.ndarray:
    """Axis-plane image u of body points (N,2|3) for a view at ``yaw_deg``."""
    p = np.atleast_2d(p_body)[:, :2]
    t = np.deg2rad(yaw_deg)
    xf = np.cos(t) * p[:, 0] - np.sin(t) * p[:, 1]
    yf = np.sin(t) * p[:, 0] + np.cos(t) * p[:, 1]
    return -yf * L1 / (L1 + xf)


def _halfplane(nx: float, ny: float, c: float, big: float = 2000.0) -> Polygon:
    """Polygon approximating {p : n.p + c <= 0}."""
    n = np.array([nx, ny], float)
    ln = np.linalg.norm(n)
    n /= ln
    p0 = -c / ln * n
    d = np.array([-n[1], n[0]])
    return Polygon([p0 + big * d, p0 - big * d, p0 - big * d - big * n, p0 + big * d - big * n])


def wedge(yaw_deg: float, u_lo: float, u_hi: float, L1: float) -> Polygon:
    """Body-xy region whose image in the view lies in [u_lo, u_hi] (axis-plane)."""
    t = np.deg2rad(yaw_deg)
    c, s = np.cos(t), np.sin(t)
    out = None
    # u >= u_lo  <=>  u_lo*xf + L1*yf + u_lo*L1 <= 0 ;  u <= u_hi  <=>  -(u_hi*xf + L1*yf + u_hi*L1) <= 0
    for u0, sign in ((u_lo, 1.0), (u_hi, -1.0)):
        nx = sign * (u0 * c + L1 * s)      # xf = c x - s y ; yf = s x + c y
        ny = sign * (-u0 * s + L1 * c)
        hp = _halfplane(nx, ny, sign * u0 * L1)
        out = hp if out is None else out.intersection(hp)
    return out


def _span_at(poly: Polygon, eh: np.ndarray, th: np.ndarray, e: float) -> tuple[float, float]:
    """t-interval of ``poly`` on the line of constant QR depth e (empty -> (0, 0))."""
    from shapely.geometry import LineString

    a, b = e * eh - 500 * th, e * eh + 500 * th
    inter = poly.intersection(LineString([a, b]))
    if inter.is_empty:
        return 0.0, 0.0
    xs = np.array(inter.coords) if inter.geom_type == "LineString" else np.vstack([np.array(g.coords) for g in inter.geoms])
    ts = xs @ th
    return float(ts.min()), float(ts.max())


def compute_layout(cfg: Cfg, yaw_qr: float | None = None, strict: bool = True) -> Layout:
    o, q, t, s = cfg.optics, cfg.qr, cfg.text, cfg.sculpture
    L1, L2 = float(o.source_distance), float(o.screen_distance)
    yaw = {"jared": float(cfg.states.jared), "vogler": float(cfg.states.vogler),
           "qr": float(cfg.states.qr if yaw_qr is None else yaw_qr)}
    n = 17 + 4 * int(q.version)
    a_w = (n / 2.0 + float(q.quiet_modules)) * float(q.module)
    z_floor = float(s.floor)
    z_wb = z_floor + float(s.sill)
    z_wt = z_wb + 2 * a_w
    z_slab = z_wt + float(s.lintel)
    z_base = z_slab + float(s.slab)
    h_s = z_base if o.source_height == "auto" else float(o.source_height)

    W = float(t.width)
    # image offsets that centre the equal-depth letter ridge on the turntable axis
    o_auto = (L1 - np.hypot(L1, W)) / 2.0
    o_j = o_auto if t.offset_jared == "auto" else float(t.offset_jared)
    o_v = -o_auto if t.offset_vogler == "auto" else float(t.offset_vogler)
    mu = float(s.plinth_margin)
    uj = (o_j - W / 2 - mu, o_j + W / 2 + mu)
    uv = (o_v - W / 2 - mu, o_v + W / 2 + mu)
    kite = wedge(yaw["jared"], *uj, L1).intersection(wedge(yaw["vogler"], *uv, L1))

    lay = Layout(L1=L1, L2=L2, h_s=h_s, yaw=yaw, n=n, module=float(q.module), quiet=float(q.quiet_modules),
                 a_w=a_w, d_L=float(q.lattice_depth), e_f=0.0, e_L=0.0, e_n=0.0, w_f=0.0, w_n=0.0,
                 a_n=0.0, zn_lo=0.0, zn_hi=0.0, z_floor=z_floor, z_wb=z_wb, z_wt=z_wt, z_slab=z_slab,
                 z_base=z_base, width=W, cap=float(t.cap_height), o_j=o_j, o_v=o_v, u_plinth=uj, kite=kite)
    eh, th = lay.qr_axes()
    rail = float(q.frame_rail)
    w_f = 2 * (a_w + rail)
    es = np.arange(-150.0, 150.0, 0.25)
    spans = np.array([_span_at(kite, eh, th, e) for e in es])
    fits_f = (spans[:, 0] <= -w_f / 2) & (spans[:, 1] >= w_f / 2)
    if not fits_f.any():
        if strict:
            raise ValueError("lattice plate does not fit inside the plinth footprint; "
                             "increase text.width / plinth_margin or reduce qr.module")
        lay.notes["fits"] = False
        return lay
    e_f = float(es[fits_f].max())          # as far from the source as the plate still fits
    e_L = e_f - lay.d_L / 2.0
    # entrance: smallest opening that clears the QR ray pyramid by entrance_margin
    em, e_n = float(s.entrance_margin), None
    for e in es:
        scale = (L1 + e) / (L1 + e_L)
        a_n = a_w * scale + em
        if spans[np.searchsorted(es, e), 0] <= -(a_n + rail) and spans[np.searchsorted(es, e), 1] >= a_n + rail:
            e_n, w_n = float(e), 2 * (a_n + rail)
            break
    if e_n is None or e_n >= e_f - 10:
        if strict:
            raise ValueError("no room for the entrance aperture")
        lay.notes["fits"] = False
        return lay
    scale = (L1 + e_n) / (L1 + e_L)
    lay.e_f, lay.e_L, lay.e_n, lay.w_f, lay.w_n = e_f, e_L, e_n, w_f, w_n
    lay.a_n = a_w * scale + em
    lay.zn_lo = h_s + (z_wb - h_s) * scale - em
    lay.zn_hi = min(h_s + (z_wt - h_s) * scale + em, z_slab - 0.5)
    # clip the kite by the two faces (half-planes e >= e_n, e <= e_f)
    clip = _halfplane(-eh[0], -eh[1], e_n).intersection(_halfplane(eh[0], eh[1], -e_f))
    lay.plinth = kite.intersection(clip)
    lay.notes.update({
        "fits": True,
        "plinth_sweep_radius": float(np.max(np.hypot(*np.array(lay.plinth.exterior.coords).T))),
        "kite_vertices": [list(map(float, p)) for p in list(kite.exterior.coords)[:-1]],
        "qr_screen_size": float(n * q.module * lay.lam_qr()),
        "qr_module_on_screen": float(q.module * lay.lam_qr()),
        "text_width_on_screen": float(W * lay.M0),
        "cap_height_on_screen": float(lay.cap * lay.M0),
        "penumbra_at_lattice_object_mm": float(o.emitter.size * (L2 - e_L) / (L1 + L2)),
    })
    return lay
