"""Optical sculpture: letter cap, plinth shell and QR lattice plate (exact BREP).

Three printed parts that screw together into ONE rigid body:

* ``cap``     - lid slab + the two-word letter cells (print slab-down);
* ``plinth``  - hollow hexagonal shell (floor + walls + entrance frame) that
                reads as a solid block from the JARED and VOGLER directions
                (print floor-down);
* ``lattice`` - the QR stencil plate, a perspective prism whose every wall
                lies on a ray through the emitter in the QR state (print flat).

All shapes are returned in the BODY frame (z = 0 at the platter top).
"""
from __future__ import annotations

from dataclasses import dataclass, field

import cadquery as cq
import numpy as np
from shapely import affinity
from shapely.geometry import MultiPoint, Polygon, box
from shapely.ops import unary_union

from ..coneprism import cone_prism_solid, view_mapper
from ..glyphs import WordLayout, layout_word
from ..layout import Layout
from .. import qr as qrmod


# --------------------------------------------------------------- targets ---
def word_layouts(cfg, lay: Layout) -> dict[str, WordLayout]:
    t = cfg.text
    kw = dict(font_path=t.font, cap_height=lay.cap, width=lay.width,
              x_scale_limits=tuple(t.x_scale_limits), flatten_tol=float(t.flatten_tol))
    return {"jared": layout_word(t.jared, **kw).shifted(lay.o_j),
            "vogler": layout_word(t.vogler, **kw).shifted(lay.o_v)}


def qr_plan(cfg, lay: Layout) -> tuple[qrmod.TiePlan, dict]:
    q = cfg.qr
    eccs = ("M", "L") if q.ecc == "auto" else (str(q.ecc),)
    masks = range(8) if q.mask == "auto" else (int(q.mask),)
    best, table = qrmod.select_symbol(q.payload, int(q.version), eccs, masks, quiet=float(q.quiet_modules))
    m = qrmod.make_matrix(q.payload, int(q.version), best["ecc"], best["mask"])
    return qrmod.plan_ties(m, float(q.quiet_modules)), {"best": best, "table": table}


def tie_widths(cfg) -> dict:
    q = cfg.qr
    return {"data": float(q.tie_width), "quiet": float(q.tie_width), "finder": float(q.tie_width_fine)}


# ----------------------------------------------------------------- cells ---
@dataclass
class Cell:
    i: int                         # JARED letter index
    j: int                         # VOGLER letter index
    name: str                      # e.g. "J-R"
    solid: cq.Shape
    volume: float
    footprint: Polygon             # body xy hull at the slab
    depth_mismatch: float          # depth(JARED view) - depth(VOGLER view) of the centroid
    dropped_volume: float = 0.0    # floating fragments removed


def _extend_below(poly, depth: float = 1.0):
    """Add a skirt below the baseline so the cell bites into the slab."""
    minx, _, maxx, _ = poly.bounds
    return unary_union([poly, box(minx, -depth, maxx, 0.0)])


def build_cells(cfg, lay: Layout, words: dict[str, WordLayout], reach: float = 130.0) -> list[Cell]:
    mj, mv = view_mapper(lay, lay.yaw["jared"]), view_mapper(lay, lay.yaw["vogler"])
    cj = [cone_prism_solid(_extend_below(l.poly), mj, -reach, reach) for l in words["jared"].letters]
    cv = [cone_prism_solid(_extend_below(l.poly), mv, -reach, reach) for l in words["vogler"].letters]
    cells: list[Cell] = []
    for i, a in enumerate(cj):
        for j, b in enumerate(cv):
            common = a.intersect(b)
            solids = [s for s in common.Solids() if s.Volume() > 2.0]
            if not solids:
                continue
            # a fragment is grounded when it reaches the slab top plane
            grounded = [s for s in solids if s.BoundingBox().zmin <= lay.z_base + 1e-3]
            dropped = sum(s.Volume() for s in solids) - sum(s.Volume() for s in grounded)
            if not grounded:
                continue
            shape = grounded[0] if len(grounded) == 1 else cq.Compound.makeCompound(grounded)
            pts = np.array([[v.X, v.Y] for v in shape.Vertices() if v.Z <= lay.z_base + 0.5])
            c = shape.Center()
            name = f"{words['jared'].text[i]}-{words['vogler'].text[j]}"
            # depth in JARED view = x_body ; depth in VOGLER view (yaw 90) = -y_body
            cells.append(Cell(i, j, name, shape, float(sum(s.Volume() for s in grounded)),
                              MultiPoint(pts).convex_hull, float(c.x - (-c.y)), float(dropped)))
    return cells


def tessellate(shape: cq.Shape, tol: float = 0.02) -> tuple[np.ndarray, np.ndarray]:
    v, f = shape.tessellate(tol, 0.2)
    return np.array([[p.x, p.y, p.z] for p in v]), np.array(f, dtype=np.int64)


# ------------------------------------------------------------------- cap ---
def ridge_polygon(lay: Layout, cells: list[Cell], margin: float) -> Polygon:
    hull = unary_union([c.footprint for c in cells]).convex_hull.buffer(margin, join_style=2)
    return hull.intersection(lay.kite)


def _ring_pts(coords, tol: float = 1e-4) -> list[tuple[float, float]]:
    """Drop duplicate / near-coincident vertices (OCC rejects zero-length edges)."""
    pts = [tuple(map(float, p)) for p in list(coords)[:-1]]
    out: list[tuple[float, float]] = []
    for p in pts:
        if not out or (abs(p[0] - out[-1][0]) > tol or abs(p[1] - out[-1][1]) > tol):
            out.append(p)
    while len(out) > 1 and abs(out[0][0] - out[-1][0]) <= tol and abs(out[0][1] - out[-1][1]) <= tol:
        out.pop()
    return out


def _extrude(poly, z0: float, z1: float) -> cq.Workplane:
    """Extrude a shapely (Multi)Polygon between two z levels."""
    geoms = list(poly.geoms) if hasattr(poly, "geoms") else [poly]
    result = None
    for g in geoms:
        g = g.simplify(1e-4, preserve_topology=True)
        if g.is_empty or g.area < 1e-3:
            continue
        wp = cq.Workplane("XY").workplane(offset=z0).polyline(_ring_pts(g.exterior.coords)).close().extrude(z1 - z0)
        for hole in g.interiors:
            hp = _ring_pts(hole.coords)
            if len(hp) >= 3:
                wp = wp.cut(cq.Workplane("XY").workplane(offset=z0 - 0.01).polyline(hp).close().extrude(z1 - z0 + 0.02))
        result = wp if result is None else result.union(wp, clean=False)
    return result


def lid_polygon(lay: Layout, cells: list[Cell], cfg) -> Polygon:
    """Lid = plinth footprint (+ lip over the lattice plate) united with the letter ridge."""
    s = cfg.sculpture
    eh, _ = lay.qr_axes()
    from ..layout import _halfplane
    body = lay.kite.intersection(_halfplane(-eh[0], -eh[1], lay.e_n)).intersection(
        _halfplane(eh[0], eh[1], -(lay.e_f + float(s.plate_lip))))
    return unary_union([body, ridge_polygon(lay, cells, float(s.ridge_margin))])


def build_cap(cfg, lay: Layout, cells: list[Cell]) -> cq.Workplane:
    lid = lid_polygon(lay, cells, cfg)
    cap = _extrude(lid, lay.z_slab, lay.z_base)
    for c in cells:
        cap = cap.union(cq.Workplane(obj=c.solid), clean=False)
    return cap


# ---------------------------------------------------------------- plinth ---
def _et_poly(lay: Layout, e0: float, e1: float, t0: float, t1: float) -> Polygon:
    """Rectangle given in QR-frame coordinates -> body xy polygon."""
    c = lay.et_to_body(np.array([e0, e1, e1, e0]), np.array([t0, t0, t1, t1]))
    return Polygon(c)


def boss_centres(cfg, lay: Layout) -> list[np.ndarray]:
    """Lid-screw boss centres (body xy): two side corners + two far wall ends."""
    s = cfg.sculpture
    b, wall, c = float(s.boss), float(s.wall), float(s.plate_clearance)
    eh, th = lay.qr_axes()
    verts = np.array(lay.kite.exterior.coords)[:-1]
    out = []
    for sgn in (+1, -1):                     # side vertices of the kite (max |t|)
        v = verts[np.argmax(sgn * (verts @ th))]
        inward = -v / np.linalg.norm(v)
        out.append(v + inward * (wall * 1.6 + b * 0.75))
    e_b = lay.e_f - lay.d_L - c - b / 2.0    # behind the plate, outside the ray pyramid
    clear = lay.a_w * (lay.L1 + e_b) / (lay.L1 + lay.e_L) + 1.5 + b / 2.0
    for sgn in (+1, -1):
        out.append(e_b * eh + sgn * clear * th)
    return out


def boss_polys(cfg, lay: Layout) -> list[Polygon]:
    """Boss outlines as squares aligned with the QR frame (so the two far bosses keep
    their full clearance from the QR ray bundle)."""
    b = float(cfg.sculpture.boss) / 2.0
    eh, th = lay.qr_axes()
    return [Polygon([c + b * (sa * eh + sb * th) for sa, sb in ((-1, -1), (1, -1), (1, 1), (-1, 1))])
            for c in boss_centres(cfg, lay)]


def build_plinth(cfg, lay: Layout, mount: dict | None = None) -> cq.Workplane:
    from ..layout import _halfplane
    s = cfg.sculpture
    wall, c, lip = float(s.wall), float(s.plate_clearance), float(s.plate_lip)
    tongue, b = float(s.plate_tongue), float(s.boss)
    eh, th = lay.qr_axes()
    hp_near = _halfplane(-eh[0], -eh[1], lay.e_n)                       # e >= e_n
    k_n = lay.kite.intersection(hp_near)
    e_cut = lay.e_f - lay.d_L - c
    shell_region = k_n.intersection(_halfplane(eh[0], eh[1], -e_cut))    # e <= e_cut
    ring = k_n.difference(k_n.buffer(-wall, join_style=2)).intersection(shell_region)
    walls2d = unary_union([ring] + [bp.intersection(shell_region) for bp in boss_polys(cfg, lay)])
    floor2d = k_n.intersection(_halfplane(eh[0], eh[1], -(lay.e_f + lip)))
    body = _extrude(floor2d, 0.0, lay.z_floor)
    body = body.union(_extrude(walls2d, lay.z_floor - 0.01, lay.z_slab), clean=False)
    # entrance aperture through the near wall, open to the top: the lid underside is its
    # upper edge, so the shell prints without any bridge (a 62 mm lintel would sag)
    ap = _et_poly(lay, lay.e_n - 1.0, lay.e_n + wall + 1.0, -lay.a_n, lay.a_n)
    body = body.cut(_extrude(ap, lay.zn_lo, lay.z_slab + 0.01))
    # floor groove for the lattice plate tongue
    groove = _et_poly(lay, e_cut, lay.e_f + c, -lay.w_f / 2 - c, lay.w_f / 2 + c)
    body = body.cut(_extrude(groove, lay.z_floor - tongue - c, lay.z_floor + 0.01))
    # lid screw pilot holes in the bosses
    pilot = float(s.lid_screw.pilot)
    for ctr in boss_centres(cfg, lay):
        body = body.cut(cq.Workplane("XY").workplane(offset=lay.z_slab - float(s.lid_screw.depth))
                        .center(float(ctr[0]), float(ctr[1])).circle(pilot / 2).extrude(float(s.lid_screw.depth) + 0.1))
    if mount:
        body = _cut_mount(body, lay, mount)
    return body.clean()


def _cut_mount(body: cq.Workplane, lay: Layout, mount: dict) -> cq.Workplane:
    """Keyed turntable interface: dowel sockets from below + screw holes with counterbores."""
    for (x, y) in mount.get("pin_positions", []):
        body = body.cut(cq.Workplane("XY").center(x, y).circle(mount["pin_socket_diameter"] / 2)
                        .extrude(mount["pin_socket_depth"]))
    for (x, y) in mount.get("screw_positions", []):
        body = body.cut(cq.Workplane("XY").center(x, y).circle(mount["screw_clearance"] / 2).extrude(lay.z_floor + 0.1))
        body = body.cut(cq.Workplane("XY").workplane(offset=lay.z_floor - mount["head_recess"])
                        .center(x, y).circle(mount["head_diameter"] / 2).extrude(mount["head_recess"] + 0.1))
    if mount.get("axis_pocket_diameter", 0) > 0:
        body = body.cut(cq.Workplane("XY").circle(mount["axis_pocket_diameter"] / 2).extrude(mount["axis_pocket_depth"]))
    return body


# --------------------------------------------------------------- lattice ---
def lattice_outline(cfg, lay: Layout, plan) -> tuple[object, dict]:
    """Lattice plate outline in lattice-plane mm (x = QR-frame t, y = z - z_centre)."""
    q, s = cfg.qr, cfg.sculpture
    zc = 0.5 * (lay.z_wb + lay.z_wt)
    inner, win = qrmod.lattice_polygon(plan, lay.module, tie_widths(cfg), float(q.gusset), rail=0.0,
                                       include_frame=False)
    assert abs(win - lay.a_w) < 1e-6
    t = float(s.plate_tongue)
    outer = box(-lay.w_f / 2, lay.z_floor - t - zc, lay.w_f / 2, lay.z_slab + t - zc)
    plate = unary_union([outer.difference(box(-win, -win, win, win)), inner])
    comp = float(q.hole_comp)
    if comp:
        plate = plate.buffer(-comp, join_style=2)
    return plate, {"z_centre": zc, "window_half": win}


def build_lattice(cfg, lay: Layout, plan) -> cq.Shape:
    plate, meta = lattice_outline(cfg, lay, plan)
    k = (lay.L1 + lay.e_L) / lay.L1
    ax = affinity.affine_transform(plate, [1 / k, 0, 0, 1 / k, 0, (meta["z_centre"] - lay.h_s) / k])
    return cone_prism_solid(ax, view_mapper(lay, lay.yaw["qr"]), lay.e_f - lay.d_L, lay.e_f)


def build_cap_full(cfg, lay: Layout, cells: list[Cell]) -> cq.Workplane:
    """Cap with the plate groove and countersunk lid-screw holes."""
    s = cfg.sculpture
    c, tongue = float(s.plate_clearance), float(s.plate_tongue)
    cap = build_cap(cfg, lay, cells)
    groove = _et_poly(lay, lay.e_f - lay.d_L - c, lay.e_f + c, -lay.w_f / 2 - c, lay.w_f / 2 + c)
    cap = cap.cut(_extrude(groove, lay.z_slab - 0.01, lay.z_slab + tongue + c))
    clr, head = float(s.lid_screw.clearance), float(s.lid_screw.head)
    for ctr in boss_centres(cfg, lay):
        x, y = float(ctr[0]), float(ctr[1])
        cap = cap.cut(cq.Workplane("XY").workplane(offset=lay.z_slab - 0.1).center(x, y).circle(clr / 2)
                      .extrude(lay.z_base - lay.z_slab + 0.2))
        cone = cq.Solid.makeCone(clr / 2, head / 2, (head - clr) / 2, cq.Vector(x, y, lay.z_base - (head - clr) / 2),
                                 cq.Vector(0, 0, 1))
        cap = cap.cut(cq.Workplane(obj=cone))
    return cap
