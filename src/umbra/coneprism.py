"""Perspective ("cone") prisms: exact BREP solids whose side walls lie on rays
through the light source.

A shapely polygon (with holes) authored in axis-plane image coordinates is
swept between two depth planes; every side face is a planar quad containing
the emitter position, so the solid casts exactly the authored outline for a
point source at the design position.  Used for the letter cells and for the
QR lattice.  The same vertex data can be emitted as a triangle mesh.
"""
from __future__ import annotations

from typing import Callable

import numpy as np
from shapely.geometry import MultiPolygon, Polygon
from shapely.geometry.polygon import orient

from .layout import Layout, rz


def view_mapper(lay: Layout, state_yaw_deg: float) -> Callable[[np.ndarray, float], np.ndarray]:
    """Return f(uv_axis_plane (N,2), depth d) -> body-frame points (N,3).

    (u, v) are axis-plane image coordinates with v = 0 at the text baseline
    (= emitter height); d is the fixed-frame x of the point in that state.
    """
    Rinv = rz(-state_yaw_deg)
    L1, hs = lay.L1, lay.h_s

    def f(uv: np.ndarray, d: float) -> np.ndarray:
        uv = np.atleast_2d(np.asarray(uv, float))
        k = (d + L1) / L1
        pf = np.stack([np.full(len(uv), d), -uv[:, 0] * k, hs + uv[:, 1] * k], axis=1)
        return pf @ Rinv.T

    return f


def _rings(poly: Polygon) -> list[np.ndarray]:
    poly = orient(poly, 1.0)  # exterior CCW, holes CW
    return [np.asarray(poly.exterior.coords)[:-1]] + [np.asarray(r.coords)[:-1] for r in poly.interiors]


def _clean(geom, tol: float = 1e-4):
    """Polygons of a geometry, simplified just enough to drop duplicate/collinear points."""
    g = geom.buffer(0)
    polys = list(g.geoms) if isinstance(g, MultiPolygon) or hasattr(g, "geoms") else [g]
    out = []
    for p in polys:
        if p.is_empty or p.area < 1e-6:
            continue
        p = p.simplify(tol, preserve_topology=True)
        if not p.is_empty and p.geom_type == "Polygon":
            out.append(p)
    return out


def cone_prism_solid(geom, mapper, d0: float, d1: float):
    """Exact OCC solid (cq.Shape: Solid or Compound) of the swept polygon(s)."""
    import cadquery as cq
    from OCP.BRepBuilderAPI import (BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon,
                                    BRepBuilderAPI_MakeSolid, BRepBuilderAPI_Sewing)
    from OCP.BRepLib import BRepLib
    from OCP.gp import gp_Pnt
    from OCP.TopAbs import TopAbs_SHELL
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS

    def wire(pts3: np.ndarray):
        mk = BRepBuilderAPI_MakePolygon()
        for p in pts3:
            mk.Add(gp_Pnt(float(p[0]), float(p[1]), float(p[2])))
        mk.Close()
        return mk.Wire()

    solids = []
    for poly in _clean(geom):
        rings = _rings(poly)
        sew = BRepBuilderAPI_Sewing(1e-5)
        for d in (d0, d1):
            mk = BRepBuilderAPI_MakeFace(wire(mapper(rings[0], d)), True)
            for hole in rings[1:]:
                mk.Add(wire(mapper(hole, d)))
            sew.Add(mk.Face())
        for ring in rings:
            a, b = mapper(ring, d0), mapper(ring, d1)
            k = len(ring)
            for i in range(k):
                j = (i + 1) % k
                sew.Add(BRepBuilderAPI_MakeFace(wire(np.array([a[i], a[j], b[j], b[i]])), True).Face())
        sew.Perform()
        shape = sew.SewedShape()
        exp = TopExp_Explorer(shape, TopAbs_SHELL)
        if not exp.More():
            raise RuntimeError("cone prism: sewing produced no closed shell")
        mk = BRepBuilderAPI_MakeSolid(TopoDS.Shell_s(exp.Current()))
        solid = mk.Solid()
        BRepLib.OrientClosedSolid_s(solid)
        solids.append(cq.Shape.cast(solid))
    if not solids:
        raise ValueError("cone prism: empty geometry")
    return solids[0] if len(solids) == 1 else cq.Compound.makeCompound(solids)


def cone_prism_mesh(geom, mapper, d0: float, d1: float) -> tuple[np.ndarray, np.ndarray]:
    """Watertight triangle mesh (vertices, faces) of the same swept polygon(s)."""
    import mapbox_earcut as earcut  # shipped with trimesh's optional deps

    verts, faces, base = [], [], 0
    for poly in _clean(geom):
        rings = _rings(poly)
        pts2 = np.vstack(rings)
        ends = np.cumsum([len(r) for r in rings]).astype(np.uint32)
        tri = earcut.triangulate_float64(pts2, ends).reshape(-1, 3)
        n = len(pts2)
        verts += [mapper(pts2, d0), mapper(pts2, d1)]
        faces += [base + tri, base + n + tri[:, ::-1]]
        start = 0
        for r in rings:
            k = len(r)
            i = np.arange(k) + start
            j = np.roll(i, -1)
            faces += [base + np.stack([i, j + n, j], 1), base + np.stack([i, i + n, j + n], 1)]
            start += k
        base += 2 * n
    return np.vstack(verts), np.vstack(faces)
