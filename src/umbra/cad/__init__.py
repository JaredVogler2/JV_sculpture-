"""CadQuery part builders for UMBRA MECHANICA.

Mechanism parts live in gears / cam / turntable / base / shutter / lighting /
calibration and are collected by ``mech_assembly``.  Builders construct each
part in an assembly-local frame (normally the fixed optical frame at the
reference pose) and describe, as a list of ``ops``, how to bring it into its
print orientation resting on z = 0.  CadQuery is imported lazily so that
``import umbra.cad`` stays cheap.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Callable

import numpy as np


@dataclass
class Part:
    """One manufactured part.

    ``body`` is the solid in its assembly-local frame; ``print_ops`` turn it
    into the print orientation; ``place`` maps (body, cam_deg) to the fixed
    optical frame (None = body is already in the fixed frame and static).
    """
    name: str
    body: object
    print_ops: list = field(default_factory=list)
    place: Callable | None = None
    quantity: int = 1
    material: str = "PLA+ black"
    print_orientation: str = ""
    supports: str = "none"
    notes: str = ""
    printed: bool = True
    infill: float = 0.25           # effective solid fraction used for the mass estimate


def apply_ops(shape, ops):
    """Apply [("rx"|"ry"|"rz", deg) | ("t", (x, y, z))] to a Workplane."""
    axes = {"rx": (1, 0, 0), "ry": (0, 1, 0), "rz": (0, 0, 1)}
    for op, val in ops:
        if op == "t":
            shape = shape.translate(tuple(float(v) for v in val))
        else:
            shape = shape.rotate((0, 0, 0), axes[op], float(val))
    return shape


def to_print(part: Part):
    """Part in print orientation, dropped onto z = 0 and centred in x / y."""
    s = apply_ops(part.body, part.print_ops)
    bb = s.val().BoundingBox()
    return s.translate((-0.5 * (bb.xmin + bb.xmax), -0.5 * (bb.ymin + bb.ymax), -bb.zmin))


def box(x0, x1, y0, y1, z0, z1):
    import cadquery as cq
    return (cq.Workplane("XY").workplane(offset=float(z0))
            .center(0.5 * (x0 + x1), 0.5 * (y0 + y1)).rect(abs(x1 - x0), abs(y1 - y0))
            .extrude(float(z1 - z0)))


def cyl(r, z0, z1, x=0.0, y=0.0):
    import cadquery as cq
    return cq.Workplane("XY").workplane(offset=float(z0)).center(float(x), float(y)).circle(float(r)).extrude(float(z1 - z0))


def cyl_x(r, x0, x1, y=0.0, z=0.0):
    """Cylinder with its axis along X."""
    import cadquery as cq
    c = cq.Workplane("XY").circle(float(r)).extrude(float(x1 - x0)).rotate((0, 0, 0), (0, 1, 0), 90.0)
    return c.translate((float(x0), float(y), float(z)))


def cyl_y(r, y0, y1, x=0.0, z=0.0):
    """Cylinder with its axis along Y."""
    import cadquery as cq
    c = cq.Workplane("XY").circle(float(r)).extrude(float(y1 - y0)).rotate((0, 0, 0), (1, 0, 0), -90.0)
    return c.translate((float(x), float(y0), float(z)))


def ring(r_out, r_in, z0, z1, x=0.0, y=0.0):
    return cyl(r_out, z0, z1, x, y).cut(cyl(r_in, z0 - 0.01, z1 + 0.01, x, y))


def prism(points, z0, z1):
    import cadquery as cq
    return (cq.Workplane("XY").workplane(offset=float(z0))
            .polyline([tuple(map(float, p)) for p in points]).close().extrude(float(z1 - z0)))


def rounded_rect(sx, sy, r, z0, z1, x=0.0, y=0.0):
    import cadquery as cq
    wp = cq.Workplane("XY").workplane(offset=float(z0)).center(float(x), float(y)).rect(float(sx), float(sy))
    solid = wp.extrude(float(z1 - z0))
    return solid.edges("|Z").fillet(float(r)) if r > 0 else solid


def hexagon(across_flats, z0, z1, x=0.0, y=0.0, angle=0.0):
    import cadquery as cq
    r = across_flats / np.sqrt(3.0)
    pts = [(x + r * np.cos(np.radians(angle + 60 * k)), y + r * np.sin(np.radians(angle + 60 * k)))
           for k in range(6)]
    return prism(pts, z0, z1)


def arc_sector(r_in, r_out, a0_deg, a1_deg, z0, z1, n=None):
    """Annular sector between two azimuths (degrees, a1 > a0)."""
    n = n or max(4, int(abs(a1_deg - a0_deg) / 3.0) + 2)
    a = np.radians(np.linspace(a0_deg, a1_deg, n))
    pts = [(r_out * np.cos(t), r_out * np.sin(t)) for t in a] + [(r_in * np.cos(t), r_in * np.sin(t)) for t in a[::-1]]
    return prism(pts, z0, z1)


def union_all(shapes):
    out = None
    for s in shapes:
        if s is None:
            continue
        out = s if out is None else out.union(s)
    return out


def text_cut(body, text, size, depth, x, y, z_top, angle=0.0, font_path=None):
    """Engrave text into a horizontal top surface at z_top; returns the body unchanged on failure."""
    import cadquery as cq
    try:
        kw = {"fontPath": font_path} if font_path else {}
        t = (cq.Workplane("XY").workplane(offset=float(z_top - depth))
             .text(text, float(size), float(depth + 0.01), halign="center", valign="center", **kw))
        t = t.rotate((0, 0, 0), (0, 0, 1), float(angle)).translate((float(x), float(y), 0.0))
        out = body.cut(t)
        return out if out.val().isValid() else body
    except Exception:  # pragma: no cover - font / OCC text failures must not break the build
        return body


M3 = {"clear": 3.4, "tap": 2.6, "head_d": 6.0, "head_h": 3.2, "nut_af": 5.6, "nut_h": 2.6, "csk_d": 6.4}
M4 = {"clear": 4.5, "tap": 3.4, "head_d": 7.4, "head_h": 4.2, "nut_af": 7.1, "nut_h": 3.4}
