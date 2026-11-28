"""Vector glyph outlines -> shapely polygons, fitted to a word box.

Coordinates returned by :func:`layout_word` are "axis-plane" millimetres:
u to the right (reading direction), v up, baseline at v = 0, word ink
centred on u = 0.  The axis plane is the plane x = 0 of the fixed optical
frame, so screen millimetres = axis-plane millimetres * (L1 + L2) / L1.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from functools import lru_cache
from pathlib import Path

import numpy as np
from fontTools.pens.basePen import BasePen
from fontTools.ttLib import TTFont
from shapely import affinity
from shapely.geometry import MultiPolygon, Polygon
from shapely.ops import unary_union

from .config import resolve_path


class _FlattenPen(BasePen):
    """Collect contours as polylines, subdividing curves adaptively."""

    def __init__(self, glyph_set, tol: float):
        super().__init__(glyph_set)
        self.tol = tol
        self.contours: list[list[tuple[float, float]]] = []
        self._cur: list[tuple[float, float]] = []

    def _moveTo(self, pt):
        self._cur = [pt]

    def _lineTo(self, pt):
        self._cur.append(pt)

    def _curveToOne(self, p1, p2, p3):
        p0 = self._cur[-1]
        pts = np.array([p0, p1, p2, p3], dtype=float)
        # control polygon length bounds curve length; pick segment count so
        # the chord error (~ L^2/(8R)) stays below tol.
        d = np.abs(pts[0] - 2 * pts[1] + pts[2]).max() + np.abs(pts[1] - 2 * pts[2] + pts[3]).max()
        n = max(2, int(np.ceil(np.sqrt(0.75 * d / max(self.tol, 1e-9)))))
        t = np.linspace(0.0, 1.0, n + 1)[1:, None]
        c = ((1 - t) ** 3) * pts[0] + 3 * ((1 - t) ** 2) * t * pts[1] + 3 * (1 - t) * t**2 * pts[2] + t**3 * pts[3]
        self._cur.extend(map(tuple, c))

    def _closePath(self):
        if len(self._cur) >= 3:
            self.contours.append(self._cur)
        self._cur = []

    def _endPath(self):
        self._closePath()


@lru_cache(maxsize=8)
def _font(path: str) -> TTFont:
    return TTFont(path)


def font_info(font_path: str | Path) -> dict:
    f = _font(str(resolve_path(font_path)))
    name = f["name"]
    os2 = f["OS/2"]
    return {
        "file": str(font_path),
        "family": name.getDebugName(1),
        "subfamily": name.getDebugName(2),
        "full_name": name.getDebugName(4),
        "version": name.getDebugName(5),
        "license": name.getDebugName(13),
        "license_url": name.getDebugName(14),
        "units_per_em": f["head"].unitsPerEm,
        "cap_height_units": getattr(os2, "sCapHeight", None),
        "weight_class": os2.usWeightClass,
    }


def glyph_polygon(font_path: str | Path, char: str, tol_units: float = 1.0) -> tuple[MultiPolygon, float]:
    """Return (polygon in font units, advance width) for one character."""
    f = _font(str(resolve_path(font_path)))
    gname = f.getBestCmap()[ord(char)]
    gs = f.getGlyphSet()
    pen = _FlattenPen(gs, tol_units)
    gs[gname].draw(pen)
    shape = Polygon()
    for c in pen.contours:
        p = Polygon(c)
        if not p.is_valid:
            p = p.buffer(0)
        shape = shape.symmetric_difference(p)  # even-odd fill: handles counters
    if isinstance(shape, Polygon):
        shape = MultiPolygon([shape])
    return shape, float(f["hmtx"][gname][0])


@dataclass
class Letter:
    char: str
    poly: MultiPolygon          # axis-plane mm, baseline v = 0
    index: int

    @property
    def bounds(self):
        return self.poly.bounds

    @property
    def centre_u(self) -> float:
        b = self.poly.bounds
        return 0.5 * (b[0] + b[2])


@dataclass
class WordLayout:
    text: str
    letters: list[Letter]
    cap_height: float
    width: float
    x_scale: float
    tracking: float             # extra gap added between letters, mm
    min_gap: float              # smallest ink gap between neighbours, mm
    font: dict = field(default_factory=dict)

    @property
    def union(self):
        return unary_union([l.poly for l in self.letters])

    def shifted(self, du: float, dv: float = 0.0) -> "WordLayout":
        letters = [Letter(l.char, affinity.translate(l.poly, du, dv), l.index) for l in self.letters]
        return WordLayout(self.text, letters, self.cap_height, self.width, self.x_scale,
                          self.tracking, self.min_gap, self.font)


def layout_word(text: str, font_path: str | Path, cap_height: float, width: float | None,
                x_scale_limits=(0.86, 1.06), flatten_tol: float = 0.02) -> WordLayout:
    """Lay out an uppercase word with the baseline at v = 0, centred on u = 0.

    The word's ink width is fitted to ``width`` by horizontal glyph scaling
    within ``x_scale_limits`` and uniform tracking for the remainder.
    """
    info = font_info(font_path)
    f = _font(str(resolve_path(font_path)))
    gs_h, _ = glyph_polygon(font_path, "H")
    cap_units = gs_h.bounds[3] - gs_h.bounds[1]
    s = cap_height / cap_units
    tol_units = flatten_tol / s
    raw = [glyph_polygon(font_path, ch, tol_units) for ch in text]

    def place(x_scale: float, tracking: float):
        out, x = [], 0.0
        for k, (poly, adv) in enumerate(raw):
            p = affinity.scale(poly, xfact=s * x_scale, yfact=s, origin=(0, 0))
            out.append(affinity.translate(p, x, 0.0))
            x += adv * s * x_scale + tracking
        return out

    def ink_width(polys):
        return polys[-1].bounds[2] - polys[0].bounds[0]

    x_scale, tracking = 1.0, 0.0
    if width is not None:
        w0 = ink_width(place(1.0, 0.0))
        x_scale = float(np.clip(width / w0, *x_scale_limits))
        w1 = ink_width(place(x_scale, 0.0))
        tracking = (width - w1) / max(len(text) - 1, 1)
    polys = place(x_scale, tracking)
    u0 = 0.5 * (polys[0].bounds[0] + polys[-1].bounds[2])
    polys = [affinity.translate(p, -u0, -gs_h.bounds[1] * s) for p in polys]
    gaps = [polys[k + 1].distance(polys[k]) for k in range(len(polys) - 1)]
    letters = [Letter(ch, p if isinstance(p, MultiPolygon) else MultiPolygon([p]), k)
               for k, (ch, p) in enumerate(zip(text, polys))]
    return WordLayout(text, letters, cap_height, ink_width(polys), x_scale, tracking,
                      float(min(gaps)) if gaps else 0.0, info)


def stroke_stats(poly, px: float = 0.05) -> dict:
    """Stroke width statistics (mm) from the medial axis of a rasterised shape."""
    import cv2
    from skimage.morphology import medial_axis

    minx, miny, maxx, maxy = poly.bounds
    w = int(np.ceil((maxx - minx) / px)) + 8
    h = int(np.ceil((maxy - miny) / px)) + 8
    img = rasterize(poly, (minx - 4 * px, miny - 4 * px), px, (h, w))
    skel, dist = medial_axis(img > 0, return_distance=True)
    widths = 2.0 * dist[skel] * px
    widths = widths[widths > 4 * px]
    return {"min": float(np.percentile(widths, 2)), "median": float(np.median(widths)),
            "max": float(widths.max())}


def rasterize(poly, origin: tuple[float, float], px: float, shape: tuple[int, int]) -> np.ndarray:
    """Rasterise a shapely (Multi)Polygon; row 0 is the *bottom* (v = origin[1])."""
    import cv2

    img = np.zeros(shape, dtype=np.uint8)
    geoms = poly.geoms if hasattr(poly, "geoms") else [poly]
    shift = 4  # fixed-point sub-pixel bits for cv2.fillPoly
    for g in geoms:
        if g.is_empty:
            continue
        rings = [np.asarray(g.exterior.coords)] + [np.asarray(r.coords) for r in g.interiors]
        pts = [np.round(((r - np.asarray(origin)) / px - 0.5) * (1 << shift)).astype(np.int32) for r in rings]
        mask = np.zeros(shape, dtype=np.uint8)
        cv2.fillPoly(mask, pts, 255, lineType=cv2.LINE_8, shift=shift)  # even-odd across rings
        img |= mask
    return img
