"""QR symbol generation and stencil-tie planning.

A connected opaque body cannot cast a shadow with isolated dark islands or
with a fully closed bright quiet-zone ring around it (the projection of a
connected set is connected).  The QR lattice therefore needs thin ties.  This
module chooses the symbol variant (ECC level + mask pattern) and the tie set
that minimise optical intrusion:

* ties run only along module grid lines (never through a module centre),
* diagonal-only contacts are joined with a small corner gusset,
* quiet-zone crossings are reported explicitly (never silent).

Module coordinates: row r downwards (0 = top row), column c to the right.
Grid point (r, c) is the top-left corner of module (r, c).
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
import segno
from scipy import ndimage
from shapely.geometry import Polygon, box
from shapely.ops import unary_union

FRAME = -1  # pseudo component id for the window frame


def make_matrix(payload: str, version: int, ecc: str, mask: int) -> np.ndarray:
    """Return the QR module matrix (True = dark), without quiet zone."""
    q = segno.make(payload, version=version, error=ecc.lower(), mask=mask,
                   micro=False, boost_error=False)
    assert q.version == version and q.mask == mask
    return np.array([list(row) for row in q.matrix], dtype=bool)


def function_mask(n: int, version: int) -> np.ndarray:
    """Label map: 1 finder(+separator), 2 timing, 3 alignment, 0 data/format."""
    lab = np.zeros((n, n), dtype=np.uint8)
    lab[6, 8:n - 8] = 2
    lab[8:n - 8, 6] = 2
    for r0, c0 in ((0, 0), (0, n - 8), (n - 8, 0)):
        lab[r0:r0 + 8, c0:c0 + 8] = 1
    if version >= 2:  # single alignment pattern for versions 2..6
        a = n - 7
        lab[a - 2:a + 3, a - 2:a + 3] = 3
    return lab


@dataclass
class Tie:
    kind: str                    # "h" | "v" | "corner"
    line: int                    # row-line (h) or col-line (v); grid row for corner
    a: float                     # start coordinate along the line (modules)
    b: float                     # end coordinate
    comps: tuple[int, int]       # connected component ids (FRAME = -1)
    cost: float
    quiet: float = 0.0           # modules of quiet zone crossed
    cls: str = "data"            # data | finder | quiet | corner (sets the tie width)

    @property
    def length(self) -> float:
        return abs(self.b - self.a)

    @property
    def key(self):
        return (self.kind, self.line, self.a, self.b)


@dataclass
class TiePlan:
    matrix: np.ndarray
    labels: np.ndarray
    n_components: int
    ties: list[Tie]
    quiet: float
    cost: float
    stats: dict = field(default_factory=dict)


# Decoder-informed weights (see docs/feasibility_report.md, "tie screening"):
#  * OpenCV flood-fills each finder ring: ties touching a finder must stay below the
#    binarisation threshold, so they are the fine class and as few as possible;
#  * zxing-cpp needs a closed white path round each finder centre (same remedy);
#  * quiet-zone ties may only start from data modules, mid-side.
DEFAULT_WEIGHTS = {"base": 1.0, "finder": 1.3, "timing": 1.6, "align": 1.2, "quiet": 1.5,
                   "corner": 0.35, "length_exp": 1.15, "max_len": 5.0,
                   "quiet_lines": (8, 17), "ecc_l_penalty": 1.35}


def _dark(m: np.ndarray, r: int, c: int) -> bool:
    n = m.shape[0]
    return bool(m[r, c]) if 0 <= r < n and 0 <= c < n else False


def _comp(lab: np.ndarray, r: int, c: int) -> int:
    n = lab.shape[0]
    return int(lab[r, c]) if 0 <= r < n and 0 <= c < n else 0


def _candidates(m: np.ndarray, lab: np.ndarray, quiet: float, w: dict) -> list[Tie]:
    n = m.shape[0]
    fmask = function_mask(n, (n - 17) // 4)
    out: list[Tie] = []
    qlo, qhi = w["quiet_lines"]
    for horiz in (True, False):
        mm, ll, ff = (m, lab, fmask) if horiz else (m.T, lab.T, fmask.T)
        kind = "h" if horiz else "v"

        def zone(line: int, k: int) -> int:
            z = 0
            for rr in (line - 1, line):
                if 0 <= rr < n and 0 <= k < n:
                    z = max(z, int(ff[rr, k]) if ff[rr, k] != 2 else 0) if ff[rr, k] != 2 else max(z, 4)
            return z  # 0 data, 1 finder, 3 align, 4 timing

        for line in range(n + 1):
            free = [not _dark(mm, line - 1, k) and not _dark(mm, line, k) for k in range(n)]
            k = 0
            while 0 < line < n and k < n:  # never run ties along the symbol outline
                if not free[k]:
                    k += 1
                    continue
                k0 = k
                while k < n and free[k]:
                    k += 1
                k1 = k  # free segments k0..k1-1 between grid points k0..k1
                zones = [zone(line, j) for j in range(k0, k1)]
                wt = {0: w["base"], 1: w["finder"], 3: w["align"], 4: w["timing"]}
                cost = sum(wt[z] for z in zones)
                in_finder = 1 in zones
                behind = {_comp(ll, line - 1, k0 - 1), _comp(ll, line, k0 - 1)} - {0}
                ahead = {_comp(ll, line - 1, k1), _comp(ll, line, k1)} - {0}
                a_ends = [(FRAME, -quiet, quiet)] if k0 == 0 else [(c, float(k0), 0.0) for c in behind]
                b_ends = [(FRAME, n + quiet, quiet)] if k1 == n else [(c, float(k1), 0.0) for c in ahead]
                for ca, xa, qa in a_ends:
                    for cb, xb, qb in b_ends:
                        if ca == cb or (qa and qb):
                            continue
                        qz = qa + qb
                        if qz and (in_finder or not (qlo <= line <= qhi)):
                            continue  # quiet-zone ties: data modules, mid-side only
                        out.append(Tie(kind, line, xa, xb, (ca, cb),
                                       (cost + qz * w["quiet"]) ** w["length_exp"], qz,
                                       "quiet" if qz else ("finder" if in_finder else "data")))
            # straight out from a dark boundary module through the quiet zone
            if qlo <= line <= qhi:
                for k, a, b in ((0, -quiet, 0.0), (n - 1, float(n), n + quiet)):
                    cids = {_comp(ll, line - 1, k), _comp(ll, line, k)} - {0}
                    if any(0 <= rr < n and ff[rr, k] == 1 for rr in (line - 1, line)):
                        continue
                    for cid in cids:
                        out.append(Tie(kind, line, a, b, (FRAME, cid) if a < 0 else (cid, FRAME),
                                       (quiet * w["quiet"]) ** w["length_exp"], quiet, "quiet"))
    for r in range(1, n):  # diagonal-only contacts -> corner gussets
        for c in range(1, n):
            nw, ne, sw, se = m[r - 1, c - 1], m[r - 1, c], m[r, c - 1], m[r, c]
            if nw and se and not ne and not sw and lab[r - 1, c - 1] != lab[r, c]:
                out.append(Tie("corner", r, c, c, (int(lab[r - 1, c - 1]), int(lab[r, c])), w["corner"], 0.0, "corner"))
            if ne and sw and not nw and not se and lab[r - 1, c] != lab[r, c - 1]:
                out.append(Tie("corner", r, c, c, (int(lab[r - 1, c]), int(lab[r, c - 1])), w["corner"], 0.0, "corner"))
    return out


def finder_origins(n: int) -> tuple[tuple[int, int], ...]:
    return ((0, 0), (0, n - 7), (n - 7, 0))


def plan_ties(m: np.ndarray, quiet: float = 4.0, weights: dict | None = None,
              frame_ties_per_side: int = 2, redundancy: bool = True) -> TiePlan:
    """Choose a minimum-cost tie set making lattice + frame one connected body."""
    w = dict(DEFAULT_WEIGHTS, **(weights or {}))
    n = m.shape[0]
    lab, ncomp = ndimage.label(m, structure=[[0, 1, 0], [1, 1, 1], [0, 1, 0]])
    cands = [t for t in _candidates(m, lab, quiet, w) if t.length - t.quiet <= w["max_len"]]
    cands.sort(key=lambda t: (t.cost, t.length, t.key))
    parent = {i: i for i in list(range(1, ncomp + 1)) + [FRAME]}

    def find(x):
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    chosen: list[Tie] = []

    def take(t: Tie):
        chosen.append(t)
        parent[find(t.comps[0])] = find(t.comps[1])

    # 1. finder centres: exactly two fine ties at opposite corners of the 3x3 block,
    #    on the block's own edge lines (clear of the 1:1:3:1:1 scan band centre).
    centre_ids = set()
    for r0, c0 in finder_origins(n):
        cid, rid = int(lab[r0 + 3, c0 + 3]), int(lab[r0, c0])
        centre_ids.add(cid)
        take(Tie("h", r0 + 2, c0 + 1.0, c0 + 2.0, (rid, cid), 1.5, 0.0, "finder"))
        take(Tie("h", r0 + 5, c0 + 5.0, c0 + 6.0, (cid, rid), 1.5, 0.0, "finder"))
    cands = [t for t in cands if not (set(t.comps) & centre_ids)]
    for t in cands:  # 2. Kruskal over everything else
        if find(t.comps[0]) != find(t.comps[1]):
            take(t)
    connected = len({find(i) for i in parent}) == 1

    def side_of(t: Tie) -> str:
        lo = min(t.a, t.b)
        return ("left" if lo < 0 else "right") if t.kind == "h" else ("top" if lo < 0 else "bottom")

    frame_c = [t for t in cands if FRAME in t.comps]
    for side in ("left", "right", "top", "bottom"):  # 3. distributed suspension
        have = [t for t in chosen if FRAME in t.comps and side_of(t) == side]
        pool = [t for t in frame_c if side_of(t) == side and t not in chosen]
        pool.sort(key=lambda t: (t.cost, t.key))
        for t in pool:
            if len(have) >= frame_ties_per_side:
                break
            if all(abs(t.line - h.line) >= 4 for h in have):
                have.append(t)
                chosen.append(t)
    if redundancy:  # 4. a second, preferably non-collinear tie for every leaf island
        deg: dict[int, list[Tie]] = {}
        for t in chosen:
            for cid in t.comps:
                deg.setdefault(cid, []).append(t)
        ring_ids = {int(lab[r0, c0]) for r0, c0 in finder_origins(n)}
        for rid in ring_ids:  # each finder ring: two well separated ties to the data field
            mine = [t for t in deg.get(rid, []) if not (set(t.comps) & centre_ids)]
            opts = [t for t in cands if rid in t.comps and t not in chosen]
            while len(mine) < 2 and opts:
                t = opts.pop(0)
                if all(t.kind != h.kind or abs(t.line - h.line) >= 3 for h in mine):
                    mine.append(t)
                    chosen.append(t)
                    for c2 in t.comps:
                        deg.setdefault(c2, []).append(t)
        for cid in range(1, ncomp + 1):
            mine = deg.get(cid, [])
            if len(mine) >= 2 or cid in centre_ids:
                continue
            opts = [t for t in cands if cid in t.comps and t not in chosen]
            if mine:
                opts = [t for t in opts if t.kind != mine[0].kind or t.kind == "corner"] or opts
            limit = 6.0 if cid in ring_ids else 2.6
            if opts and opts[0].cost <= limit:
                chosen.append(opts[0])
                for c2 in opts[0].comps:
                    deg.setdefault(c2, []).append(opts[0])
    by_cls = {c: sum(t.cls == c for t in chosen) for c in ("data", "finder", "quiet", "corner")}
    stats = {
        "connected": connected,
        "components": int(ncomp),
        "ties_data": by_cls["data"], "ties_finder": by_cls["finder"],
        "ties_quiet": by_cls["quiet"], "ties_corner": by_cls["corner"],
        "tie_length_modules": float(sum(t.length for t in chosen)),
        "max_tie_length": float(max((t.length for t in chosen), default=0.0)),
        "dark_fraction": float(m.mean()),
    }
    return TiePlan(m, lab, int(ncomp), chosen, quiet, float(sum(t.cost for t in chosen)), stats)


def select_symbol(payload: str, version: int, ecc_levels=("M", "L"), masks=range(8),
                  quiet: float = 4.0, weights: dict | None = None) -> tuple[dict, list[dict]]:
    """Evaluate every (ecc, mask) variant; return (best, table)."""
    table = []
    for ecc in ecc_levels:
        for mask in masks:
            try:
                m = make_matrix(payload, version, ecc, mask)
            except Exception as exc:  # payload does not fit at this level
                table.append({"ecc": ecc, "mask": mask, "error": str(exc)})
                continue
            plan = plan_ties(m, quiet, weights)
            table.append({"ecc": ecc, "mask": mask, "cost": plan.cost, **plan.stats})
    ok = [t for t in table if t.get("connected")]
    pen = dict(DEFAULT_WEIGHTS, **(weights or {}))["ecc_l_penalty"]
    # prefer M over L unless L is clearly cheaper: ECC margin is worth more than a few ties
    best = min(ok, key=lambda t: t["cost"] * (1.0 if t["ecc"] == "M" else pen))
    return best, table


def lattice_polygon(plan: TiePlan, module: float, widths: dict | float, gusset: float,
                    rail: float, overlap: float | None = None, include_frame: bool = True,
                    include_modules: bool = True):
    """2-D outline of the lattice in mm; origin at the QR centre, +x right, +y up.

    ``widths`` maps tie class -> width (or one number for all classes).
    Returns (shapely geometry, half window size).
    """
    m = plan.matrix
    n = m.shape[0]
    half = n * module / 2.0
    if not isinstance(widths, dict):
        widths = {c: float(widths) for c in ("data", "finder", "quiet")}

    def X(c: float) -> float:
        return c * module - half

    def Y(r: float) -> float:
        return half - r * module

    parts = []
    if include_modules:
        for r in range(n):  # merge horizontal runs first: far fewer polygons
            c = 0
            while c < n:
                if m[r, c]:
                    c0 = c
                    while c < n and m[r, c]:
                        c += 1
                    parts.append(box(X(c0), Y(r + 1), X(c), Y(r)))
                else:
                    c += 1
    # every diagonal-only contact gets a gusset (also inside one component): a
    # zero-width pinch is neither printable nor a valid solid
    g = gusset / np.sqrt(2.0)
    for r in range(1, n):
        for c in range(1, n):
            nw, ne, sw, se = m[r - 1, c - 1], m[r - 1, c], m[r, c - 1], m[r, c]
            if (nw and se and not ne and not sw) or (ne and sw and not nw and not se):
                x, y = X(c), Y(r)
                parts.append(Polygon([(x + g, y), (x, y + g), (x - g, y), (x, y - g)]))
    for t in plan.ties:
        if t.kind == "corner":
            continue
        tw = widths[t.cls]
        hw, ov = tw / 2.0, (tw if overlap is None else overlap)
        if t.kind == "h":
            y = Y(t.line)
            parts.append(box(X(min(t.a, t.b)) - ov, y - hw, X(max(t.a, t.b)) + ov, y + hw))
        else:
            x = X(t.line)
            parts.append(box(x - hw, Y(max(t.a, t.b)) - ov, x + hw, Y(min(t.a, t.b)) + ov))
    win = half + plan.quiet * module
    if include_frame:
        parts.append(box(-win - rail, -win - rail, win + rail, win + rail).difference(box(-win, -win, win, win)))
    return unary_union(parts), win


def intrusion_report(plan: TiePlan, module: float, widths: dict | float, gusset: float) -> dict:
    """Fraction of each bright module / the quiet zone obscured by ties."""
    m = plan.matrix
    n = m.shape[0]
    poly, win = lattice_polygon(plan, module, widths, gusset, rail=0.0, include_frame=False,
                                include_modules=False)
    half = n * module / 2.0
    worst, centre_hits, per = 0.0, 0, []
    for r in range(n):
        for c in range(n):
            if m[r, c]:
                continue
            cell = box(c * module - half, half - (r + 1) * module, (c + 1) * module - half, half - r * module)
            frac = poly.intersection(cell).area / cell.area
            core = cell.buffer(-0.3 * module)  # central 40 % x 40 % sampling zone
            if poly.intersects(core):
                centre_hits += 1
            per.append(frac)
            worst = max(worst, frac)
    qz = box(-win, -win, win, win).difference(box(-half, -half, half, half))
    return {
        "bright_modules": len(per),
        "worst_bright_module_obscured": float(worst),
        "mean_bright_module_obscured": float(np.mean(per)),
        "bright_modules_with_core_hit": int(centre_hits),
        "quiet_zone_obscured": float(poly.intersection(qz).area / qz.area),
    }
