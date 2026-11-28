"""Per-part filament assignment and spool budget for the owner's two filaments."""
from __future__ import annotations

from .config import Cfg


def material_of(cfg: Cfg, name: str, scheme: str | None = None) -> str:
    """Material key ('black_petg' / 'white_pla') of a part, by STL stem."""
    p = cfg.printing
    scheme = scheme or p.scheme
    black = list(p.black_always) + (list(p.black_exterior_extra) if scheme == "black_exterior" else [])
    return "black_petg" if any(name.startswith(b) for b in black) else "white_pla"


def material_info(cfg: Cfg, key: str) -> dict:
    return dict(cfg.printing.materials[key])


def quantity(cfg: Cfg, name: str, base_qty: int) -> int:
    return int(base_qty) + int(dict(cfg.printing.get("spare_parts", {}) or {}).get(name, 0))


def budget(cfg: Cfg, sliced: dict, recs: list[dict], scheme: str | None = None) -> dict:
    """Grams per filament for one complete build (production parts + coupons + prototypes).

    ``sliced`` is the slicing report's per-part dict (grams per piece, sliced with the
    part's own material); a part that changes material under another scheme is
    rescaled by the density ratio.
    """
    scheme = scheme or cfg.printing.scheme
    mats = {k: {"grams": 0.0, "parts": []} for k in cfg.printing.materials}
    for r in recs:
        s = sliced.get(r["name"])
        if not s or s.get("status") != "SLICED":
            continue
        mat = material_of(cfg, r["name"], scheme)
        g = float(s["filament_used_g"])
        sliced_as = s.get("material", mat)
        if sliced_as != mat:
            g *= cfg.printing.materials[mat].density / cfg.printing.materials[sliced_as].density
        n = quantity(cfg, r["name"], r["quantity"])
        mats[mat]["grams"] += g * n
        mats[mat]["parts"].append({"part": r["name"], "qty": n, "g_each": round(g, 1)})
    # in the black-exterior scheme the bearing coupon is needed in both materials
    if scheme == "black_exterior" and "mech_coupon_bearing" in sliced:
        g = float(sliced["mech_coupon_bearing"]["filament_used_g"])
        mats["black_petg"]["grams"] += g * cfg.printing.materials.black_petg.density / cfg.printing.materials.white_pla.density
        mats["black_petg"]["parts"].append({"part": "mech_coupon_bearing (second copy)", "qty": 1, "g_each": round(g, 1)})
    out = {"scheme": scheme, "materials": {}}
    for k, v in mats.items():
        spool = float(cfg.printing.materials[k].spool_g)
        out["materials"][k] = {"name": cfg.printing.materials[k].name, "grams": round(v["grams"], 1),
                               "spool_g": spool, "margin_g": round(spool - v["grams"], 1),
                               "fits_one_spool": bool(v["grams"] <= spool), "parts": v["parts"]}
    return out
