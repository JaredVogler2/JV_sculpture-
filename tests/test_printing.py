"""Printer / filament set-up: material map, plate packing, spool budget."""
import numpy as np
import pytest

from umbra.config import load_config
from umbra.materials import budget, material_of, quantity
from umbra.plates import pack_plates


@pytest.fixture(scope="module")
def cfg():
    return load_config()


def test_light_path_parts_are_black_petg(cfg):
    # anything that forms or touches the light must be opaque black, in every scheme
    for scheme in ("functional", "black_exterior"):
        for part in ("sculpture_cap", "sculpture_plinth", "sculpture_lattice", "mech_shutter_vane", "mech_snoot",
                     "mech_led_head", "optical_coupon"):
            assert material_of(cfg, part, scheme) == "black_petg", (part, scheme)
    # precision mechanism parts stay PLA+ in both schemes
    for part in ("mech_cam", "mech_idler_gear", "mech_crank_shaft", "mech_rack_slider", "mech_mid_plate"):
        assert material_of(cfg, part, "functional") == "white_pla"
        assert material_of(cfg, part, "black_exterior") == "white_pla"
    assert quantity(cfg, "sculpture_lattice", 1) == 2          # spare plate


def test_plate_packing_no_overlap_and_inside_bed(cfg):
    rng = np.random.default_rng(1)
    items = [{"name": f"p{k}", "w": float(rng.uniform(10, 170)), "d": float(rng.uniform(10, 120))} for k in range(30)]
    bed = cfg.printing.bed
    plates = pack_plates(items, bed)
    assert sum(len(p) for p in plates) == len(items)
    for p in plates:
        for a in p:
            assert a["x"] >= 0 and a["y"] >= 0 and a["x"] + a["w"] <= bed[0] + 1e-6 and a["y"] + a["d"] <= bed[1] + 1e-6
        for i, a in enumerate(p):
            for b in p[i + 1:]:
                sep = (a["x"] + a["w"] <= b["x"] + 1e-6 or b["x"] + b["w"] <= a["x"] + 1e-6 or
                       a["y"] + a["d"] <= b["y"] + 1e-6 or b["y"] + b["d"] <= a["y"] + 1e-6)
                assert sep, (a["name"], b["name"])


def test_budget_rescales_material_by_density(cfg):
    sliced = {"mech_deck": {"status": "SLICED", "filament_used_g": 100.0, "material": "white_pla"}}
    recs = [{"name": "mech_deck", "quantity": 1}]
    f = budget(cfg, sliced, recs, "functional")["materials"]
    b = budget(cfg, sliced, recs, "black_exterior")["materials"]
    assert f["white_pla"]["grams"] == pytest.approx(100.0)
    assert b["black_petg"]["grams"] == pytest.approx(100.0 * 1.27 / 1.24, abs=0.05)   # reported to 0.1 g
