"""Involute gear geometry tests (pure numpy / shapely - fast)."""
import numpy as np
import pytest

from umbra.cad.gears import (GearData, centre_distance, gear_outline, interference_area, inv, mesh_phase,
                             min_gap, rack_outline, rotate)
from umbra.config import load_config
from umbra.mechanism import drive_layout


@pytest.fixture(scope="module")
def cfg():
    return load_config()


def test_basic_gear_data():
    g = GearData(1.5, 80, 20.0)
    assert g.pitch_r == pytest.approx(60.0)
    assert g.base_r == pytest.approx(60.0 * np.cos(np.radians(20.0)))
    assert g.tip_r == pytest.approx(61.5) and g.root_r == pytest.approx(58.125)
    assert g.tooth_thickness == pytest.approx(1.5 * np.pi / 2)


def test_involute_point_lies_on_involute():
    g = GearData(2.0, 24, 20.0)
    r = 0.5 * (g.base_r + g.tip_r)
    # half tooth angle shrinks towards the tip exactly by the involute function
    a_r = np.arccos(g.base_r / r)
    expect = g.tooth_thickness / (2 * g.pitch_r) + inv(g.alpha) - inv(a_r)
    assert g.half_angle(r) == pytest.approx(expect)
    assert g.half_angle(g.pitch_r) == pytest.approx(g.tooth_thickness / (2 * g.pitch_r))
    assert g.half_angle(g.tip_r) < g.half_angle(g.pitch_r) < g.half_angle(g.base_r)


def test_outline_is_closed_simple_and_within_radii():
    from shapely.geometry import Polygon
    for g in (GearData(1.5, 16, 20.0, 0.2, 0.15), GearData(1.5, 12, 20.0, 0.35, 0.15), GearData(1.5, 80, 20.0)):
        out = gear_outline(g)
        poly = Polygon(out)
        assert poly.is_valid and poly.exterior.is_ccw
        rad = np.hypot(out[:, 0], out[:, 1])
        assert rad.max() == pytest.approx(g.tip_r, abs=1e-9)
        assert rad.min() == pytest.approx(g.root_r, abs=1e-9)
        # area between root and tip discs
        assert np.pi * g.root_r**2 < poly.area < np.pi * g.tip_r**2


def test_profile_shift_avoids_undercut_and_pointed_teeth():
    pin = GearData(1.5, 16, 20.0, 0.2)
    crank = GearData(1.5, 12, 20.0, 0.35)
    assert pin.teeth >= pin.min_teeth_no_undercut
    assert crank.teeth >= crank.min_teeth_no_undercut
    assert GearData(1.5, 12, 20.0, 0.0).teeth < GearData(1.5, 12, 20.0, 0.0).min_teeth_no_undercut
    assert pin.tip_land() > 0.4 and crank.tip_land() > 0.4


def test_centre_distance_standard_and_shifted():
    a, b = GearData(1.5, 80), GearData(1.5, 22)
    assert centre_distance(a, b) == pytest.approx(1.5 * (80 + 22) / 2)
    c = GearData(1.5, 12, 20.0, 0.35)
    cd = centre_distance(b, c)
    std = 1.5 * (22 + 12) / 2
    assert std < cd < std + 0.35 * 1.5 + 1e-9          # working distance grows, by less than x * m
    # consistency with the working pressure angle
    aw = np.arccos(std * np.cos(np.radians(20.0)) / cd)
    assert inv(aw) == pytest.approx(inv(np.radians(20.0)) + 2 * np.tan(np.radians(20.0)) * 0.35 / 34, rel=1e-9)


@pytest.mark.parametrize("za,zb,xb", [(80, 22, 0.0), (22, 12, 0.35), (30, 17, 0.0)])
def test_mesh_has_backlash_and_no_interference(za, zb, xb):
    a, b = GearData(1.5, za, 20.0, 0.0, 0.15), GearData(1.5, zb, 20.0, xb, 0.15)
    cd = centre_distance(a, b, 0.10)
    direction = 0.4
    pos = (cd * np.cos(direction), cd * np.sin(direction))
    gaps = []
    for th in np.linspace(0.0, 3 * a.angular_pitch, 49):
        A = rotate(gear_outline(a), th)
        B = rotate(gear_outline(b), mesh_phase(a, b, th, direction), pos)
        assert interference_area(A, B) < 1e-9
        gaps.append(min_gap(A, B))
    assert 0.03 < min(gaps) < 0.25                      # some backlash, but teeth really are in mesh


def test_mesh_detects_interference_without_backlash_allowance():
    a, b = GearData(1.5, 30), GearData(1.5, 17)
    cd = centre_distance(a, b) - 0.25                   # centres too close -> must collide
    worst = 0.0
    for th in np.linspace(0.0, a.angular_pitch, 13):
        worst = max(worst, interference_area(rotate(gear_outline(a), th),
                                             rotate(gear_outline(b), mesh_phase(a, b, th, 0.0), (cd, 0.0))))
    assert worst > 1e-3


def test_rack_matches_pinion_module_and_pitch():
    m = 1.5
    rk = rack_outline(m, 8, 20.0, 0.15, 5.0, 0.0)
    tips = rk[np.isclose(rk[:, 1], -m)]
    centres = 0.5 * (tips[0::2, 0] + tips[1::2, 0])
    assert np.allclose(np.diff(centres), np.pi * m)                         # pitch = pi * m
    assert rk[:, 1].min() == pytest.approx(-m) and np.isclose(rk[:, 1], 1.25 * m).any()
    # flank angle = pressure angle
    flank = rk[3] - rk[2]
    assert np.degrees(np.arctan2(abs(flank[0]), abs(flank[1]))) == pytest.approx(20.0)


def test_rack_pinion_mesh_over_full_travel(cfg):
    from umbra.simulate import gear_checks
    res = gear_checks(cfg)
    for key in ("drive_gears_mesh", "rack_pinion_mesh", "rack_engagement_margin", "rack_contact_ratio",
                "pinion_undercut_free", "crank_pinion_undercut_free"):
        assert res[key]["status"] == "PASS", (key, res[key])


def test_drive_layout_centre_distances(cfg):
    lay = drive_layout(cfg)
    assert np.linalg.norm(lay["idler"]) == pytest.approx(lay["d_cam_idler"])
    assert np.linalg.norm(lay["idler"] - lay["crank"]) == pytest.approx(lay["d_idler_crank"])
    assert lay["ratio"] == pytest.approx(cfg.mechanism.drive.cam_teeth / cfg.mechanism.drive.crank_teeth)
    # gears stay inside the base walls
    half = 0.5 * cfg.mechanism.base.size[0] - cfg.mechanism.base.wall
    for name in ("idler", "crank"):
        assert np.abs(lay[name]).max() + lay["tip_r"][name] < half
