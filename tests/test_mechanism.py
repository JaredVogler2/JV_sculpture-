"""Mechanism kinematics, shutter timing, detent / load estimates and CAD sanity tests."""
import numpy as np
import pytest

from umbra.config import load_config
from umbra.mechanism import (CamGeometry, DetentModel, backlash_budget, follower_travel, law, levels,
                             load_estimate, magnet_pair_force, motion_program, pinion_pitch_radius)


@pytest.fixture(scope="module")
def cfg():
    return load_config()


@pytest.fixture(scope="module")
def prog(cfg):
    return motion_program(cfg)


@pytest.fixture(scope="module")
def cam(cfg, prog):
    return CamGeometry(cfg, prog)


# ---------------------------------------------------------------- motion law ---
@pytest.mark.parametrize("name", ["quintic", "cycloidal"])
def test_law_boundary_conditions(name):
    s, ds, d2s = law(name)
    assert s(0.0) == pytest.approx(0.0, abs=1e-12) and s(1.0) == pytest.approx(1.0)
    for u in (0.0, 1.0):
        assert ds(u) == pytest.approx(0.0, abs=1e-9)        # zero velocity at both ends
        assert d2s(u) == pytest.approx(0.0, abs=1e-9)       # zero acceleration at both ends
    u = np.linspace(0, 1, 2001)
    assert np.all(np.diff(s(u)) >= -1e-12)                  # monotonic
    num = np.gradient(s(u), u)
    assert np.allclose(num[5:-5], ds(u)[5:-5], atol=1e-4)   # derivative consistent


def test_quintic_has_lower_peak_velocity_than_cycloidal():
    u = np.linspace(0, 1, 5001)
    assert law("quintic")[1](u).max() == pytest.approx(1.875, abs=1e-4)
    assert law("cycloidal")[1](u).max() == pytest.approx(2.0, abs=1e-4)


def test_segments_cover_one_revolution_and_wrap(prog):
    assert sum(s.span for s in prog.segments) == pytest.approx(360.0)
    phi = np.linspace(-720.0, 720.0, 4001)
    assert np.allclose(prog.output_yaw_deg(phi), prog.output_yaw_deg(phi + 360.0), atol=1e-9)
    assert float(prog.output_yaw_deg(prog.phi0)) == pytest.approx(float(prog.output_yaw_deg(prog.phi0 + 360.0 - 1e-9)),
                                                             abs=1e-6)       # seamless wrap


def test_exact_dwell_angles(cfg, prog):
    for state in ("jared", "vogler", "qr"):
        seg = next(d for d in prog.dwells if d.name == f"dwell_{state}")
        phi = np.linspace(seg.start, seg.end - 1e-9, 200)
        assert np.all(prog.output_yaw_deg(phi) == float(cfg.states[state]))
        assert np.all(prog.output_rate(phi) == 0.0)
    assert float(prog.output_yaw_deg(0.0)) == float(cfg.states.jared)        # cam angle 0 = JARED dwell centre


def test_output_stays_inside_state_range_and_is_smooth(cfg, prog):
    phi = prog.phi0 + np.arange(0.0, 360.0, 0.01)
    yaw = prog.output_yaw_deg(phi)
    lo, hi = min(prog.states.values()), max(prog.states.values())
    assert yaw.min() >= lo - 1e-9 and yaw.max() <= hi + 1e-9
    assert np.abs(np.diff(yaw)).max() < 0.03                                 # no jumps (deg per 0.01 deg of cam)
    rate = prog.output_rate(phi)
    assert np.allclose(np.gradient(yaw, phi)[2:-2], rate[2:-2], atol=2e-3)


# ------------------------------------------------------------------ shutter ---
def test_shutter_closed_whenever_output_moves(prog):
    phi = prog.phi0 + np.arange(0.0, 360.0, 0.01)
    moving = np.abs(prog.output_rate(phi)) > 0
    assert prog.shutter_open_fraction(phi)[moving].max() == 0.0


def test_shutter_guard_and_open_windows(prog):
    for seg in prog.dwells:
        a, b = prog.open_window(seg)
        assert b - a >= 12.0                                                  # fully-open window per state
        # closed for the guard interval at both ends of the dwell (=> reverse cranking is equally safe)
        assert float(prog.shutter_open_fraction(seg.start + prog.guard - 1e-6)) == 0.0
        assert float(prog.shutter_open_fraction(seg.end - prog.guard + 1e-6)) == 0.0
        assert float(prog.shutter_open_fraction(0.5 * (a + b))) == pytest.approx(1.0)
        assert prog.guard >= 3.0
        # symmetric timing about the dwell centre
        c = 0.5 * (seg.start + seg.end)
        d = np.linspace(0, 0.5 * seg.span, 50)
        assert np.allclose(prog.shutter_open_fraction(c + d), prog.shutter_open_fraction(c - d), atol=1e-9)


def test_shutter_stays_open_when_crank_rests_in_a_dwell(prog):
    for state in ("jared", "vogler", "qr"):
        assert float(prog.shutter_open_fraction(prog.dwell_centre(state))) == pytest.approx(1.0)


# ---------------------------------------------------------------------- cam ---
def test_follower_travel_is_R_times_dtheta(cfg, cam):
    assert cam.summary()["follower_travel"] == pytest.approx(follower_travel(cfg), abs=1e-9)
    assert follower_travel(cfg) == pytest.approx(pinion_pitch_radius(cfg) * np.pi / 2)


def test_pressure_angle_below_30_deg(cam):
    s = cam.summary()
    assert s["main_pressure_max_deg"] < 30.0
    assert s["shutter_pressure_max_deg"] < 30.0


def test_pressure_angle_matches_closed_form(cfg, cam):
    # radial translating follower without offset: tan(alpha) = (ds/dphi) / s
    expect = np.degrees(np.arctan2(np.abs(cam.main.ds), cam.main.s))
    assert np.allclose(cam.main.pressure_deg, expect, atol=1e-6)


def test_no_undercut_and_walls(cfg, cam):
    s = cam.summary()
    rr = 0.5 * cfg.mechanism.cam.roller_d
    assert min(s["main_min_convex_radius"], s["main_min_concave_radius"]) > rr + 1.0
    assert min(s["shutter_min_convex_radius"], s["shutter_min_concave_radius"]) > rr + 1.0
    inner, outer = cam.main.walls()
    width = np.linalg.norm(outer - inner, axis=1)
    assert width.min() >= cfg.mechanism.cam.roller_d + cfg.mechanism.cam.groove_clearance - 1e-9


def test_pitch_curve_reproduces_follower_position(cfg, cam, prog):
    # rotating the cam-frame pitch point back by the cam angle must land on the follower line
    az = np.radians(cfg.mechanism.cam.follower_azimuth_deg)
    u = np.array([np.cos(az), np.sin(az)])
    for i in range(0, len(cam.phi), 37):
        a = np.radians(prog.cam_sense * cam.phi[i])
        R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
        q = R @ cam.main.xy[i]
        assert np.allclose(q, cam.main.s[i] * u, atol=1e-9)


def test_stack_levels_consistent(cfg):
    L = levels(cfg)
    assert all(L["checks"].values()), L["checks"]
    assert L["platter_top"] == 0.0 and L["deck_top"] < L["platter_bot"] < 0.0


# ----------------------------------------------------------- detent / loads ---
def test_magnet_force_signs_and_decay():
    f0 = magnet_pair_force(0.0, 3.0, 12.7, 3.175, 1.25)
    assert f0[2] < 0 and abs(f0[0]) < 1e-9                  # coaxial: pure attraction
    f1 = magnet_pair_force(4.0, 3.0, 12.7, 3.175, 1.25)
    assert f1[0] < 0                                         # lateral force pulls back towards alignment
    assert abs(magnet_pair_force(0.0, 6.0, 12.7, 3.175, 1.25)[2]) < abs(f0[2])
    assert 1.0 < abs(f0[2]) < 30.0                           # plausible magnitude for a 12.7 x 3.2 mm N-grade disc


@pytest.fixture(scope="module")
def detent(cfg):
    return DetentModel(cfg)


def test_detents_are_stable_at_the_three_states(cfg, detent):
    s = detent.summary()
    for name in ("jared", "qr", "vogler"):
        assert s[f"stiffness_{name}_Nm_per_rad"] > 0.5       # restoring
        assert abs(s[f"equilibrium_offset_{name}_deg"]) < 0.05
    assert 0.03 < s["peak_detent_torque_Nm"] < 0.15


def test_hand_torque_and_backlash_budget(cfg, prog, cam, detent):
    ls = load_estimate(cfg, prog, cam, detent)["summary"]
    assert ls["peak_crank_torque_Nm"] < 0.15
    assert ls["guide_jam_margin_min"] > 0.5
    bb = backlash_budget(cfg)
    assert bb["cam_radius_error_absorbed_mm"] >= 0.2
    assert bb["free_play_dwell_deg"] > bb["free_play_moving_deg"]


def test_shutter_optics(cfg):
    from umbra.simulate import shutter_optics
    res = shutter_optics(cfg)
    for k in ("closed_blocks_all_direct_rays", "open_clears_light_cone", "linkage_play_vs_margin",
              "vane_hub_below_field"):
        assert res[k]["status"] == "PASS", (k, res[k])


# ----------------------------------------------------------------- CAD sanity ---
def test_rack_slider_valid_and_step_roundtrip(cfg, tmp_path):
    import cadquery as cq
    from umbra.cad import to_print
    from umbra.cad.turntable import rack_slider
    part = rack_slider(cfg)
    shape = to_print(part)
    solid = shape.val()
    assert solid.isValid() and len(shape.solids().vals()) == 1
    f = tmp_path / "slider.step"
    cq.exporters.export(shape, str(f))
    back = cq.importers.importStep(str(f))
    assert back.val().isValid()
    assert back.val().Volume() == pytest.approx(solid.Volume(), rel=1e-4)
    bb = solid.BoundingBox()
    assert bb.zmin == pytest.approx(0.0, abs=1e-6) and max(bb.xlen, bb.ylen) < 180.0


def test_turntable_rack_mesh_3d_and_stl_watertight(cfg, tmp_path):
    import cadquery as cq
    import trimesh
    from umbra.cad.turntable import rack_slider, turntable
    tt, sl = turntable(cfg), rack_slider(cfg)
    assert tt.body.val().isValid()
    for cam_deg in (0.0, 50.0, 100.0, 200.0):
        inter = tt.place(tt.body, cam_deg).intersect(sl.place(sl.body, cam_deg))
        vol = sum(s.Volume() for s in inter.solids().vals())
        assert vol < 0.5, (cam_deg, vol)                    # rack and pinion never interpenetrate
    bb = tt.body.val().BoundingBox()
    assert bb.zmax == pytest.approx(0.0, abs=1e-6)          # platter top is the z = 0 datum
    assert max(abs(bb.xmin), bb.xmax) <= 60.0 + 1e-6        # platter radius limit from the optics
    f = tmp_path / "tt.stl"
    cq.exporters.export(tt.body, str(f), tolerance=0.05, angularTolerance=0.3)
    mesh = trimesh.load(str(f))
    assert mesh.is_watertight and mesh.body_count == 1


@pytest.mark.slow
def test_full_mechanism_builds_valid_and_clear(cfg):
    from umbra.cad import mech_assembly as MA
    for name in MA.all_parts(cfg):
        rec = MA.check_part(cfg, name)
        assert rec["valid"] and rec["solids"] == 1 and rec["fits_bed"], rec
    rep = MA.interference_report(cfg, cam_degs=(0.0, 75.0, 149.0, 248.0))
    assert rep["pass"], rep["interferences"]
    shapes = MA.fixed_frame_shapes(cfg, 75.0)
    assert {"turntable", "cam", "shutter_vane", "base_shell", "deck"} <= set(shapes)


@pytest.mark.slow
def test_simulation_report_passes(cfg, tmp_path):
    from umbra.simulate import run
    rep = run(cfg, tmp_path, plots=False, gif=False, cad_checks=True)
    assert rep["summary"]["status"] == "PASS", rep["summary"]
    assert (tmp_path / "motion_report.json").exists()
