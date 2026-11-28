"""Fast unit tests: projection geometry, sign conventions, penumbra, QR symbol, solver."""
import numpy as np
import pytest
import trimesh

from umbra import qr as Q
from umbra import solver as S
from umbra.config import load_config
from umbra.decode import decode_flags
from umbra.layout import compute_layout
from umbra.optics import (ScreenGrid, camera_image, emitter_samples, project, render_illumination,
                          shadow_mask, view_homography)

URL = "https://jaredvogler.com"


@pytest.fixture(scope="module")
def cfg():
    return load_config()


@pytest.fixture(scope="module")
def lay(cfg):
    return compute_layout(cfg)


def _plate(cx, cy, cz, sy, sz, thick=0.2):
    m = trimesh.creation.box(extents=[thick, sy, sz])
    m.apply_translation([cx, cy, cz])
    return np.asarray(m.vertices), np.asarray(m.faces)


def test_states_and_payload(cfg, lay):
    assert cfg.qr.payload == URL
    assert lay.yaw["jared"] == 0.0 and lay.yaw["vogler"] == 90.0
    assert 0.0 < lay.yaw["qr"] < 180.0 and lay.yaw["qr"] not in (0.0, 90.0)
    assert lay.h_s == pytest.approx(lay.z_base)
    assert lay.quiet >= 4.0                                   # illuminated quiet zone design value


def test_point_projection_magnification(lay):
    # a point on the turntable axis at the emitter height maps to (0, h_s)
    u, v = project(np.array([[0.0, 0.0, lay.h_s]]), 0.0, lay)
    assert u[0] == pytest.approx(0.0) and v[0] == pytest.approx(lay.h_s)
    # magnification = (L1 + L2) / (L1 + x): nearer points are magnified more
    p = np.array([[-50.0, -10.0, lay.h_s + 5], [0.0, -10.0, lay.h_s + 5], [50.0, -10.0, lay.h_s + 5]])
    u, v = project(p, 0.0, lay)
    lam = (lay.L1 + lay.L2) / (lay.L1 + p[:, 0])
    assert np.allclose(u, 10.0 * lam) and np.allclose(v - lay.h_s, 5.0 * lam)
    assert u[0] > u[1] > u[2]


def test_image_axes_and_yaw_sign(lay):
    # body +y is to the viewer's LEFT (u < 0) at yaw 0; viewer stands on the LED side
    u, _ = project(np.array([[0.0, 20.0, 50.0]]), 0.0, lay)
    assert u[0] < 0
    # positive yaw is counter-clockwise seen from above: body +x moves to fixed +y  -> image left
    u90, _ = project(np.array([[20.0, 0.0, 50.0]]), 90.0, lay)
    assert u90[0] < 0
    # at +90 deg the body -y axis points to the screen (depth), so it is magnified less
    near, _ = project(np.array([[5.0, 60.0, 50.0]]), 90.0, lay)
    far, _ = project(np.array([[5.0, -60.0, 50.0]]), 90.0, lay)
    assert abs(near[0]) > abs(far[0])


def test_known_plate_shadow(lay):
    # 20 x 10 mm plate on the axis: shadow is M0 times larger, centred, sharp for a point source
    g = ScreenGrid.around(-60, 60, lay.h_s - 40, lay.h_s + 40, 0.1)
    v, f = _plate(0.0, 0.0, lay.h_s, 20.0, 10.0)
    sh = shadow_mask(v, f, 0.0, lay, g) > 0
    ys, xs = np.nonzero(sh)
    width = (xs.max() - xs.min() + 1) * g.px
    height = (ys.max() - ys.min() + 1) * g.px
    lam_front = (lay.L1 + lay.L2) / (lay.L1 - 0.1)
    assert width == pytest.approx(20.0 * lam_front, abs=0.25)
    assert height == pytest.approx(10.0 * lam_front, abs=0.25)
    u, vv = g.centres()
    assert abs(u[xs].mean()) < 0.1 and abs(vv[ys].mean() - lay.h_s) < 0.1


def test_mirror_sensitivity(lay):
    # an off-centre plate must land on the correct side; its mirror image must not match
    g = ScreenGrid.around(-80, 80, lay.h_s - 30, lay.h_s + 30, 0.2)
    v, f = _plate(0.0, 15.0, lay.h_s, 6.0, 6.0)                 # body +y  -> image left
    sh = shadow_mask(v, f, 0.0, lay, g) > 0
    u, _ = g.centres()
    assert u[np.nonzero(sh)[1]].mean() < -20
    assert (sh & sh[:, ::-1]).sum() == 0


def test_finite_emitter_penumbra(lay):
    g = ScreenGrid.around(-40, 40, lay.h_s - 5, lay.h_s + 5, 0.05)
    v, f = _plate(0.0, 50.0, lay.h_s, 100.0, 200.0)             # half-plane edge at y = 0
    size = 3.0
    ill = render_illumination([(v, f)], 0.0, lay, g, {"shape": "square", "size": size, "samples": 15})
    row = ill[ill.shape[0] // 2]
    u, _ = g.centres()
    part = u[(row > 0.02) & (row < 0.98)]
    measured = part.max() - part.min()
    expected = size * lay.L2 / lay.L1                             # s * (object->screen) / (source->object)
    assert measured == pytest.approx(expected, rel=0.12)
    pt = render_illumination([(v, f)], 0.0, lay, g, None)
    assert set(np.unique(pt)) <= {0.0, 1.0}                       # point source: binary umbra


def test_emitter_samples_cover_area():
    s = emitter_samples("square", 2.0, 5)
    assert len(s) == 25 and np.allclose(s.mean(0), 0) and np.abs(s[:, 1:]).max() == pytest.approx(0.8)
    d = emitter_samples("disc", 2.0, 9)
    assert np.hypot(d[:, 1], d[:, 2]).max() <= 1.0 + 1e-9


def test_camera_homography_identity_and_perspective():
    H = view_homography(400, 300)
    assert np.allclose(H, np.eye(3), atol=1e-9)
    H2 = view_homography(400, 300, yaw_deg=20)
    pts = np.array([[0, 150, 1], [400, 150, 1]], float) @ H2.T
    pts = pts[:, :2] / pts[:, 2:]
    assert pts[1, 0] - pts[0, 0] < 400                            # foreshortened
    img = camera_image(np.ones((30, 40), np.float32), ambient=0.0, exposure=1.0)
    assert img.min() == 255


def test_qr_symbol_exact_payload():
    m = Q.make_matrix(URL, 2, "M", 6)
    assert m.shape == (25, 25)
    # canonical bitmap decodes with the independent decoders to the exact URL
    from umbra.targets import qr_png
    flags = decode_flags(qr_png(m, 4, 8), URL)
    assert flags["cv2_aruco"] or flags["cv2_std"]
    assert flags["zxing"] and flags["zbar"]
    # a different payload must not be accepted
    assert not any(decode_flags(qr_png(m, 4, 8), "https://example.com").values())


def test_tie_plan_rules():
    m = Q.make_matrix(URL, 2, "M", 6)
    plan = Q.plan_ties(m, 4.1)
    assert plan.stats["connected"]
    fm = Q.function_mask(25, 2)
    for t in plan.ties:
        if t.cls == "quiet":                                      # never from a finder pattern, mid-side only
            assert 8 <= t.line <= 17
        if t.kind != "corner":
            assert 0 < t.line < 25                                # never along the symbol outline
    sides = {}
    for t in plan.ties:
        if t.cls == "quiet":
            key = (t.kind, min(t.a, t.b) < 0)
            sides[key] = sides.get(key, 0) + 1
    assert len(sides) == 4 and min(sides.values()) >= 2          # distributed suspension
    assert sum(t.cls == "finder" for t in plan.ties) >= 9        # 2 per centre + >=1 per ring
    poly, win = Q.lattice_polygon(plan, 2.2, {"data": 0.6, "quiet": 0.6, "finder": 0.45}, 0.9, 3.0)
    assert poly.geom_type == "Polygon" and poly.is_valid         # ONE connected outline
    assert poly.buffer(-0.2).geom_type == "Polygon"              # no neck thinner than 0.4 mm
    rep = Q.intrusion_report(plan, 2.2, {"data": 0.6, "quiet": 0.6, "finder": 0.45}, 0.9)
    assert rep["bright_modules_with_core_hit"] == 0              # ties never cross a module centre
    assert rep["quiet_zone_obscured"] < 0.03


def test_solver_known_primitives(lay):
    # two orthogonal square targets -> hull is a box; an impossible third constraint is reported
    px = 0.5
    g = ScreenGrid.around(-60, 60, lay.h_s - 10, lay.h_s + 60, px)
    u, v = g.centres()
    sq = ((np.abs(u) < 20)[None, :] & ((v > lay.h_s + 5) & (v < lay.h_s + 45))[:, None])
    lab = np.where(sq, S.DARK, S.BRIGHT).astype(np.uint8)
    ta = S.ViewTarget("a", 0.0, g, lab, outside=S.BRIGHT)
    tb = S.ViewTarget("b", 90.0, g, lab.copy(), outside=S.BRIGHT)
    vg = S.VoxelGrid.from_bounds([-30, -30, lay.h_s], [30, 30, lay.h_s + 30], 1.0)
    res = S.solve(vg, [ta, tb], lay, grounded_only=False, conservative=False)
    assert res["views_hull"][0]["uncovered_dark_fraction"] < 0.02
    assert res["hull"]["largest_component_fraction"] > 0.99      # one box (plus stray edge voxels)
    lo = S.solve(vg, [ta, tb], lay, grounded_only=False, conservative=True)
    assert lo["views_hull"][0]["bright_pixels_hit"] == 0
    # view b all bright -> nothing allowed -> view a's dark rays are infeasible and reported
    tb_bright = S.ViewTarget("b", 90.0, g, np.full_like(lab, S.BRIGHT), outside=S.BRIGHT)
    bad = S.solve(vg, [ta, tb_bright], lay, grounded_only=False, conservative=False)
    assert bad["views_hull"][0]["uncovered_dark_fraction"] == 1.0


def test_self_intersection_detector_controls(tmp_path):
    """The STL self-intersection check must flag interpenetrating shells that pass the watertight test."""
    pytest.importorskip("pymeshlab")
    from umbra.validate import self_intersections

    a = trimesh.creation.box(extents=[10, 10, 10])
    b = trimesh.creation.box(extents=[10, 10, 10])
    b.apply_translation([5, 5, 5])
    bad, good = trimesh.util.concatenate([a, b]), trimesh.creation.box(extents=[10, 10, 10])
    pb, pg = tmp_path / "bad.stl", tmp_path / "good.stl"
    bad.export(pb)
    good.export(pg)
    assert bad.is_watertight                       # watertight alone would miss it
    assert self_intersections(pb) > 0
    assert self_intersections(pg) == 0


def test_part_play_transforms(lay):
    from umbra.validate_optics import cap_play, lattice_play

    v = np.array([[10.0, -5.0, 40.0], [0.0, 0.0, 12.0], [-3.0, 7.0, 80.0]])
    f = np.array([[0, 1, 2]])
    v0, _ = lattice_play((v, f), lay)
    assert np.allclose(v0, v)                      # zero play is the identity
    v1, _ = lattice_play((v, f), lay, dt=0.25)
    eh, th = lay.qr_axes()
    assert np.allclose(v1 - v, [th[0] * 0.25, th[1] * 0.25, 0.0])
    v2, _ = lattice_play((v, f), lay, rz_deg=0.36, tilt_deg=0.36)
    d = np.linalg.norm(v2[:, None] - v2[None], axis=-1)
    assert np.allclose(d, np.linalg.norm(v[:, None] - v[None], axis=-1))   # rigid
    v3, _ = cap_play((v, f), 0.2, -0.1, 0.0)
    assert np.allclose(v3 - v, [0.2, -0.1, 0.0])
