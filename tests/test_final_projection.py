"""Acceptance tests on the EXPORTED sculpture files (STL read back from disk).

The decoders only ever see rendered shadow pixels produced by the optical
forward model from the exported meshes - never a reference bitmap.
"""
import json
from pathlib import Path

import numpy as np
import pytest

from umbra import metrics as M
from umbra import validate_optics as VO
from umbra.build import build_sculpture, export_sculpture, load_exported_meshes
from umbra.config import REPO_ROOT, load_config
from umbra.decode import scan_attempt
from umbra.optics import camera_image, default_grid
from umbra.scene import build_scene

OUT = REPO_ROOT / "outputs"
URL = "https://jaredvogler.com"
pytestmark = pytest.mark.slow


@pytest.fixture(scope="module")
def ctx():
    cfg = load_config()
    built = build_sculpture(cfg)
    man = OUT / "production" / "sculpture_manifest.json"
    if not man.exists() or json.loads(man.read_text()).get("config_hash") != cfg._meta.hash:
        export_sculpture(cfg, OUT, built)
    meshes = load_exported_meshes(OUT)
    body = {k: (v[0], v[1]) for k, v in meshes.items()}
    scene = build_scene(cfg, built["layout"], body, use_mechanism=False)
    return {"cfg": cfg, "built": built, "meshes": meshes, "scene": scene, "lay": built["layout"]}


def test_exported_meshes_are_sound(ctx):
    for name, (v, f, mesh) in ctx["meshes"].items():
        assert mesh.is_watertight, name
        assert mesh.is_winding_consistent, name
        assert mesh.body_count == 1, f"{name}: unintended disconnected solids"
        assert mesh.volume > 0
    man = json.loads((OUT / "production" / "sculpture_manifest.json").read_text())
    for name, rec in man["parts"].items():
        assert rec["valid_brep"] and rec["fits_bed"], name
        vol = float(ctx["meshes"][name][2].volume)
        assert abs(vol - rec["volume_mm3"]) / rec["volume_mm3"] < 1e-3      # units / scale are right


@pytest.mark.parametrize("state", ["jared", "vogler"])
def test_name_states(ctx, state):
    cfg, lay, scene = ctx["cfg"], ctx["lay"], ctx["scene"]
    grid = default_grid(lay, 0.2)
    illum = VO.render_state(scene, state, grid, dict(cfg.optics.emitter))
    tgt = M.word_target(ctx["built"]["words"][state], lay, grid)
    m = M.text_metrics(illum, tgt, lay, grid)
    assert m["iou"] >= 0.90, m
    assert m["bright_contamination_fraction"] < 0.05
    # reading orientation: the mirrored word must match much worse
    mirrored = M.text_metrics(illum, tgt[:, ::-1], lay, grid)
    assert mirrored["iou"] < 0.6 < m["iou"]
    # the block under the word must read as solid: no light through the QR channel
    assert M.plinth_leak(illum, lay, grid, state)["leak_pixels_gt_2pct"] == 0
    # the other word's target must not match (states are distinct)
    other = "vogler" if state == "jared" else "jared"
    wrong = M.text_metrics(illum, M.word_target(ctx["built"]["words"][other], lay, grid), lay, grid)
    assert wrong["iou"] < 0.6


def test_qr_state_decodes_exact_url(ctx):
    cfg, lay, scene = ctx["cfg"], ctx["lay"], ctx["scene"]
    grid = VO.qr_grid(lay, 0.2)
    illum = VO.render_state(scene, "qr", grid, dict(cfg.optics.emitter))
    photo = camera_image(illum, lay, grid, ambient=float(cfg.optics.ambient))
    res = scan_attempt(photo, URL)["pyramid"]
    assert res["cv2_aruco"] or res["cv2_std"], "OpenCV must decode the rendered shadow"
    assert res["zxing"] and res["zbar"], "independent decoders must agree"
    q = M.qr_metrics(illum, ctx["built"]["plan"].matrix, lay, grid)
    assert q["module_errors"] == 0 and q["finder_errors"] == 0 and q["timing_errors"] == 0
    assert q["module_contrast_worst"] > 0.5
    assert q["quiet_zone_modules_design"] >= 4.0
    assert q["quiet_zone_mean_illumination"] > 0.9            # quiet zone is really lit
    assert q["quiet_zone_fraction_below_50pct"] < 0.03        # only the declared thin ties cross it


def test_qr_orientation_not_mirrored(ctx):
    """Finder patterns must sit top-left, top-right and bottom-left on the screen."""
    cfg, lay, scene = ctx["cfg"], ctx["lay"], ctx["scene"]
    grid = VO.qr_grid(lay, 0.25)
    vals = M.qr_module_values(VO.render_state(scene, "qr", grid, None), lay, grid)
    dark = vals < 0.5
    n = lay.n
    assert dark[2:5, 2:5].all() and dark[2:5, n - 5:n - 2].all() and dark[n - 5:n - 2, 2:5].all()
    assert not dark[n - 5:n - 2, n - 5:n - 2].all()


@pytest.mark.parametrize("yaw_err", [-1.0, 1.0])
def test_qr_survives_yaw_error(ctx, yaw_err):
    cfg, scene = ctx["cfg"], ctx["scene"]
    variants = {0.0: scene.body["sculpture_lattice"]}
    res, _ = VO.run_case(cfg, scene, variants, {"yaw": yaw_err}, 0.2, seed=1)
    assert res["pyramid"]["zxing"] and res["pyramid"]["zbar"]


def test_qr_state_is_not_a_name_state(ctx):
    """In the QR state no word may be legible (shutter aside, states are exclusive)."""
    cfg, lay, scene = ctx["cfg"], ctx["lay"], ctx["scene"]
    grid = default_grid(lay, 0.3)
    illum = VO.render_state(scene, "qr", grid, None)
    for state in ("jared", "vogler"):
        tgt = M.word_target(ctx["built"]["words"][state], lay, grid)
        assert M.text_metrics(illum, tgt, lay, grid)["iou"] < 0.5


def test_quiet_zone_window_is_fully_open(ctx):
    """Point-source check: the bright window spans the full designed quiet zone on all four
    sides - no wall, boss, lid or floor edge intrudes (regression: bosses once clipped 0.2 mm)."""
    lay, scene = ctx["lay"], ctx["scene"]
    grid = VO.qr_grid(lay, 0.1)
    ill = VO.render_state(scene, "qr", grid, None)
    g = M.qr_geometry(lay)
    half = (g["n"] / 2 + g["quiet"]) * g["pitch"]
    u, v = grid.centres()
    for frac in (0.04, 0.5, 0.96):                              # three heights
        row = ill[np.argmin(np.abs(v - (g["v"] - half + frac * 2 * half)))]
        lit = np.nonzero(row > 0.5)[0]
        c = len(row) // 2
        assert abs(u[lit[lit < c].min()] + half) < 0.3 and abs(u[lit[lit > c].max()] - half) < 0.3
    col = ill[:, np.argmin(np.abs(u - 30.0))]                    # a column that misses the quiet-zone ties
    lit = np.nonzero(col > 0.5)[0]
    assert abs(v[lit.max()] - (g["v"] - half)) < 0.3 and abs(v[lit.min()] - (g["v"] + half)) < 0.3
    # and the standard 4-module zone is at least 4 modules wide by design
    assert g["quiet"] * g["pitch"] >= 4.0 * g["pitch"]


def test_qr_survives_assembly_play_and_shrinkage(ctx):
    """Lattice at the limits of its groove clearance, 0.5 % print shrinkage: still decodes."""
    cfg, scene = ctx["cfg"], ctx["scene"]
    variants = {0.0: scene.body["sculpture_lattice"]}
    c = float(cfg.sculpture.plate_clearance)
    res, _ = VO.run_case(cfg, scene, variants, {"lattice_play": (c, c, 0.36, 0.36), "shrink": 0.995}, 0.2, seed=3)
    assert res["pyramid"]["zxing"] and res["pyramid"]["zbar"] and res["pyramid"]["cv2_aruco"]


def test_as_printed_cap_keeps_both_words(ctx):
    """Slice the cap into 0.2 mm layers, drop features < 0.4 mm: both words keep IoU >= 0.90."""
    cfg, lay, scene = ctx["cfg"], ctx["lay"], ctx["scene"]
    (pv, pf), rep = VO.as_printed_mesh(scene.body["sculpture_cap"], min_feature=0.4)
    assert rep["cross_section_area_kept_fraction"] > 0.995
    body = dict(scene.body)
    body["sculpture_cap"] = (pv, pf)
    grid = default_grid(lay, 0.25)
    for state in ("jared", "vogler"):
        ill = VO.render_state(scene, state, grid, dict(cfg.optics.emitter), body=list(body.values()))
        tgt = M.word_target(ctx["built"]["words"][state], lay, grid)
        assert M.text_metrics(ill, tgt, lay, grid)["iou"] >= 0.90
