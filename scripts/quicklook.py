"""Quick-look render of the three states from freshly built geometry (dev tool)."""
import sys, time, pickle
from pathlib import Path
import numpy as np, cv2, trimesh
from umbra.config import load_config
from umbra.layout import compute_layout
from umbra.cad.sculpture import (word_layouts, build_cells, tessellate, qr_plan, build_cap_full,
                                 build_plinth, build_lattice)
from umbra.cover import select_cells
from umbra.optics import default_grid, render_illumination, camera_image
from umbra.decode import decode_flags

out = Path(sys.argv[1] if len(sys.argv) > 1 else "outputs/cache/quicklook"); out.mkdir(parents=True, exist_ok=True)
cfg = load_config(); L = compute_layout(cfg)
words = word_layouts(cfg, L); cells = build_cells(cfg, L, words)
sel, rep = select_cells(cells, [tessellate(c.solid) for c in cells], words, L, px=0.25)
plan, info = qr_plan(cfg, L)
parts = {"cap": build_cap_full(cfg, L, sel).val(), "plinth": build_plinth(cfg, L).val(), "lattice": build_lattice(cfg, L, plan)}
meshes = [tessellate(s) for s in parts.values()]
pickle.dump({k: tessellate(s) for k, s in parts.items()}, open(out / "meshes.pkl", "wb"))
platter = trimesh.creation.cylinder(radius=60, height=6, sections=96); platter.apply_translation([0, 0, -3])
base = trimesh.creation.box(extents=[170, 170, 44]); base.apply_translation([0, 0, -28])
static = [(np.asarray(m.vertices), np.asarray(m.faces)) for m in (platter, base)]
grid = default_grid(L, 0.2)
em = dict(cfg.optics.emitter)
for state in ("jared", "vogler", "qr"):
    t = time.time()
    pt = render_illumination(meshes, L.yaw[state], L, grid, None, static_meshes=static)
    fe = render_illumination(meshes, L.yaw[state], L, grid, em, static_meshes=static)
    cv2.imwrite(str(out / f"{state}_point.png"), (pt * 255).astype(np.uint8))
    img = camera_image(fe, L, grid, ambient=float(cfg.optics.ambient))
    cv2.imwrite(str(out / f"{state}_emitter.png"), img)
    print(state, "render %.1fs" % (time.time() - t), "decode:", decode_flags(img, cfg.qr.payload) if state == "qr" else "")
