#!/usr/bin/env python
"""Build the UMBRA MECHANICA mechanism: export STEP / STL + manifest and run the motion simulation.

    python scripts/build_mechanism.py [--config configs/default.yaml] [--out outputs] [--no-sim] [--roundtrip]
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from umbra.config import load_config  # noqa: E402


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--config", default="configs/default.yaml")
    ap.add_argument("--out", default="outputs")
    ap.add_argument("--no-sim", action="store_true", help="skip the kinematic / load simulation")
    ap.add_argument("--roundtrip", action="store_true", help="re-import every STEP file and compare volumes")
    args = ap.parse_args(argv)
    cfg = load_config(args.config)
    from umbra.cad import mech_assembly as MA
    t0 = time.time()
    manifest = MA.export_all(cfg, args.out, step_roundtrip=args.roundtrip)
    print(f"exported {len(manifest['parts'])} parts in {time.time() - t0:.0f} s; all ok: {manifest['all_parts_ok']}; "
          f"printed mass (est.) {manifest['total_printed_mass_g_est']} g")
    for r in manifest["parts"]:
        flag = "" if (r["valid"] and r["solids"] == 1 and r["fits_bed"] and r["stl_watertight"]) else "  <-- CHECK"
        print(f"  {r['name']:26s} x{r['quantity']} bbox {r['bbox_print_mm']} {r['mass_g_est']:6.1f} g "
              f"tris {r['stl_triangles']:6d}{flag}")
    status = 0 if manifest["all_parts_ok"] else 1
    if not args.no_sim:
        from umbra.simulate import run
        rep = run(cfg, Path(args.out) / "motion")
        print(json.dumps(rep["summary"], indent=1))
        status |= 0 if rep["summary"]["status"] == "PASS" else 1
    return status


if __name__ == "__main__":
    raise SystemExit(main())
