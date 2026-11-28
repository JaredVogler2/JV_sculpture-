"""Command line entry points.

    python -m umbra.cli targets  --config configs/default.yaml
    python -m umbra.cli solve    --config configs/default.yaml --stage name-only|qr-only|integrated
    python -m umbra.cli build    --config configs/default.yaml
    python -m umbra.cli simulate --config configs/default.yaml
    python -m umbra.cli validate --config configs/default.yaml
    python -m umbra.cli slice    --config configs/default.yaml
    python -m umbra.cli render   --config configs/default.yaml
    python -m umbra.cli all      --config configs/default.yaml
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

from .config import load_config


def _p(msg: str) -> None:
    print(f"[umbra] {msg}", flush=True)


def cmd_targets(cfg, args) -> int:
    from .targets import export_targets

    meta = export_targets(cfg)
    q = meta["qr"]
    _p(f"targets written to assets/targets (QR v{q['version']}-{q['ecc']} mask {q['mask_pattern']}; "
       f"canonical decode {q['baseline_decode_canonical']})")
    return 0


def cmd_solve(cfg, args) -> int:
    from .feasibility import run_stage

    stages = ["name-only", "qr-only", "integrated", "tradeoff"] if args.stage == "all" else [args.stage]
    for st in stages:
        res = run_stage(cfg, st, args.out, quick=args.quick)
        _p(f"stage {st} (gate {res['gate']}) done in {res['runtime_s']} s -> "
           f"{args.out}/validation/feasibility_{st}.json")
    return 0


def cmd_build(cfg, args) -> int:
    from .build import build_sculpture, export_sculpture

    t0 = time.time()
    built = build_sculpture(cfg, verbose=True)
    man = export_sculpture(cfg, args.out, built)
    for name, rec in man["parts"].items():
        _p(f"{name}: bbox {rec['bbox_print_mm']} mm, {rec['mass_solid_g']} g solid, valid={rec['valid_brep']}")
    try:
        from .prototypes import export_prototypes

        for k, v in export_prototypes(cfg, args.out, built).items():
            _p(f"prototype {k}: {v}")
    except ImportError as exc:
        _p(f"prototypes skipped ({exc})")
    if not args.sculpture_only:
        try:
            from .cad import mech_assembly

            mm = mech_assembly.export_all(cfg, args.out)
            _p(f"mechanism: {len(mm.get('parts', mm))} parts exported, all ok = {mm.get('all_parts_ok')}")
        except Exception as exc:  # report, do not pretend
            _p(f"mechanism export FAILED: {type(exc).__name__}: {exc}")
            return 1
    from .plates import export_3mf, plate_layout

    pl = plate_layout(cfg, args.out)
    _p(f"print plates: {pl['plate_count']} on a {pl['bed_mm'][0]:.0f} mm bed; largest footprint "
       f"{pl['largest_footprint']}; all parts fit = {pl['all_parts_fit_bed']}")
    tm = export_3mf(args.out)
    _p(f"3MF: {sum(v['valid'] for v in tm.values())}/{len(tm)} files written and verified")
    _p(f"build finished in {time.time() - t0:.0f} s")
    return 0


def cmd_simulate(cfg, args) -> int:
    from . import simulate

    rep = simulate.run(cfg, Path(args.out) / "motion")
    summary = rep.get("summary", {}) if isinstance(rep.get("summary"), dict) else {}
    status = summary.get("status", rep.get("status", "see report"))
    _p(f"checks: {summary.get('pass', '?')} pass, {summary.get('fail', '?')} fail, {summary.get('info', '?')} info")
    _p(f"motion simulation: {status} -> {args.out}/motion/motion_report.json")
    return 0 if str(status).upper() != "FAIL" else 1


def cmd_validate(cfg, args) -> int:
    from .report import run_validation

    rep = run_validation(cfg, args.out, n_random=args.random, quick=args.quick)
    counts: dict = {}
    for r in rep["requirements"]:
        counts[r["status"]] = counts.get(r["status"], 0) + 1
    _p(f"validation: {counts}; release status: {rep['release_status']['level']}")
    _p(f"report -> {args.out}/validation/validation.json")
    return 0 if counts.get("FAIL", 0) == 0 else 1


def cmd_slice(cfg, args) -> int:
    from .slicing import slice_all

    rep = slice_all(cfg, args.out)
    _p(f"slicing: {rep['status']} ({rep.get('slicer', 'no slicer')})")
    return 0


def cmd_render(cfg, args) -> int:
    from .figures import render_all

    for k, v in render_all(cfg, args.out).items():
        _p(f"render {k}: {v}")
    return 0


def cmd_all(cfg, args) -> int:
    rc = 0
    for fn in (cmd_targets, cmd_build, cmd_solve, cmd_simulate, cmd_slice, cmd_validate, cmd_render):
        try:
            rc |= fn(cfg, args)
        except Exception as exc:
            _p(f"{fn.__name__} FAILED: {type(exc).__name__}: {exc}")
            rc |= 1
    return rc


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="umbra", description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    cmds = {"targets": cmd_targets, "solve": cmd_solve, "build": cmd_build, "simulate": cmd_simulate,
            "validate": cmd_validate, "slice": cmd_slice, "render": cmd_render, "all": cmd_all}
    for name in cmds:
        sp = sub.add_parser(name)
        sp.add_argument("--config", default="configs/default.yaml")
        sp.add_argument("--out", default="outputs")
        sp.add_argument("--quick", action="store_true", help="reduced sampling (smoke test)")
        sp.add_argument("--stage", default="all", choices=["name-only", "qr-only", "integrated", "tradeoff", "all"])
        sp.add_argument("--random", type=int, default=40, help="random combined QR stress cases")
        sp.add_argument("--sculpture-only", action="store_true")
    args = ap.parse_args(argv)
    cfg = load_config(args.config)
    return cmds[args.cmd](cfg, args)


if __name__ == "__main__":
    sys.exit(main())
