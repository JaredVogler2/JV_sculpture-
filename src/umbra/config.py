"""Configuration loading for UMBRA MECHANICA.

All lengths are millimetres. Angles are degrees in YAML / user-facing reports
and radians inside numerical code.

A config file may list other YAML files under ``include:`` (paths relative to
the including file); they are deep-merged first and then overridden by the
including file.  ``config_hash`` is a stable SHA-256 of the merged content and
is stamped into every artifact manifest.
"""
from __future__ import annotations

import copy
import hashlib
import json
from pathlib import Path
from typing import Any, Iterator

import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]


class Cfg(dict):
    """dict with attribute access (``cfg.optics.source_distance``)."""

    def __getattr__(self, key: str) -> Any:
        try:
            return self[key]
        except KeyError as exc:  # pragma: no cover - error path
            raise AttributeError(key) from exc

    def __setattr__(self, key: str, value: Any) -> None:
        self[key] = value

    def __deepcopy__(self, memo):
        return Cfg({k: copy.deepcopy(v, memo) for k, v in self.items()})


def _wrap(obj: Any) -> Any:
    if isinstance(obj, dict):
        return Cfg({k: _wrap(v) for k, v in obj.items()})
    if isinstance(obj, list):
        return [_wrap(v) for v in obj]
    return obj


def _unwrap(obj: Any) -> Any:
    if isinstance(obj, dict):
        return {k: _unwrap(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [_unwrap(v) for v in obj]
    return obj


def deep_merge(base: dict, override: dict) -> dict:
    out = copy.deepcopy(base)
    for key, val in override.items():
        if isinstance(val, dict) and isinstance(out.get(key), dict):
            out[key] = deep_merge(out[key], val)
        else:
            out[key] = copy.deepcopy(val)
    return out


def _load_raw(path: Path, _seen: tuple[Path, ...] = ()) -> dict:
    path = path.resolve()
    if path in _seen:
        raise ValueError(f"circular include: {path}")
    with open(path, "r", encoding="utf-8") as fh:
        data = yaml.safe_load(fh) or {}
    merged: dict = {}
    for inc in data.pop("include", []) or []:
        merged = deep_merge(merged, _load_raw(path.parent / inc, _seen + (path,)))
    return deep_merge(merged, data)


def config_hash(cfg: dict) -> str:
    payload = json.dumps(_unwrap(cfg), sort_keys=True, default=str)
    return hashlib.sha256(payload.encode("utf-8")).hexdigest()[:16]


def load_config(path: str | Path = "configs/default.yaml", overrides: dict | None = None) -> Cfg:
    """Load a YAML config (with includes) and return an attribute dict."""
    p = Path(path)
    if not p.is_absolute() and not p.exists():
        p = REPO_ROOT / p
    raw = _load_raw(p)
    if overrides:
        raw = deep_merge(raw, overrides)
    cfg = _wrap(raw)
    cfg["_meta"] = Cfg({"path": str(p), "hash": config_hash(raw)})
    return cfg


def resolve_path(rel: str | Path) -> Path:
    """Resolve a repo-relative path."""
    p = Path(rel)
    return p if p.is_absolute() else REPO_ROOT / p


def walk(cfg: dict, prefix: str = "") -> Iterator[tuple[str, Any]]:
    for k, v in cfg.items():
        key = f"{prefix}.{k}" if prefix else k
        if isinstance(v, dict):
            yield from walk(v, key)
        else:
            yield key, v
