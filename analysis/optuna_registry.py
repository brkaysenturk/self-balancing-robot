#!/usr/bin/env python3
"""
================================================================================
MODUL: OPTUNA CALISMALARI ICIN SSOT KAYIT DEFTERI VE 2-ASAMALI AKTARIM YARDIMCILARI
================================================================================
`STUDY_ORDER` icindeki her calisma ayni 2-asamali is akisini izler:
  1. Asama 1 (Python Presweep): Hizli Python Optuna TPE kanonik `search_space`
     uzayini tarar ve `self_balancing_robot/config.py` dosyasina dokunmadan izole
     `<key>_python_presweep.json` (`schema_version: "2.0"`) ciktisi yazar.
  2. Asama 2 (Webots Optuna): Kalici paralel Webots Optuna TPE aktif taban
     adayini (Trial #0) ve Asama 1 on taramasindan secilen en iyi adaylari
     (Trial #1..K) sicak baslangic (warm-start) olarak yukler; tam kanonik arama
     uzayini korur (veya `--local-refine` ile daraltir).
================================================================================
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import threading
import time
from typing import Any

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]

STUDY_ORDER: tuple[str, ...] = (
    "fusion",
    "pid",
    "lqi",
    "dob",
    "turning",
    "homing",
)

ALL_STUDY_KEYS: tuple[str, ...] = (
    "pid",
    "lqi",
    "dob",
    "fusion",
    "turning",
    "homing",
    "lqi_dob",
    "pid_dob",
)

CANONICAL_ROOT = PROJECT_ROOT / "logs" / "optuna" / "canonical"


@dataclass(frozen=True)
class StudySpec:
    """Canonical specification for a 2-stage (Python presweep -> Webots) Optuna study."""

    key: str
    label: str
    search_space: dict[str, tuple[float, float]]
    log_scale_keys: frozenset[str]
    include_trim: bool
    base_controller: str | None
    presweep_dir: Path
    presweep_json: Path
    webots_dir: Path
    webots_db: Path
    webots_json: Path
    default_presweep_trials: int
    default_webots_trials: int
    default_port: int
    default_optuna_seed: int


_PID_BASE_SPACE: dict[str, tuple[float, float]] = {
    "KP_VOLT": (18.0, 75.0),
    "KD_VOLT": (0.25, 2.20),
    "KV_VEL": (0.10, 1.20),
    "KP_POS": (0.08, 0.65),
    "KP_VEL_DRIVE": (0.18, 1.15),
}

_PID_TRIM_SPACE: dict[str, tuple[float, float]] = {
    "KI_VEL_TRIM": (0.0, 0.08),
}

_LQI_GAIN_SPACE: dict[str, tuple[float, float]] = {
    "k_x": (3.0, 28.0),
    "k_v": (6.0, 35.0),
    "k_theta": (18.0, 75.0),
    "k_theta_dot": (0.30, 2.20),
    "k_i": (0.30, 8.0),
}

_DOB_SPACE: dict[str, tuple[float, float]] = {
    "dob_omega": (0.25, 6.0),
    "dob_q_omega": (1.5, 12.0),
    "dob_max_slew_rad_s": (0.005, 0.14),
    "dob_max_angle_rad": (0.015, 0.090),
}

_FUSION_SPACE: dict[str, tuple[float, float]] = {
    "kf_q_angle": (1.0e-7, 5.0e-4),
    "kf_q_bias": (1.0e-8, 5.0e-5),
    "kf_r_accel": (1.0e-3, 0.25),
    "rate_ema_alpha": (0.20, 0.99),
}

_TURNING_SPACE: dict[str, tuple[float, float]] = {
    "kp_turn": (0.15, 2.50),
    "ki_turn": (0.50, 12.0),
    "kp_yaw_hold": (0.30, 5.00),
    "turn_friction_tanh_gain": (1.5, 14.0),
    "turn_damping_ke_ratio": (0.0, 0.45),
}

_HOMING_SPACE: dict[str, tuple[float, float]] = {
    "kp_ir_turn": (1.50, 7.50),
    "kp_bearing_turn": (1.50, 7.50),
    "cruise_speed_mps": (0.045, 0.16),
    "creep_speed_mps": (0.025, 0.10),
    "max_homing_turn_rate": (0.80, 1.80),
    "dock_align_tolerance_rad": (0.025, 0.10),
}


def _make_spec(
    key: str,
    label: str,
    search_space: dict[str, tuple[float, float]],
    *,
    log_scale_keys: frozenset[str] = frozenset(),
    include_trim: bool = False,
    base_controller: str | None = None,
    default_presweep_trials: int,
    default_webots_trials: int,
    default_port: int,
    default_optuna_seed: int,
    root_dir: Path = CANONICAL_ROOT,
) -> StudySpec:
    study_root = root_dir / key
    presweep_dir = study_root / "stage1_python"
    webots_dir = study_root / "stage2_webots"
    return StudySpec(
        key=key,
        label=label,
        search_space=dict(search_space),
        log_scale_keys=log_scale_keys,
        include_trim=include_trim,
        base_controller=base_controller,
        presweep_dir=presweep_dir,
        presweep_json=study_root / f"{key}_python_presweep.json",
        webots_dir=webots_dir,
        webots_db=webots_dir / "study.db",
        webots_json=study_root / f"{key}_webots_optuna_results.json",
        default_presweep_trials=default_presweep_trials,
        default_webots_trials=default_webots_trials,
        default_port=default_port,
        default_optuna_seed=default_optuna_seed,
    )


STUDY_SPECS: dict[str, StudySpec] = {
    "pid": _make_spec(
        "pid",
        "PID (Kaskad Denge + Trim)",
        {**_PID_BASE_SPACE, **_PID_TRIM_SPACE},
        include_trim=True,
        default_presweep_trials=360,
        default_webots_trials=180,
        default_port=1420,
        default_optuna_seed=731,
    ),
    "lqi": _make_spec(
        "lqi",
        "LQI (5-Durumlu Denge)",
        _LQI_GAIN_SPACE,
        default_presweep_trials=300,
        default_webots_trials=150,
        default_port=1425,
        default_optuna_seed=732,
    ),
    "dob": _make_spec(
        "dob",
        "DOB (Paylasilan Momentum)",
        _DOB_SPACE,
        base_controller="lqi",
        default_presweep_trials=240,
        default_webots_trials=120,
        default_port=1430,
        default_optuna_seed=733,
    ),
    "fusion": _make_spec(
        "fusion",
        "Sensor Fuzyonu (2-Durumlu Kalman + EMA)",
        _FUSION_SPACE,
        log_scale_keys=frozenset({"kf_q_angle", "kf_q_bias", "kf_r_accel"}),
        base_controller="both",
        default_presweep_trials=240,
        default_webots_trials=120,
        default_port=1435,
        default_optuna_seed=734,
    ),
    "turning": _make_spec(
        "turning",
        "Diferansiyel PI Donus & Yonelim",
        _TURNING_SPACE,
        base_controller="pid",
        default_presweep_trials=300,
        default_webots_trials=150,
        default_port=1440,
        default_optuna_seed=735,
    ),
    "homing": _make_spec(
        "homing",
        "38 kHz IR Istasyon Yanasma (Homing)",
        _HOMING_SPACE,
        base_controller="pid",
        default_presweep_trials=360,
        default_webots_trials=180,
        default_port=1445,
        default_optuna_seed=736,
    ),
    "lqi_dob": _make_spec(
        "lqi_dob",
        "Birlesik LQI + DOB",
        {**_LQI_GAIN_SPACE, **_DOB_SPACE},
        base_controller="lqi",
        default_presweep_trials=540,
        default_webots_trials=270,
        default_port=1450,
        default_optuna_seed=737,
    ),
    "pid_dob": _make_spec(
        "pid_dob",
        "Birlesik PID + DOB",
        {**_PID_BASE_SPACE, **_PID_TRIM_SPACE, **_DOB_SPACE},
        include_trim=True,
        base_controller="pid",
        default_presweep_trials=600,
        default_webots_trials=300,
        default_port=1455,
        default_optuna_seed=738,
    ),
}


def get_study_spec(key: str, *, root_dir: Path | None = None) -> StudySpec:
    """Returns canonical StudySpec for `key`, raising KeyError with valid options if unknown."""
    if key not in STUDY_SPECS:
        raise KeyError(
            f"Unknown Optuna study '{key}'. Valid keys: {', '.join(ALL_STUDY_KEYS)}"
        )
    base = STUDY_SPECS[key]
    if root_dir is None:
        return base
    return _make_spec(
        base.key,
        base.label,
        base.search_space,
        log_scale_keys=base.log_scale_keys,
        include_trim=base.include_trim,
        base_controller=base.base_controller,
        default_presweep_trials=base.default_presweep_trials,
        default_webots_trials=base.default_webots_trials,
        default_port=base.default_port,
        default_optuna_seed=base.default_optuna_seed,
        root_dir=Path(root_dir).resolve(),
    )


def _atomic_write_json(path: Path, payload: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp_path = path.with_name(f"{path.stem}.tmp.{os.getpid()}.{threading.get_ident()}{path.suffix}")
    text = json.dumps(payload, indent=2, ensure_ascii=False)
    tmp_path.write_text(text, encoding="utf-8")
    for attempt in range(12):
        try:
            os.replace(tmp_path, path)
            return
        except PermissionError:
            time.sleep(0.05 * (attempt + 1))
    path.write_text(text, encoding="utf-8")
    if tmp_path.exists():
        tmp_path.unlink(missing_ok=True)


def normalize_params(
    raw: dict[str, Any],
    space: dict[str, tuple[float, float]],
) -> dict[str, float] | None:
    """Normalizes a parameter dictionary onto `space` (finite checks + bounds clipping)."""
    if not isinstance(raw, dict):
        return None
    out: dict[str, float] = {}
    for k, (lo, hi) in space.items():
        if k not in raw:
            return None
        val_raw = raw[k]
        if isinstance(val_raw, bool):
            return None
        try:
            val = float(val_raw)
        except (TypeError, ValueError):
            return None
        if not math.isfinite(val):
            return None
        out[k] = float(np.clip(val, float(lo), float(hi)))
    return out


def is_distinct_candidate(
    cand: dict[str, float],
    existing_list: list[dict[str, float]],
    space: dict[str, tuple[float, float]],
    *,
    log_scale_keys: frozenset[str] = frozenset(),
    min_norm_dist: float = 0.02,
) -> bool:
    """Checks whether `cand` is at least `min_norm_dist` (normalized L-inf) away from existing entries."""
    for prev in existing_list:
        max_diff = 0.0
        for k, (lo, hi) in space.items():
            lo_f = float(lo)
            hi_f = float(hi)
            if k in log_scale_keys and lo_f > 0.0:
                span = max(1e-9, math.log10(hi_f) - math.log10(lo_f))
                va = math.log10(max(lo_f, float(cand[k])))
                vb = math.log10(max(lo_f, float(prev[k])))
                diff = abs(va - vb) / span
            else:
                span = max(1e-9, hi_f - lo_f)
                diff = abs(float(cand[k]) - float(prev[k])) / span
            if diff > max_diff:
                max_diff = diff
        if max_diff < min_norm_dist:
            return False
    return True


def save_presweep_result(
    study_key: str,
    *,
    search_space: dict[str, tuple[float, float]],
    n_trials: int,
    best_trial_number: int | None,
    baseline_cost: float | None,
    best_cost: float | None,
    baseline_params: dict[str, Any],
    best_params: dict[str, Any],
    top_k_params: list[dict[str, Any]] | None = None,
    log_scale_keys: frozenset[str] = frozenset(),
    out_path: Path | None = None,
    extra: dict[str, Any] | None = None,
) -> Path:
    """Writes a standardized Stage-1 Python presweep JSON artifact (`schema_version: 2.0`)."""
    spec = get_study_spec(study_key)
    target_path = Path(out_path) if out_path is not None else spec.presweep_json

    norm_base = normalize_params(baseline_params, search_space)
    norm_best = normalize_params(best_params, search_space)
    norm_top: list[dict[str, float]] = []
    if norm_best is not None:
        norm_top.append(norm_best)
    for cand in top_k_params or []:
        nc = normalize_params(cand, search_space)
        if nc is not None and is_distinct_candidate(
            nc, norm_top, search_space, log_scale_keys=log_scale_keys, min_norm_dist=0.02
        ):
            norm_top.append(nc)

    base_c = float(baseline_cost) if baseline_cost is not None and math.isfinite(float(baseline_cost)) else None
    best_c = float(best_cost) if best_cost is not None and math.isfinite(float(best_cost)) else None
    accepted = bool(best_c is not None and (base_c is None or best_c < base_c))

    payload: dict[str, Any] = {
        "schema_version": "2.0",
        "stage": "python_presweep",
        "study_key": spec.key,
        "label": spec.label,
        "timestamp": time.strftime("%Y-%m-%d %H:%M:%S"),
        "search_space": {k: [float(lo), float(hi)] for k, (lo, hi) in search_space.items()},
        "n_trials": int(n_trials),
        "best_trial_number": int(best_trial_number) if best_trial_number is not None else None,
        "baseline_cost": base_c,
        "best_cost": best_c,
        "accepted": accepted,
        "baseline_params": norm_base if norm_base is not None else dict(baseline_params),
        "best_params": norm_best if norm_best is not None else dict(best_params),
        "top_k_params": norm_top,
        "source_files_modified": False,
    }
    if extra:
        payload["extra"] = extra

    _atomic_write_json(target_path, payload)
    return target_path


def save_webots_result(
    study_key: str,
    *,
    report_payload: dict[str, Any],
    search_space: dict[str, tuple[float, float]],
    out_path: Path | None = None,
) -> Path:
    """Writes a standardized Stage-2 Webots Optuna JSON summary (`schema_version: 2.0`)."""
    spec = get_study_spec(study_key)
    target_path = Path(out_path) if out_path is not None else spec.webots_json

    baseline_rec = report_payload.get("baseline") or {}
    best_rec = report_payload.get("best_eligible") or {}
    base_cost_raw = baseline_rec.get("cost")
    best_cost_raw = best_rec.get("cost")
    base_c = float(base_cost_raw) if base_cost_raw is not None and math.isfinite(float(base_cost_raw)) else None
    best_c = float(best_cost_raw) if best_cost_raw is not None and math.isfinite(float(best_cost_raw)) else None

    payload: dict[str, Any] = {
        "schema_version": "2.0",
        "stage": "webots_optuna",
        "study_key": spec.key,
        "label": spec.label,
        "timestamp": time.strftime("%Y-%m-%d %H:%M:%S"),
        "search_space": {k: [float(lo), float(hi)] for k, (lo, hi) in search_space.items()},
        "n_trials": int(report_payload.get("trials_completed", 0)),
        "eligible_trials": int(report_payload.get("eligible_trials", 0)),
        "baseline_cost": base_c,
        "best_cost": best_c,
        "best_trial": best_rec.get("trial_number"),
        "accepted": bool(best_rec and (base_c is None or (best_c is not None and best_c < base_c))),
        "baseline_params": baseline_rec.get("params"),
        "best_params": best_rec.get("params") if best_rec else baseline_rec.get("params"),
        "improvement_pct": float(report_payload.get("improvement_pct", 0.0)),
        "source_files_modified": False,
    }
    _atomic_write_json(target_path, payload)
    return target_path


def load_presweep_candidates(
    study_key: str,
    *,
    search_space: dict[str, tuple[float, float]],
    max_candidates: int = 4,
    presweep_path: Path | str | None = None,
    log_scale_keys: frozenset[str] = frozenset(),
) -> tuple[list[dict[str, float]], Path | None]:
    """Loads up to `max_candidates` normalized warm-start parameter dicts from Stage-1 JSON."""
    candidates_paths: list[Path] = []
    if presweep_path is not None:
        p = Path(presweep_path)
        if p.is_dir():
            candidates_paths.append(p / f"{study_key}_python_presweep.json")
            candidates_paths.extend(sorted(p.glob("*_python_presweep.json")))
            candidates_paths.append(p / "top_candidates.json")
            candidates_paths.append(p / "best_params.json")
        else:
            candidates_paths.append(p)
    else:
        spec = get_study_spec(study_key)
        candidates_paths.append(spec.presweep_json)
        candidates_paths.append(spec.presweep_dir / "top_candidates.json")

    seen_paths: set[Path] = set()
    for path in candidates_paths:
        if path in seen_paths or not path.is_file():
            continue
        seen_paths.add(path)
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue

        raw_list: list[dict[str, Any]] = []
        if isinstance(data, dict):
            if isinstance(data.get("top_k_params"), list) and data["top_k_params"]:
                for item in data["top_k_params"]:
                    if isinstance(item, dict):
                        raw_list.append(item)
            elif isinstance(data.get("candidates"), list):
                for item in data["candidates"]:
                    if isinstance(item, dict) and isinstance(item.get("params"), dict):
                        raw_list.append(item["params"])
            elif isinstance(data.get("best_params"), dict):
                raw_list.append(data["best_params"])
            elif isinstance(data.get("params"), dict):
                raw_list.append(data["params"])
        elif isinstance(data, list):
            for item in data:
                if isinstance(item, dict):
                    raw_list.append(item["params"] if isinstance(item.get("params"), dict) else item)

        out: list[dict[str, float]] = []
        for raw in raw_list:
            normed = normalize_params(raw, search_space)
            if normed is None:
                continue
            if not out or is_distinct_candidate(
                normed, out, search_space, log_scale_keys=log_scale_keys, min_norm_dist=0.02
            ):
                out.append(normed)
                if len(out) >= max(1, int(max_candidates)):
                    break
        if out:
            return out, path
    return [], None


def build_webots_enqueued_trials(
    study_key: str,
    active_baseline: dict[str, Any],
    *,
    search_space: dict[str, tuple[float, float]],
    extra_anchors: list[dict[str, Any]] | None = None,
    max_presweep: int = 4,
    presweep_path: Path | str | None = None,
    log_scale_keys: frozenset[str] = frozenset(),
) -> tuple[list[dict[str, float]], dict[str, Any]]:
    """Builds Webots enqueue list: Trial #0 = active baseline (if in-bounds), Trial #1..K = Stage-1 presweep."""
    enqueued: list[dict[str, float]] = []
    norm_base = normalize_params(active_baseline, search_space)
    if norm_base is not None:
        in_bounds = all(
            float(search_space[k][0]) - 1e-9 <= float(active_baseline[k]) <= float(search_space[k][1]) + 1e-9
            for k in search_space
        )
        if in_bounds:
            enqueued.append(norm_base)

    presweep_cands, source_path = load_presweep_candidates(
        study_key,
        search_space=search_space,
        max_candidates=max_presweep,
        presweep_path=presweep_path,
        log_scale_keys=log_scale_keys,
    )
    n_presweep_added = 0
    for cand in presweep_cands:
        if not enqueued or is_distinct_candidate(
            cand, enqueued, search_space, log_scale_keys=log_scale_keys, min_norm_dist=0.015
        ):
            enqueued.append(cand)
            n_presweep_added += 1

    for anchor in extra_anchors or []:
        norm_anchor = normalize_params(anchor, search_space)
        if norm_anchor is not None and (
            not enqueued
            or is_distinct_candidate(
                norm_anchor, enqueued, search_space, log_scale_keys=log_scale_keys, min_norm_dist=0.015
            )
        ):
            enqueued.append(norm_anchor)

    if not enqueued and norm_base is not None:
        enqueued.append(norm_base)

    meta = {
        "presweep_source": str(source_path) if source_path is not None else None,
        "n_presweep_candidates": len(presweep_cands),
        "n_presweep_enqueued": n_presweep_added,
        "total_enqueued": len(enqueued),
    }
    return enqueued, meta
