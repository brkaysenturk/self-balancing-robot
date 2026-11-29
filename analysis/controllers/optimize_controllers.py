#!/usr/bin/env python3
"""
================================================================================
MODUL: BIRLESIK OPTUNA TPE KONTROLCU OPTIMIZASYON PAKETI (PID / LQI / DOB)
================================================================================
Kaskad PID, Auto-LQI (DARE Q/R agirlik aramasi), Paylasilan Acisal-Momentum
Bozucu Gozlemleyicisi (DOB) ve birlesik LQI+DOB / PID+DOB yapilarini dogrudan
Webots R2025a fizik motoru uzerinde cok-senaryolu ve alan-rastgelelestirmeli
olarak optimize eder.

Guvenlik siniri: Bu betik kaynak kodlardaki (`config.py`, `lqi_gains.json`,
`pid_candidate_params.json`) onayli kazanc degerlerini OTOMATIK OLARAK
DEGISTIRMEZ; tum sonuclari yalnizca `--out-dir` altina yazar.
================================================================================
"""

from __future__ import annotations

import argparse
import csv
from dataclasses import replace as dc_replace
from datetime import datetime
import json
import math
import os
from pathlib import Path
import random
import re
import shutil
import subprocess
import sys
import tempfile
import time
from typing import Any, Callable

import numpy as np
import optuna

ROOT = Path(__file__).resolve().parents[2]
PID_OPT_DIR = ROOT / "analysis" / "controllers" / "pid"
LQI_OPT_DIR = ROOT / "analysis" / "controllers" / "lqi"
CTRL_OPT_DIR = ROOT / "analysis" / "controllers"
for _p in (str(ROOT), str(PID_OPT_DIR), str(LQI_OPT_DIR), str(CTRL_OPT_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from analysis.optuna_registry import (  # noqa: E402
    STUDY_SPECS,
    build_webots_enqueued_trials,
    is_distinct_candidate,
    load_presweep_candidates,
    save_presweep_result,
    save_webots_result,
)
from design_lqi import (  # noqa: E402
    PlantParameters,
    build_continuous_model,
    design_lqi,
    discretize_zoh,
)
from optuna_utils import recommended_startup_trials, recommended_total_trials  # noqa: E402
from self_balancing_robot import (  # noqa: E402
    CONFIG,
    DCMotorModel,
    HardwarePlantModel,
    IRHomingController,
    LQIGains,
    LQIController,
    PIDController,
    RobotConfig,
    SensorFusion,
)
from simulation_runner import domain_params_for_seed, get_webots_executable  # noqa: E402
from webots_optuna_runtime import (  # noqa: E402
    atomic_write_json,
    cleanup_webots,
    create_extern_world,
    init_wal_study,
    launch_webots_extern,
    make_rdb_storage,
    run_locked_ask_tell_optimize,
    run_parallel_worker_pool,
    setup_webots_python_env,
)

TARGETS: tuple[str, ...] = (
    "pid",
    "lqi",
    "dob",
    "lqi_dob",
    "pid_dob",
    "fusion",
    "turning",
    "homing",
)

PID_KEYS: tuple[str, ...] = (
    "KP_VOLT",
    "KD_VOLT",
    "KV_VEL",
    "KP_POS",
    "KP_VEL_DRIVE",
)

FUSION_KEYS: tuple[str, ...] = (
    "kf_q_angle",
    "kf_q_bias",
    "kf_r_accel",
    "rate_ema_alpha",
)

TURNING_KEYS: tuple[str, ...] = (
    "kp_turn",
    "ki_turn",
    "kp_yaw_hold",
    "turn_friction_tanh_gain",
    "turn_damping_ke_ratio",
)

HOMING_KEYS: tuple[str, ...] = (
    "kp_ir_turn",
    "kp_bearing_turn",
    "cruise_speed_mps",
    "creep_speed_mps",
    "max_homing_turn_rate",
    "dock_align_tolerance_rad",
)

PID_SPACE: dict[str, tuple[float, float]] = {
    k: STUDY_SPECS["pid"].search_space[k] for k in PID_KEYS
}

PID_TRIM_SPACE: dict[str, tuple[float, float]] = {
    "KI_VEL_TRIM": STUDY_SPECS["pid"].search_space["KI_VEL_TRIM"],
}

LQI_QR_SPACE: dict[str, tuple[float, float]] = {
    "q_x": (30.0, 2000.0),
    "q_v": (100.0, 5000.0),
    "q_theta": (500.0, 60000.0),
    "q_theta_dot": (0.15, 18.0),
    "q_i": (10.0, 600.0),
    "r_weight": (0.05, 25.0),
}

LQI_GAIN_SPACE: dict[str, tuple[float, float]] = dict(STUDY_SPECS["lqi"].search_space)

DOB_SPACE: dict[str, tuple[float, float]] = dict(STUDY_SPECS["dob"].search_space)

FUSION_SPACE: dict[str, tuple[float, float]] = dict(STUDY_SPECS["fusion"].search_space)

TURNING_SPACE: dict[str, tuple[float, float]] = dict(STUDY_SPECS["turning"].search_space)

HOMING_SPACE: dict[str, tuple[float, float]] = dict(STUDY_SPECS["homing"].search_space)

LOG_SCALE_PARAMS: frozenset[str] = frozenset(
    set(LQI_QR_SPACE.keys()) | {"kf_q_angle", "kf_q_bias", "kf_r_accel"}
)

DEFAULT_SCENARIOS: dict[str, tuple[int, float, dict[str, str]]] = {
    "push": (3000, 1.0, {"TEST_PUSH_COMMANDS": "500:1.5,1700:-1.5"}),
    "driving": (
        3000,
        1.2,
        {"TEST_DRIVE_COMMANDS": "200:W,1000:SPACE,1600:S,2400:SPACE"},
    ),
    "turns": (
        2200,
        0.9,
        {"TEST_DRIVE_COMMANDS": "200:A,700:SPACE,1000:D,1500:SPACE"},
    ),
    "imu_offset": (
        2200,
        1.1,
        {
            "TEST_PUSH_COMMANDS": "500:1.5,1400:-1.5",
            "DOMAIN_PITCH_OFFSET_DEG": "1.0",
            "DOMAIN_COM_OFFSET_Y_MM": "-1.0",
            "DOMAIN_MOTOR_ASYMMETRY": "-0.04",
        },
    ),
    "low_batt": (
        2200,
        1.0,
        {
            "TEST_DRIVE_COMMANDS": "200:W,900:SPACE",
            "DOMAIN_V_BATTERY": "10.5",
            "DOMAIN_MASS_SCALE": "1.12",
            "DOMAIN_PITCH_OFFSET_DEG": "-0.5",
            "DOMAIN_COM_OFFSET_Y_MM": "1.0",
            "DOMAIN_COM_OFFSET_X_MM": "3.0",
            "DOMAIN_COM_OFFSET_Z_MM": "5.0",
            "DOMAIN_MOTOR_ASYMMETRY": "0.05",
        },
    ),
}

PID_ACCEPTANCE_SCENARIOS: dict[str, tuple[int, float, dict[str, str]]] = {
    "push": DEFAULT_SCENARIOS["push"],
    "push_4n": (1000, 1.0, {"TEST_PUSH_COMMANDS": "400:4.0"}),
    "driving_pid": (
        2600,
        1.2,
        {"TEST_DRIVE_COMMANDS": "200:W,650:SPACE,1600:S,2100:SPACE"},
    ),
    "turns": DEFAULT_SCENARIOS["turns"],
    "imu_offset": DEFAULT_SCENARIOS["imu_offset"],
    "low_batt": DEFAULT_SCENARIOS["low_batt"],
}

FAST_SCENARIOS: dict[str, tuple[int, float, dict[str, str]]] = {
    "driving": (
        1800,
        1.2,
        {"TEST_DRIVE_COMMANDS": "150:W,550:SPACE,950:S,1350:SPACE"},
    ),
    "imu_offset": (
        1600,
        1.1,
        {"TEST_PUSH_COMMANDS": "400:1.5,1000:-1.5", "DOMAIN_PITCH_OFFSET_DEG": "1.0"},
    ),
}

HOMING_SCENARIO: tuple[int, float, dict[str, str]] = (
    2200,
    1.2,
    {"TEST_INIT_POSE": "-0.10,1.12,-0.22", "TEST_DRIVE_COMMANDS": "100:H"},
)

FUSION_SCENARIOS: dict[str, tuple[int, float, dict[str, str]]] = {
    "push": DEFAULT_SCENARIOS["push"],
    "driving": DEFAULT_SCENARIOS["driving"],
    "imu_offset": (
        2200,
        1.2,
        {
            "TEST_PUSH_COMMANDS": "500:1.5,1400:-1.5",
            "DOMAIN_PITCH_OFFSET_DEG": "1.0",
            "DOMAIN_GYRO_BIAS_RADS": "0.015",
        },
    ),
    "low_batt": DEFAULT_SCENARIOS["low_batt"],
}

FUSION_FAST_SCENARIOS: dict[str, tuple[int, float, dict[str, str]]] = {
    "driving": FAST_SCENARIOS["driving"],
    "imu_offset": (
        1600,
        1.2,
        {
            "TEST_PUSH_COMMANDS": "400:1.5,1000:-1.5",
            "DOMAIN_PITCH_OFFSET_DEG": "1.0",
            "DOMAIN_GYRO_BIAS_RADS": "0.015",
        },
    ),
}

TURNING_SCENARIOS: dict[str, tuple[int, float, dict[str, str]]] = {
    "turns": DEFAULT_SCENARIOS["turns"],
    "turns_reverse": (
        2200,
        1.1,
        {"TEST_DRIVE_COMMANDS": "200:A,650:D,1150:SPACE,1450:D,1900:SPACE"},
    ),
    "driving": DEFAULT_SCENARIOS["driving"],
    "low_batt": DEFAULT_SCENARIOS["low_batt"],
}

TURNING_FAST_SCENARIOS: dict[str, tuple[int, float, dict[str, str]]] = {
    "turns": DEFAULT_SCENARIOS["turns"],
    "turns_reverse": (
        1800,
        1.1,
        {"TEST_DRIVE_COMMANDS": "150:A,550:D,950:SPACE,1200:D,1550:SPACE"},
    ),
}

HOMING_SUITE_SCENARIOS: dict[str, tuple[int, float, dict[str, str]]] = {
    "homing_left": (
        2200,
        1.1,
        {"TEST_INIT_POSE": "-0.10,1.12,-0.22", "TEST_DRIVE_COMMANDS": "100:H"},
    ),
    "homing_right": (
        2200,
        1.1,
        {"TEST_INIT_POSE": "0.10,1.12,0.22", "TEST_DRIVE_COMMANDS": "100:H"},
    ),
    "homing_center_angled": (
        2200,
        1.2,
        {"TEST_INIT_POSE": "0.03,1.16,-0.32", "TEST_DRIVE_COMMANDS": "100:H"},
    ),
}

CLEARED_ENV_KEYS: tuple[str, ...] = (
    "PID_PARAMS_FILE",
    "PID_TRIM_GAIN",
    "LQI_GAINS_FILE",
    "DOB_PARAMS_FILE",
    "FUSION_PARAMS_FILE",
    "TURN_PARAMS_FILE",
    "HOMING_PARAMS_FILE",
    "FUSION_RATE_EMA_ALPHA",
    "TEST_INIT_POSE",
    "TEST_DRIVE_COMMANDS",
    "TEST_PUSH_COMMANDS",
    "DOMAIN_V_BATTERY",
    "DOMAIN_MASS_SCALE",
    "DOMAIN_PITCH_OFFSET_DEG",
    "DOMAIN_GYRO_BIAS_RADS",
    "DOMAIN_ENCODER_PPR",
)


def scoring_profile_for_target(target: str) -> str:
    """Hedef kontrolcu/alt-sistem icin uygun maliyet profilini dondurur."""
    if target == "fusion":
        return "fusion"
    if target == "turning":
        return "turning"
    if target == "homing":
        return "homing"
    return "balance"


def scenarios_for_target(
    target: str,
    *,
    fast: bool = False,
    include_homing: bool = False,
    include_pid_acceptance: bool = True,
) -> dict[str, tuple[int, float, dict[str, str]]]:
    """Hedef alt-sistem icin senaryo paketini olusturur."""
    if target == "fusion":
        raw_scenarios = FUSION_FAST_SCENARIOS if fast else FUSION_SCENARIOS
    elif target == "turning":
        raw_scenarios = TURNING_FAST_SCENARIOS if fast else TURNING_SCENARIOS
    elif target == "homing":
        items = list(HOMING_SUITE_SCENARIOS.items())
        raw_scenarios = dict(items[:2] if fast else items)
    elif target in ("pid", "pid_dob") and not fast and include_pid_acceptance:
        raw_scenarios = PID_ACCEPTANCE_SCENARIOS
    else:
        raw_scenarios = FAST_SCENARIOS if fast else DEFAULT_SCENARIOS

    base_scenarios: dict[str, tuple[int, float, dict[str, str]]] = {
        k: (st, w, dict(ev)) for k, (st, w, ev) in raw_scenarios.items()
    }
    if include_homing and target != "homing":
        base_scenarios["homing"] = (
            HOMING_SCENARIO[0],
            HOMING_SCENARIO[1],
            dict(HOMING_SCENARIO[2]),
        )
    return base_scenarios


def resolve_base_controller(target: str, base_controller: str | None = None) -> str:
    """Hedef optimizasyon modu icin gecerli temel kontrolcuyu ('pid' | 'lqi') dondurur."""
    if target not in TARGETS:
        raise ValueError(f"Unsupported optimization target: {target!r}")
    if base_controller is not None and base_controller not in ("pid", "lqi"):
        raise ValueError(f"Unsupported base_controller: {base_controller!r}")

    if target in ("pid", "pid_dob"):
        if base_controller == "lqi":
            raise ValueError(f"Target {target!r} requires base_controller='pid'")
        return "pid"
    if target in ("lqi", "lqi_dob"):
        if base_controller == "pid":
            raise ValueError(f"Target {target!r} requires base_controller='lqi'")
        return "lqi"
    if target in ("fusion", "turning", "homing"):
        return base_controller or "pid"
    return base_controller or "lqi"


def get_search_space(
    target: str,
    include_trim: bool = False,
) -> dict[str, tuple[float, float]]:
    """Secili hedef icin Optuna arama uzayini olusturur."""
    if target not in TARGETS:
        raise ValueError(f"Unsupported optimization target: {target!r}")

    space: dict[str, tuple[float, float]] = {}
    if target in ("pid", "pid_dob"):
        space.update(PID_SPACE)
        if include_trim:
            space.update(PID_TRIM_SPACE)
    if target in ("lqi", "lqi_dob"):
        space.update(LQI_GAIN_SPACE)
    if target in ("dob", "lqi_dob", "pid_dob"):
        space.update(DOB_SPACE)
    if target == "fusion":
        space.update(FUSION_SPACE)
    elif target == "turning":
        space.update(TURNING_SPACE)
    elif target == "homing":
        space.update(HOMING_SPACE)
    return space


def baseline_trial_params(
    target: str, include_trim: bool = False
) -> dict[str, float]:
    """Trial 0 karsilastirmasi icin mevcut SSOT taban parametrelerini dondurur."""
    if target not in TARGETS:
        raise ValueError(f"Unsupported optimization target: {target!r}")

    c = CONFIG.control
    f = CONFIG.fusion
    h = CONFIG.homing
    params: dict[str, float] = {}
    if target in ("pid", "pid_dob"):
        params.update(
            {
                "KP_VOLT": float(c.kp_volt),
                "KD_VOLT": float(c.kd_volt),
                "KV_VEL": float(c.kv_vel),
                "KP_POS": float(c.kp_pos),
                "KP_VEL_DRIVE": float(c.kp_vel_drive),
            }
        )
        if include_trim:
            params["KI_VEL_TRIM"] = float(c.ki_vel_trim)
    if target in ("lqi", "lqi_dob"):
        params.update(
            {
                "k_x": float(c.lqi_k_x),
                "k_v": float(c.lqi_k_v),
                "k_theta": float(c.lqi_k_theta),
                "k_theta_dot": float(c.lqi_k_theta_dot),
                "k_i": float(c.lqi_k_i),
            }
        )
    if target in ("dob", "lqi_dob", "pid_dob"):
        params.update(
            {
                "dob_omega": float(c.dob_omega),
                "dob_q_omega": float(c.dob_q_omega),
                "dob_max_slew_rad_s": float(c.dob_max_slew_rad_s),
                "dob_max_angle_rad": float(c.dob_max_angle_rad),
            }
        )
    if target == "fusion":
        params.update(
            {
                "kf_q_angle": float(f.kf_q_angle),
                "kf_q_bias": float(f.kf_q_bias),
                "kf_r_accel": float(f.kf_r_accel),
                "rate_ema_alpha": float(f.rate_ema_alpha),
            }
        )
    elif target == "turning":
        params.update(
            {
                "kp_turn": float(c.kp_turn),
                "ki_turn": float(c.ki_turn),
                "kp_yaw_hold": float(c.kp_yaw_hold),
                "turn_friction_tanh_gain": float(c.turn_friction_tanh_gain),
                "turn_damping_ke_ratio": float(c.turn_damping_ke_ratio),
            }
        )
    elif target == "homing":
        params.update(
            {
                "kp_ir_turn": float(h.kp_ir_turn),
                "kp_bearing_turn": float(h.kp_bearing_turn),
                "cruise_speed_mps": float(h.cruise_speed_mps),
                "creep_speed_mps": float(h.creep_speed_mps),
                "max_homing_turn_rate": float(h.max_homing_turn_rate),
                "dock_align_tolerance_rad": float(h.dock_align_tolerance_rad),
            }
        )
    return params


def _resolve_lqi_design(
    params: dict[str, float],
) -> tuple[tuple[float, float, float, float, float], float | None, dict[str, Any]]:
    """Doğrudan 5 LQI kazancı ya da DARE Q/R sentezinden geçerli kazanç demeti üretir."""
    if "k_theta" in params:
        gains_only = (
            float(params["k_x"]),
            float(params["k_v"]),
            float(params["k_theta"]),
            float(params["k_theta_dot"]),
            float(params["k_i"]),
        )
        if any(not math.isfinite(g) or g <= 0.0 for g in gains_only):
            raise ValueError(f"Invalid direct LQI gains: {gains_only}")
        p = PlantParameters()
        a_c, b_c = build_continuous_model(p)
        a_d4, b_d4 = discretize_zoh(a_c, b_c, p.dt)
        a_d5 = np.zeros((5, 5), dtype=float)
        a_d5[:4, :4] = a_d4
        a_d5[4, 0] = p.dt
        a_d5[4, 4] = 1.0
        b_d5 = np.zeros((5, 1), dtype=float)
        b_d5[:4, :] = b_d4
        k_opt = -np.array([gains_only], dtype=float)
        spectral_radius = float(np.max(np.abs(np.linalg.eigvals(a_d5 - b_d5 @ k_opt))))
        payload: dict[str, Any] = {
            "mode": "direct_gains",
            "k_x": gains_only[0],
            "k_v": gains_only[1],
            "k_theta": gains_only[2],
            "k_theta_dot": gains_only[3],
            "k_i": gains_only[4],
            "spectral_radius": spectral_radius,
        }
        return gains_only, spectral_radius, payload

    try:
        lqi_result = design_lqi(
            q_diag=(
                float(params["q_x"]),
                float(params["q_v"]),
                float(params["q_theta"]),
                float(params["q_theta_dot"]),
                float(params["q_i"]),
            ),
            r_weight=float(params["r_weight"]),
        )
    except RuntimeError as exc:
        raise ValueError(f"DARE failed to converge: {exc}") from exc
    spectral_radius = float(lqi_result["spectral_radius"])
    gains_only = (
        float(lqi_result["k_x"]),
        float(lqi_result["k_v"]),
        float(lqi_result["k_theta"]),
        float(lqi_result["k_theta_dot"]),
        float(lqi_result["k_i"]),
    )
    if (
        not math.isfinite(spectral_radius)
        or spectral_radius >= 0.9999
        or any(not math.isfinite(g) or g <= 0.0 for g in gains_only)
    ):
        raise ValueError(f"Unstable or invalid DARE solution (rho={spectral_radius})")
    return gains_only, spectral_radius, dict(lqi_result)


def materialize_controller_files(
    target: str,
    base_controller: str | None,
    params: dict[str, float],
    run_dir: Path,
) -> tuple[dict[str, str], dict[str, object]]:
    """
    Aday parametrelerini kontrolculerin okudugu JSON/ortam dosyalarina donusturur.
    LQI hedefleri icin DARE veya dogrudan 5-kazancli yapiyi uretir.
    """
    controller = resolve_base_controller(target, base_controller)
    dob_enabled = target in ("dob", "lqi_dob", "pid_dob")
    run_dir.mkdir(parents=True, exist_ok=True)

    env_updates: dict[str, str] = {
        "ROBOT_CONTROLLER": controller,
        "ROBOT_ENABLE_DOB": "1" if dob_enabled else "0",
    }
    meta: dict[str, object] = {
        "target": target,
        "base_controller": controller,
        "dob_enabled": dob_enabled,
    }

    if target in ("pid", "pid_dob"):
        pid_payload = {k: float(params[k]) for k in PID_KEYS}
        pid_path = run_dir / "pid_params.json"
        pid_path.write_text(json.dumps(pid_payload, indent=2), encoding="utf-8")
        env_updates["PID_PARAMS_FILE"] = str(pid_path)
        meta["pid_params"] = pid_payload
        if "KI_VEL_TRIM" in params:
            trim_val = float(params["KI_VEL_TRIM"])
            env_updates["PID_TRIM_GAIN"] = f"{trim_val:.8g}"
            meta["ki_vel_trim"] = trim_val

    if target in ("lqi", "lqi_dob"):
        gains_only, spectral_radius, lqi_result = _resolve_lqi_design(params)
        lqi_path = run_dir / "lqi_gains.json"
        lqi_path.write_text(json.dumps(lqi_result, indent=2), encoding="utf-8")
        env_updates["LQI_GAINS_FILE"] = str(lqi_path)
        meta["lqi_design"] = {
            "mode": lqi_result.get("mode", "dare"),
            "k_x": gains_only[0],
            "k_v": gains_only[1],
            "k_theta": gains_only[2],
            "k_theta_dot": gains_only[3],
            "k_i": gains_only[4],
            **({"spectral_radius": spectral_radius} if spectral_radius is not None else {}),
        }

    if dob_enabled:
        dob_payload = {
            "omega": float(params["dob_omega"]),
            "q_omega": float(params["dob_q_omega"]),
            "max_slew_rad_s": float(params["dob_max_slew_rad_s"]),
            "max_angle_rad": float(params["dob_max_angle_rad"]),
        }
        dob_path = run_dir / "dob_params.json"
        dob_path.write_text(json.dumps(dob_payload, indent=2), encoding="utf-8")
        env_updates["DOB_PARAMS_FILE"] = str(dob_path)
        meta["dob_params"] = dob_payload

    if target == "fusion":
        fusion_payload = {k: float(params[k]) for k in FUSION_KEYS}
        fusion_path = run_dir / "fusion_params.json"
        fusion_path.write_text(json.dumps(fusion_payload, indent=2), encoding="utf-8")
        env_updates["FUSION_PARAMS_FILE"] = str(fusion_path)
        meta["fusion_params"] = fusion_payload
    elif "RATE_EMA_ALPHA" in params:
        rate_alpha = float(params["RATE_EMA_ALPHA"])
        env_updates["FUSION_RATE_EMA_ALPHA"] = f"{rate_alpha:.8g}"
        meta["rate_ema_alpha"] = rate_alpha

    if target == "turning":
        turn_payload = {k: float(params[k]) for k in TURNING_KEYS}
        turn_path = run_dir / "turn_params.json"
        turn_path.write_text(json.dumps(turn_payload, indent=2), encoding="utf-8")
        env_updates["TURN_PARAMS_FILE"] = str(turn_path)
        meta["turn_params"] = turn_payload

    if target == "homing":
        homing_payload = {k: float(params[k]) for k in HOMING_KEYS}
        homing_path = run_dir / "homing_params.json"
        homing_path.write_text(json.dumps(homing_payload, indent=2), encoding="utf-8")
        env_updates["HOMING_PARAMS_FILE"] = str(homing_path)
        meta["homing_params"] = homing_payload

    return env_updates, meta


def _build_motor_model() -> DCMotorModel:
    m = CONFIG.motor
    return DCMotorModel(
        v_battery=m.v_battery,
        r_armature=m.r_armature,
        gear_ratio=m.gear_ratio,
        kt_motor=m.kt_motor,
        ke_motor=m.ke_motor,
        efficiency=m.efficiency,
        coulomb_friction=m.coulomb_friction,
        viscous_friction=m.viscous_friction,
        driver_resistance=m.driver_resistance,
        deadband_volts=m.deadband_volts,
        breakaway_omega=m.breakaway_omega,
        coulomb_tanh_gain=m.coulomb_tanh_gain,
        zoh_friction_slope=m.zoh_friction_slope,
        i_no_load=m.i_no_load,
        max_torque=m.max_torque,
        max_pwm=m.max_pwm,
    )


def _straight_yaw_hold_rms_deg(yaw_deg: np.ndarray, turn_target: np.ndarray) -> float:
    """Duz gidis / durus bolumlerindeki goreli yonelim sapmasinin RMS degerini (deg) olcer."""
    straight = np.abs(turn_target) < 0.01
    if not straight.any():
        return 0.0
    errs: list[np.ndarray] = []
    n = len(straight)
    idx = 0
    while idx < n:
        if not straight[idx]:
            idx += 1
            continue
        end = idx + 1
        while end < n and straight[end]:
            end += 1
        if end - idx >= 20:
            seg = yaw_deg[idx + 10 : end] - yaw_deg[idx + 10]
            errs.append(seg)
        idx = end
    if not errs:
        return 0.0
    cat = np.concatenate(errs)
    return float(np.sqrt(np.mean(cat ** 2)))


def score_arrays(
    *,
    step: np.ndarray,
    time_arr: np.ndarray,
    pitch: np.ndarray,
    velocity: np.ndarray,
    target: np.ndarray,
    left_volts: np.ndarray,
    right_volts: np.ndarray,
    box_dropped: np.ndarray,
    omega: np.ndarray,
    yaw_rate: np.ndarray | None = None,
    slip_speed: np.ndarray | None = None,
    est_pitch_err: np.ndarray | None = None,
    turn_omega: np.ndarray | None = None,
    turn_target: np.ndarray | None = None,
    yaw_deg: np.ndarray | None = None,
    steps: int,
    scenario_name: str,
    weight: float = 1.0,
    stdout: str = "",
    homing_docked_flag: bool | None = None,
    homing_dock_time_s: float | None = None,
    homing_max_front_y: float | None = None,
    homing_max_funnel_x: float | None = None,
    homing_final_yaw_deg: float | None = None,
    v_battery: float = CONFIG.motor.v_battery,
) -> dict[str, Any]:
    """Bellek ici dizilerden veya CSV'den fiziksel metrik sozlugunu hesaplar."""
    n_rows = int(len(step))
    if n_rows == 0 or n_rows != steps - 1 or int(round(float(step[-1]))) != steps:
        return {
            "scenario": scenario_name,
            "weight": float(weight),
            "failure": f"Incomplete trace ({n_rows}/{steps - 1} rows)",
        }

    yaw_rate_arr = yaw_rate if yaw_rate is not None else np.zeros_like(omega)
    slip_arr = slip_speed if slip_speed is not None else np.zeros_like(pitch)

    arrays_to_check = (
        step,
        time_arr,
        pitch,
        velocity,
        target,
        left_volts,
        right_volts,
        box_dropped,
        omega,
        yaw_rate_arr,
        slip_arr,
    )
    if not all(np.isfinite(arr).all() for arr in arrays_to_check):
        return {
            "scenario": scenario_name,
            "weight": float(weight),
            "failure": "Non-finite telemetry values",
        }

    expected_steps = np.arange(2, steps + 1, dtype=float)
    if not np.array_equal(step, expected_steps) or not np.allclose(
        np.diff(time_arr), 0.01, atol=1e-4
    ):
        return {
            "scenario": scenario_name,
            "weight": float(weight),
            "failure": "Disordered sample timestamps",
        }

    motor = _build_motor_model()
    wheel_half_track = CONFIG.mechanics.track_width / (2.0 * CONFIG.mechanics.wheel_radius)

    batt_currents = np.empty(n_rows, dtype=float)
    for idx in range(n_rows):
        dw = float(yaw_rate_arr[idx]) * wheel_half_track
        _, i_l = motor.compute_torque(float(left_volts[idx]), float(omega[idx]) + dw)
        _, i_r = motor.compute_torque(float(right_volts[idx]), float(omega[idx]) - dw)
        batt_currents[idx] = motor.estimate_battery_current(
            float(left_volts[idx]), i_l, float(right_volts[idx]), i_r, v_batt=v_battery
        )

    push_4n_checked = bool(scenario_name == "push_4n" and steps >= 950)
    tail = time_arr >= 8.5 if push_4n_checked else time_arr >= (steps * 0.01 - 3.0)
    if not tail.any():
        tail = np.ones(n_rows, dtype=bool)
    tail_peak_pitch_deg = float(np.max(np.abs(pitch[tail])))
    if scenario_name == "driving_pid" and steps >= 2500:
        pos = np.cumsum(velocity) * 0.01
        stop_win = (time_arr >= 13.0) & (time_arr < 16.0)
        if bool(stop_win.any()):
            drive_dist_checked = True
            drive_dist_m = float(np.mean(pos[stop_win]) - pos[0])
            drive_stop_mean_vel = float(np.mean(np.abs(velocity[stop_win])))
            drive_stop_max_vel = float(np.max(np.abs(velocity[stop_win])))
        else:
            drive_dist_checked = False
            drive_dist_m = 0.0
            drive_stop_mean_vel = 0.0
            drive_stop_max_vel = 0.0
    else:
        drive_dist_checked = False
        drive_dist_m = 0.0
        drive_stop_mean_vel = 0.0
        drive_stop_max_vel = 0.0

    dv = np.diff(np.column_stack([left_volts, right_volts]), axis=0) / 0.01
    homing_required = scenario_name == "homing" or scenario_name.startswith("homing_")
    if homing_docked_flag is None:
        homing_docked = "[IR DOCKED]" in stdout if homing_required else True
    else:
        homing_docked = bool(homing_docked_flag) if homing_required else True

    pitch_est_err_rms_deg = (
        float(np.sqrt(np.mean(est_pitch_err ** 2)))
        if est_pitch_err is not None and len(est_pitch_err) == n_rows
        else 0.0
    )
    turn_err_rms = (
        float(np.sqrt(np.mean((turn_omega - turn_target) ** 2)))
        if (
            turn_omega is not None
            and turn_target is not None
            and len(turn_omega) == n_rows
            and len(turn_target) == n_rows
        )
        else 0.0
    )
    yaw_hold_err_rms_deg = (
        _straight_yaw_hold_rms_deg(yaw_deg, turn_target)
        if (
            yaw_deg is not None
            and turn_target is not None
            and len(yaw_deg) == n_rows
            and len(turn_target) == n_rows
        )
        else 0.0
    )
    dock_time = (
        float(homing_dock_time_s)
        if homing_dock_time_s is not None
        else (float(steps * 0.01) if homing_required else 0.0)
    )

    return {
        "scenario": scenario_name,
        "weight": float(weight),
        "box_dropped": bool(box_dropped.any()),
        "peak_pitch_deg": float(np.max(np.abs(pitch))),
        "pitch_rms_deg": float(np.sqrt(np.mean(pitch ** 2))),
        "pitch_est_err_rms_deg": pitch_est_err_rms_deg,
        "vel_err_rms": float(np.sqrt(np.mean((velocity - target) ** 2))),
        "tail_rms_speed": float(np.sqrt(np.mean(velocity[tail] ** 2))),
        "tail_max_speed": float(np.max(np.abs(velocity[tail]))),
        "tail_peak_pitch_deg": tail_peak_pitch_deg,
        "push_4n_checked": push_4n_checked,
        "drive_dist_checked": drive_dist_checked,
        "drive_dist_m": drive_dist_m,
        "drive_stop_mean_vel": drive_stop_mean_vel,
        "drive_stop_max_vel": drive_stop_max_vel,
        "voltage_rms": float(np.sqrt(np.mean(0.5 * (left_volts ** 2 + right_volts ** 2)))),
        "voltage_slew_rms": float(np.sqrt(np.mean(dv ** 2))) if len(dv) else 0.0,
        "slip_rms": float(np.sqrt(np.mean(slip_arr ** 2))),
        "slip_over_005_fraction": float(np.mean(np.abs(slip_arr) > 0.05)),
        "batt_current_rms": float(np.sqrt(np.mean(batt_currents ** 2))),
        "turn_err_rms": turn_err_rms,
        "yaw_hold_err_rms_deg": yaw_hold_err_rms_deg,
        "homing_required": homing_required,
        "homing_docked": homing_docked,
        "homing_dock_time_s": dock_time,
        "homing_max_front_y": homing_max_front_y,
        "homing_max_funnel_x": homing_max_funnel_x,
        "homing_final_yaw_deg": homing_final_yaw_deg,
    }


def parse_and_measure_trace(
    csv_path: Path,
    steps: int,
    scenario_name: str,
    weight: float = 1.0,
    stdout: str = "",
    v_battery: float = CONFIG.motor.v_battery,
) -> dict[str, Any]:
    """`evaluation.csv` izini dogrular ve fiziksel metrik sozlugunu cikarir."""
    if not csv_path.is_file():
        return {
            "scenario": scenario_name,
            "weight": weight,
            "failure": "Missing evaluation.csv",
        }

    with csv_path.open(encoding="utf-8") as f:
        rows = list(csv.DictReader(f))

    if not rows:
        return {
            "scenario": scenario_name,
            "weight": float(weight),
            "failure": f"Incomplete trace (0/{steps - 1} rows)",
        }

    trace = {key: np.array([float(row[key]) for row in rows]) for key in rows[0]}
    dock_time: float | None = None
    if "homing_docked" in trace:
        dock_hits = np.where(trace["homing_docked"] >= 0.5)[0]
        if len(dock_hits) > 0:
            dock_time = float(trace["time"][int(dock_hits[0])])
    return score_arrays(
        step=trace["step"],
        time_arr=trace["time"],
        pitch=trace["pitch"],
        velocity=trace["velocity"],
        target=trace["target"],
        left_volts=trace["left_volts"],
        right_volts=trace["right_volts"],
        box_dropped=trace["box_dropped"],
        omega=trace["omega"],
        yaw_rate=trace.get("yaw_rate"),
        slip_speed=trace.get("slip_speed"),
        turn_omega=trace.get("turn_omega"),
        yaw_deg=trace.get("yaw"),
        steps=steps,
        scenario_name=scenario_name,
        weight=weight,
        stdout=stdout,
        homing_dock_time_s=dock_time,
        v_battery=v_battery,
    )


def score_run_bundle(
    bundle: dict[str, dict[str, Any]],
    total_expected: int | None = None,
    scoring_profile: str = "balance",
) -> tuple[bool, float, dict[str, Any]]:
    """
    Cok-senaryolu Webots olcum paketini sert uygunluk kosullari + agirlikli
    cok-hedefli fiziksel maliyet ile puanlar.

    Dondurur: `(is_eligible, total_cost, summary_dict)`.
    """
    if not bundle:
        raise ValueError("Simulation run bundle cannot be empty")
    n_total = max(len(bundle), int(total_expected)) if total_expected is not None else len(bundle)

    failed_reasons: list[str] = []
    weighted_costs: list[float] = []
    weights: list[float] = []
    per_scenario: dict[str, dict[str, Any]] = {}

    for key, m in bundle.items():
        weight = float(m.get("weight", 1.0))
        if not math.isfinite(weight) or weight <= 0.0:
            weight = 1.0

        if "failure" in m and m["failure"]:
            failed_reasons.append(f"{key}:{m['failure']}")
            per_scenario[key] = {"eligible": False, "failure": m["failure"], "cost": 1e6}
            continue

        peak_pitch = float(m.get("peak_pitch_deg", 0.0))
        pitch_rms = float(m.get("pitch_rms_deg", 0.0))
        vel_err_rms = float(m.get("vel_err_rms", 0.0))
        tail_rms = float(m.get("tail_rms_speed", 0.0))
        tail_max_speed = float(m.get("tail_max_speed", 0.0))
        tail_peak_pitch = float(m.get("tail_peak_pitch_deg", 0.0))
        push_4n_checked = bool(m.get("push_4n_checked", False))
        drive_dist_checked = bool(m.get("drive_dist_checked", False))
        drive_dist_m = float(m.get("drive_dist_m", 0.0))
        drive_stop_mean_vel = float(m.get("drive_stop_mean_vel", 0.0))
        drive_stop_max_vel = float(m.get("drive_stop_max_vel", 0.0))
        voltage_rms = float(m.get("voltage_rms", 0.0))
        voltage_slew_rms = float(m.get("voltage_slew_rms", 0.0))
        batt_current_rms = float(m.get("batt_current_rms", 0.0))
        slip_frac = float(m.get("slip_over_005_fraction", 0.0))
        box_dropped = bool(m.get("box_dropped", False))
        homing_required = bool(m.get("homing_required", False))
        homing_docked = bool(m.get("homing_docked", True))

        numeric_fields = (
            peak_pitch,
            pitch_rms,
            vel_err_rms,
            tail_rms,
            tail_max_speed,
            tail_peak_pitch,
            drive_dist_m,
            drive_stop_mean_vel,
            drive_stop_max_vel,
            voltage_rms,
            voltage_slew_rms,
            batt_current_rms,
            slip_frac,
        )
        if not all(math.isfinite(val) for val in numeric_fields):
            failed_reasons.append(f"{key}:non_finite")
            per_scenario[key] = {"eligible": False, "failure": "non_finite", "cost": 1e6}
            continue

        scenario_fail: list[str] = []
        if box_dropped:
            scenario_fail.append("box_dropped")
        max_pitch_limit = 20.0 if push_4n_checked else 15.0
        if peak_pitch > max_pitch_limit:
            scenario_fail.append(f"peak_pitch={peak_pitch:.2f}>{max_pitch_limit:.0f}")
        if push_4n_checked:
            if tail_peak_pitch > 2.0:
                scenario_fail.append(f"push_4n_tail_pitch={tail_peak_pitch:.2f}>2.0")
            if tail_max_speed > 0.05:
                scenario_fail.append(f"push_4n_tail_vel={tail_max_speed:.3f}>0.05")
        if drive_dist_checked:
            if not (0.80 <= drive_dist_m <= 1.20):
                scenario_fail.append(f"drive_dist={drive_dist_m:.3f}m_out_of_[0.8,1.2]")
            if drive_stop_mean_vel >= 0.02:
                scenario_fail.append(f"drive_stop_mean_vel={drive_stop_mean_vel:.3f}>=0.02")
            if drive_stop_max_vel >= 0.04:
                scenario_fail.append(f"drive_stop_max_vel={drive_stop_max_vel:.3f}>=0.04")
        if slip_frac > 0.05:
            scenario_fail.append(f"slip_frac={slip_frac:.3f}>0.05")
        if homing_required and not homing_docked:
            scenario_fail.append("homing_not_docked")
        if homing_required:
            h_front_y = m.get("homing_max_front_y")
            h_funnel_x = m.get("homing_max_funnel_x")
            h_yaw_deg = m.get("homing_final_yaw_deg")
            if h_front_y is not None and float(h_front_y) > 1.448:
                scenario_fail.append(f"homing_bumper_hit={float(h_front_y):.3f}>1.448")
            if h_funnel_x is not None and float(h_funnel_x) > 0.014:
                scenario_fail.append(f"homing_funnel_x={float(h_funnel_x):.3f}>0.014")
            if h_yaw_deg is not None and float(h_yaw_deg) > 6.0:
                scenario_fail.append(f"homing_yaw={float(h_yaw_deg):.2f}>6.0")

        raw_cost = (
            (pitch_rms / 1.0) ** 2
            + (vel_err_rms / 0.05) ** 2
            + 2.0 * (tail_rms / 0.02) ** 2
            + 0.1 * (voltage_rms / 12.0) ** 2
            + 0.2 * (voltage_slew_rms / 100.0) ** 2
            + 0.05 * (batt_current_rms / 1.0) ** 2
            + 0.02 * (peak_pitch / 10.0) ** 2
        )
        if drive_dist_checked:
            raw_cost += 0.5 * ((drive_dist_m - 1.0) / 0.10) ** 2
        if scoring_profile == "fusion":
            pitch_est_err_rms = float(m.get("pitch_est_err_rms_deg", 0.0))
            raw_cost += 1.5 * (pitch_est_err_rms / 0.30) ** 2
        elif scoring_profile == "turning":
            turn_err_rms = float(m.get("turn_err_rms", 0.0))
            yaw_hold_err_rms = float(m.get("yaw_hold_err_rms_deg", 0.0))
            raw_cost += 2.0 * (turn_err_rms / 0.12) ** 2 + 0.5 * (yaw_hold_err_rms / 1.5) ** 2
        elif scoring_profile == "homing":
            h_dock_t = float(m.get("homing_dock_time_s", 15.0) or 15.0)
            h_yaw_val = float(m.get("homing_final_yaw_deg") or 0.0)
            h_funnel_val = float(m.get("homing_max_funnel_x") or 0.0)
            raw_cost += (
                0.8 * (h_dock_t / 15.0) ** 2
                + 1.5 * (h_yaw_val / 3.0) ** 2
                + 1.5 * (h_funnel_val / 0.008) ** 2
            )

        if scenario_fail:
            reason = ",".join(scenario_fail)
            failed_reasons.append(f"{key}:{reason}")
            per_scenario[key] = {
                "eligible": False,
                "failure": reason,
                "cost": float(raw_cost),
                "peak_pitch_deg": peak_pitch,
            }
        else:
            weighted_costs.append(weight * raw_cost)
            weights.append(weight)
            per_scenario[key] = {
                "eligible": True,
                "cost": float(raw_cost),
                "peak_pitch_deg": peak_pitch,
                "pitch_rms_deg": pitch_rms,
                "tail_rms_speed": tail_rms,
                "slip_over_005_fraction": slip_frac,
                "batt_current_rms": batt_current_rms,
            }

    if failed_reasons:
        n_passed = len(weights)
        n_not_passed = max(1, n_total - n_passed)
        mean_partial = float(sum(weighted_costs) / sum(weights)) if weights else 0.0
        penalty = float(1e6 + 1e4 * n_not_passed + min(mean_partial, 9999.0))
        return False, penalty, {
            "eligible": False,
            "failed_reasons": failed_reasons,
            "per_scenario": per_scenario,
            "cost": penalty,
        }

    weighted_mean = float(sum(weighted_costs) / sum(weights))
    worst_raw = max(item["cost"] for item in per_scenario.values())
    total_cost = float(weighted_mean + 0.25 * worst_raw)
    return True, total_cost, {
        "eligible": True,
        "failed_reasons": [],
        "weighted_mean_cost": weighted_mean,
        "worst_scenario_cost": float(worst_raw),
        "per_scenario": per_scenario,
        "cost": total_cost,
    }


class UnifiedWebotsEvaluator:
    """Izole gecici proje kopyasi uzerinde Webots deneme kosularini yurutur."""

    def __init__(
        self,
        out_dir: Path,
        seeds: tuple[int, ...] = (42,),
        fast: bool = False,
        include_homing: bool = False,
        port: int = 1420,
        executable: str | None = None,
        target: str = "pid",
    ) -> None:
        self.out_dir = out_dir
        self.seeds = tuple(seeds) if seeds else (42,)
        self.fast = fast
        self.include_homing = include_homing
        self.port = int(port)
        self.executable = executable or get_webots_executable()
        self.target = target

        self._temp_ctx = tempfile.TemporaryDirectory(prefix="optuna_webots_")
        self.project = Path(self._temp_ctx.name) / "project"
        self.project.mkdir(parents=True, exist_ok=True)
        for folder in ("self_balancing_robot", "webots"):
            shutil.copytree(
                ROOT / folder,
                self.project / folder,
                ignore=shutil.ignore_patterns("__pycache__", "*.wbproj", ".*.jpg", ".*.png"),
            )

        self.world = self.project / "webots" / "worlds" / "self_balancing_robot.wbt"
        if not self.world.is_file():
            raise FileNotFoundError(f"Active Webots world missing: {self.world}")
        world_text = self.world.read_text(encoding="utf-8")
        self.world_source = re.sub(r"(?m)^\s*randomSeed\s+\d+\s*$", "", world_text)

        self.scenarios = scenarios_for_target(
            target,
            fast=fast,
            include_homing=include_homing,
        )

    def close(self) -> None:
        self._temp_ctx.cleanup()

    def __enter__(self) -> "UnifiedWebotsEvaluator":
        return self

    def __exit__(self, *_: object) -> None:
        self.close()

    def __call__(
        self,
        trial_number: int,
        target: str,
        base_controller: str | None,
        params: dict[str, float],
    ) -> tuple[bool, float, dict[str, Any]]:
        trial_dir = self.out_dir / f"trial_{trial_number:04d}"
        try:
            ctrl_env, meta = materialize_controller_files(
                target=target,
                base_controller=base_controller,
                params=params,
                run_dir=trial_dir,
            )
        except (ValueError, RuntimeError) as exc:
            return False, 1e7, {"eligible": False, "failed_reasons": [str(exc)], "cost": 1e7}

        bundle: dict[str, dict[str, Any]] = {}
        early_stop = False

        for seed_idx, seed in enumerate(self.seeds):
            if early_stop:
                break
            seeded_world = self.world_source.replace(
                "WorldInfo {", f"WorldInfo {{\n  randomSeed {seed}"
            )
            self.world.write_text(seeded_world, encoding="utf-8")

            for scen_name, (steps, weight, scen_env) in self.scenarios.items():
                run_key = f"seed_{seed}_{scen_name}"
                run_dir = trial_dir / run_key
                run_dir.mkdir(parents=True, exist_ok=True)
                eval_path = run_dir / "evaluation.csv"
                log_path = run_dir / "telemetry.csv"

                env = os.environ.copy()
                for key in CLEARED_ENV_KEYS:
                    env.pop(key, None)

                env.update(
                    PYTHONDONTWRITEBYTECODE="1",
                    PYTHONUTF8="1",
                    PID_RANDOM_SEED=str(seed),
                    PID_EVALUATION_PATH=str(eval_path),
                    PID_LOG_PATH=str(log_path),
                    WEBOTS_TEST_STEPS=str(steps),
                )
                if len(self.seeds) > 1 and seed_idx > 0:
                    domain_extra = domain_params_for_seed(seed)
                    domain_extra.pop("DOMAIN_ENCODER_PPR", None)
                    env.update(domain_extra)
                env.update(scen_env)
                env.update(ctrl_env)

                try:
                    res = subprocess.run(
                        [
                            self.executable,
                            f"--port={self.port}",
                            "--minimize",
                            "--mode=fast",
                            "--stdout",
                            "--stderr",
                            str(self.world),
                        ],
                        cwd=str(self.project),
                        env=env,
                        capture_output=True,
                        text=True,
                        encoding="utf-8",
                        errors="replace",
                        timeout=75,
                    )
                except subprocess.TimeoutExpired:
                    bundle[run_key] = {
                        "scenario": scen_name,
                        "weight": weight,
                        "failure": "Webots timeout",
                    }
                    if trial_number > 0:
                        early_stop = True
                        break
                    continue

                stdout = res.stdout or ""
                stderr = res.stderr or ""
                (run_dir / "console.txt").write_text(stdout + stderr, encoding="utf-8")

                if res.returncode != 0:
                    bundle[run_key] = {
                        "scenario": scen_name,
                        "weight": weight,
                        "failure": f"exit_code={res.returncode}",
                    }
                elif "Robot devrildi" in stdout:
                    bundle[run_key] = {
                        "scenario": scen_name,
                        "weight": weight,
                        "failure": "robot_tipped",
                    }
                elif "Ilac kutusu hazneden dustu" in stdout:
                    bundle[run_key] = {
                        "scenario": scen_name,
                        "weight": weight,
                        "failure": "box_dropped_stdout",
                    }
                else:
                    v_batt = float(env.get("DOMAIN_V_BATTERY", CONFIG.motor.v_battery))
                    bundle[run_key] = parse_and_measure_trace(
                        csv_path=eval_path,
                        steps=steps,
                        scenario_name=scen_name,
                        weight=weight,
                        stdout=stdout,
                        v_battery=v_batt,
                    )

                if (
                    "failure" in bundle[run_key]
                    or bundle[run_key].get("box_dropped", False)
                    or bundle[run_key].get("peak_pitch_deg", 0.0)
                    > (20.0 if scen_name == "push_4n" else 15.0)
                ) and trial_number > 0:
                    early_stop = True
                    break

        eligible, total_cost, summary = score_run_bundle(
            bundle,
            total_expected=len(self.seeds) * len(self.scenarios),
            scoring_profile=scoring_profile_for_target(target),
        )
        summary["controller_meta"] = meta
        return eligible, total_cost, summary


def _parse_simulated_key(step: int, seq_str: str) -> int:
    """Ortam degiskeninden gelen adim tabanli test surus komutlarini cozumler."""
    if not seq_str:
        return 0
    sim_key = 0
    for item in seq_str.split(","):
        if ":" in item:
            step_str, k_str = item.split(":", 1)
            if step >= int(step_str):
                k = k_str.strip().upper()
                if k in ("W", "UP"):
                    sim_key = ord("W")
                elif k in ("S", "DOWN"):
                    sim_key = ord("S")
                elif k in ("A", "LEFT"):
                    sim_key = ord("A")
                elif k in ("D", "RIGHT"):
                    sim_key = ord("D")
                elif k in ("H", "HOME", "DOCK"):
                    sim_key = ord("H")
                elif k in ("M", "MODE"):
                    sim_key = ord("M")
                elif k in ("O", "DOB"):
                    sim_key = ord("O")
                elif k in ("SPACE", "STOP"):
                    sim_key = ord(" ")
    return sim_key


def _build_runtime_controller(
    target: str,
    base_controller: str | None,
    params: dict[str, float],
) -> tuple[RobotConfig, str, bool, LQIController | PIDController, dict[str, object]]:
    """Deneme parametrelerinden bellek-ici RobotConfig ve kontrolcu ornegi olusturur."""
    controller_mode = resolve_base_controller(target, base_controller)
    dob_enabled = target in ("dob", "lqi_dob", "pid_dob")
    ctrl_kwargs: dict[str, object] = {"enable_dob": dob_enabled}
    meta: dict[str, object] = {
        "target": target,
        "base_controller": controller_mode,
        "dob_enabled": dob_enabled,
    }

    fusion_kwargs: dict[str, float] = {}
    homing_kwargs: dict[str, float] = {}

    if target in ("pid", "pid_dob"):
        pid_payload = {k: float(params[k]) for k in PID_KEYS}
        ctrl_kwargs.update(
            kp_volt=pid_payload["KP_VOLT"],
            kd_volt=pid_payload["KD_VOLT"],
            kv_vel=pid_payload["KV_VEL"],
            kp_pos=pid_payload["KP_POS"],
            kp_vel_drive=pid_payload["KP_VEL_DRIVE"],
        )
        meta["pid_params"] = pid_payload
        if "KI_VEL_TRIM" in params:
            trim_val = float(params["KI_VEL_TRIM"])
            ctrl_kwargs["ki_vel_trim"] = trim_val
            meta["ki_vel_trim"] = trim_val

    lqi_gains: LQIGains | None = None
    if target in ("lqi", "lqi_dob"):
        gains_only, spectral_radius, lqi_payload = _resolve_lqi_design(params)
        lqi_gains = LQIGains(*gains_only)
        ctrl_kwargs.update(
            lqi_k_x=gains_only[0],
            lqi_k_v=gains_only[1],
            lqi_k_theta=gains_only[2],
            lqi_k_theta_dot=gains_only[3],
            lqi_k_i=gains_only[4],
        )
        meta["lqi_design"] = {
            "mode": lqi_payload.get("mode", "dare"),
            "k_x": gains_only[0],
            "k_v": gains_only[1],
            "k_theta": gains_only[2],
            "k_theta_dot": gains_only[3],
            "k_i": gains_only[4],
            **({"spectral_radius": spectral_radius} if spectral_radius is not None else {}),
        }

    if dob_enabled:
        dob_payload = {
            "omega": float(params["dob_omega"]),
            "q_omega": float(params["dob_q_omega"]),
            "max_slew_rad_s": float(params["dob_max_slew_rad_s"]),
            "max_angle_rad": float(params["dob_max_angle_rad"]),
        }
        ctrl_kwargs.update(
            dob_omega=dob_payload["omega"],
            dob_q_omega=dob_payload["q_omega"],
            dob_max_slew_rad_s=dob_payload["max_slew_rad_s"],
            dob_max_angle_rad=dob_payload["max_angle_rad"],
        )
        meta["dob_params"] = dob_payload

    if target == "fusion":
        fusion_payload = {k: float(params[k]) for k in FUSION_KEYS}
        fusion_kwargs.update(fusion_payload)
        meta["fusion_params"] = fusion_payload

    if target == "turning":
        turn_payload = {k: float(params[k]) for k in TURNING_KEYS}
        ctrl_kwargs.update(turn_payload)
        meta["turn_params"] = turn_payload

    if target == "homing":
        homing_payload = {k: float(params[k]) for k in HOMING_KEYS}
        homing_kwargs.update(homing_payload)
        meta["homing_params"] = homing_payload

    fusion_cfg = dc_replace(CONFIG.fusion, **fusion_kwargs) if fusion_kwargs else CONFIG.fusion
    homing_cfg = dc_replace(CONFIG.homing, **homing_kwargs) if homing_kwargs else CONFIG.homing

    cfg = dc_replace(
        CONFIG,
        control=dc_replace(CONFIG.control, **ctrl_kwargs),
        fusion=fusion_cfg,
        homing=homing_cfg,
    )
    if controller_mode == "lqi":
        controller: LQIController | PIDController = LQIController(cfg, gains=lqi_gains)
    else:
        controller = PIDController(cfg)
    controller.dob.set_enabled(dob_enabled)
    return cfg, controller_mode, dob_enabled, controller, meta


class PersistentWebotsRobotSession:
    """
    Tek bir kalici Webots `<extern>` sureci uzerinde tum senaryolari ve Optuna
    denemelerini fizik/durum sifirlamasi ile hizli bicimde yurutur.
    """

    def __init__(
        self,
        seeds: tuple[int, ...] = (42,),
        fast: bool = False,
        include_homing: bool = False,
        port: int = 1420,
        executable: str | None = None,
        target: str = "pid",
    ) -> None:
        self.seeds = tuple(seeds) if seeds else (42,)
        self.fast = fast
        self.include_homing = include_homing
        self.port = int(port)
        self.executable = executable or get_webots_executable()
        self.target = target

        for key in CLEARED_ENV_KEYS:
            os.environ.pop(key, None)

        self._temp_ctx = tempfile.TemporaryDirectory(prefix=f"optuna_extern_{self.port}_")
        self.project = Path(self._temp_ctx.name) / "project"
        self.project.mkdir(parents=True, exist_ok=True)
        for folder in ("self_balancing_robot", "webots"):
            shutil.copytree(
                ROOT / folder,
                self.project / folder,
                ignore=shutil.ignore_patterns("__pycache__", "*.wbproj", ".*.jpg", ".*.png"),
            )

        orig_world = self.project / "webots" / "worlds" / "self_balancing_robot.wbt"
        if not orig_world.is_file():
            raise FileNotFoundError(f"Active Webots world missing: {orig_world}")

        use_homing_world = include_homing or target == "homing"
        self.world_path = self.project / "webots" / "worlds" / f"optuna_extern_{self.port}.wbt"
        create_extern_world(
            orig_world=orig_world,
            worlds_dir=orig_world.parent,
            out_path=self.world_path,
            extern_controller="webots_self_balancing_robot",
            none_controllers=() if use_homing_world else ("ir_beacon",),
            random_seed=self.seeds[0],
        )

        setup_webots_python_env(self.project, executable=self.executable)
        self.proc: subprocess.Popen[str] | None = None
        self.robot: Any = None
        self.proc, url = launch_webots_extern(
            executable=self.executable,
            world_path=self.world_path,
            port=self.port,
            robot_name="robot",
            timeout_s=75.0,
        )
        os.environ["WEBOTS_CONTROLLER_URL"] = url

        from controller import Supervisor  # noqa: E402

        self.robot = Supervisor()
        self.timestep = int(self.robot.getBasicTimeStep()) or 10
        self.dt = self.timestep / 1000.0

        self.imu = self.robot.getDevice("imu")
        self.imu.enable(self.timestep)
        self.gyro = self.robot.getDevice("gyro")
        self.gyro.enable(self.timestep)
        self.accel = self.robot.getDevice("accel")
        self.accel.enable(self.timestep)

        self.left_motor = self.robot.getDevice("left_motor")
        self.right_motor = self.robot.getDevice("right_motor")
        self.left_encoder = self.robot.getDevice("left_encoder")
        self.right_encoder = self.robot.getDevice("right_encoder")
        self.left_encoder.enable(self.timestep)
        self.right_encoder.enable(self.timestep)

        self.tcrt5000 = self.robot.getDevice("tcrt5000")
        if self.tcrt5000:
            self.tcrt5000.enable(self.timestep)
        self.tsop_left = self.robot.getDevice("tsop_left")
        if self.tsop_left:
            self.tsop_left.enable(self.timestep)
        self.tsop_right = self.robot.getDevice("tsop_right")
        if self.tsop_right:
            self.tsop_right.enable(self.timestep)

        self.robot_node = self.robot.getSelf()
        physics_field = self.robot_node.getField("physics")
        physics_node = physics_field.getSFNode() if physics_field else None
        self.mass_field = physics_node.getField("mass") if physics_node else None
        self.base_body_mass = self.mass_field.getSFFloat() if self.mass_field else 0.83
        self.com_field = physics_node.getField("centerOfMass") if physics_node else None
        self.base_com = (
            list(self.com_field.getMFVec3f(0))
            if (self.com_field is not None and self.com_field.getCount() > 0)
            else [0.0, 0.0, 0.055]
        )

        self.wheel_nodes = [
            self.robot.getFromDef("pid_left_wheel"),
            self.robot.getFromDef("pid_right_wheel"),
        ]
        self.init_trans = list(self.robot_node.getField("translation").getSFVec3f())
        self.init_rot = list(self.robot_node.getField("rotation").getSFRotation())

        self.aspirin_node = self.robot.getFromDef("aspirin_box")
        self.init_aspirin_trans = (
            list(self.aspirin_node.getField("translation").getSFVec3f())
            if self.aspirin_node
            else None
        )
        self.init_aspirin_rot = (
            list(self.aspirin_node.getField("rotation").getSFRotation())
            if self.aspirin_node
            else None
        )
        self.dock_node = self.robot.getFromDef("ir_dock_station")
        self.scenarios = scenarios_for_target(
            self.target,
            fast=fast,
            include_homing=include_homing,
        )

    def close(self) -> None:
        cleanup_webots(self.robot, self.proc)
        self.robot = None
        self.proc = None
        try:
            self._temp_ctx.cleanup()
        except OSError:
            shutil.rmtree(self._temp_ctx.name, ignore_errors=True)

    def __enter__(self) -> "PersistentWebotsRobotSession":
        return self

    def __exit__(self, *_: object) -> None:
        self.close()

    def _run_scenario(
        self,
        *,
        cfg: RobotConfig,
        controller: LQIController | PIDController,
        seed: int,
        scen_name: str,
        steps: int,
        weight: float,
        scen_env: dict[str, str],
    ) -> dict[str, Any]:
        # Senaryolar arasi ODE/eklem durum sizintisini (state leak) tam sifirlama
        self.left_motor.setTorque(0.0)
        self.right_motor.setTorque(0.0)
        self.robot.simulationReset()
        self.robot.step(self.timestep)

        random.seed(int(seed))
        fusion = SensorFusion.from_config(cfg)
        controller.reset()
        homing = IRHomingController(cfg)
        motor_model = controller.motor
        effective_env = {**os.environ, **scen_env}
        hw_plant = HardwarePlantModel.from_env(cfg, effective_env)

        domain_v_batt = float(scen_env.get("DOMAIN_V_BATTERY", str(cfg.motor.v_battery)))
        domain_mass_scale = float(scen_env.get("DOMAIN_MASS_SCALE", "1.0"))
        domain_pitch_offset_rad = math.radians(
            float(scen_env.get("DOMAIN_PITCH_OFFSET_DEG", "0.0"))
        )
        physical_motor = (
            DCMotorModel(v_battery=domain_v_batt)
            if abs(domain_v_batt - cfg.motor.v_battery) > 1e-6
            else motor_model
        )
        v_batt_meas_step = domain_v_batt

        try:
            root_children = self.robot.getRoot().getField("children")
            world_info = root_children.getMFNode(0) if root_children else None
            seed_field = world_info.getField("randomSeed") if world_info else None
            if seed_field is not None:
                seed_field.setSFInt32(int(seed))
        except Exception:
            pass

        for rx_dev in (self.tsop_left, self.tsop_right):
            if rx_dev is not None:
                while rx_dev.getQueueLength() > 0:
                    rx_dev.nextPacket()

        # Fizik ve baslangic durusu sifirlama (sub-process ile birebir esdeger)
        self.left_motor.setAvailableTorque(physical_motor.max_torque)
        self.right_motor.setAvailableTorque(physical_motor.max_torque)
        self.left_motor.setTorque(0.0)
        self.right_motor.setTorque(0.0)
        if self.mass_field is not None:
            self.mass_field.setSFFloat(self.base_body_mass * domain_mass_scale)
        if self.com_field is not None and self.com_field.getCount() > 0:
            self.com_field.setMFVec3f(0, hw_plant.shifted_center_of_mass(self.base_com))

        spawn_trans = list(self.init_trans)
        spawn_rot = list(self.init_rot)
        box_trans = list(self.init_aspirin_trans) if self.init_aspirin_trans else None
        box_rot = list(self.init_aspirin_rot) if self.init_aspirin_rot else None
        init_spawn_pose = scen_env.get("TEST_INIT_POSE", "")
        if init_spawn_pose:
            parts = [float(x) for x in init_spawn_pose.split(",")]
            if len(parts) >= 3:
                spawn_trans = [parts[0], parts[1], self.init_trans[2]]
                spawn_rot = [0.0, 0.0, 1.0, parts[2]]
                if box_trans is not None:
                    box_trans = [parts[0], parts[1], self.init_aspirin_trans[2]]
                    box_rot = list(spawn_rot)

        self.robot_node.getField("translation").setSFVec3f(spawn_trans)
        self.robot_node.getField("rotation").setSFRotation(spawn_rot)
        if self.aspirin_node is not None and box_trans is not None and box_rot is not None:
            self.aspirin_node.getField("translation").setSFVec3f(box_trans)
            self.aspirin_node.getField("rotation").setSFRotation(box_rot)

        self.robot.simulationResetPhysics()
        self.robot_node.resetPhysics()
        if self.aspirin_node is not None:
            self.aspirin_node.resetPhysics()

        # On-adim sayisi kadar bellek dizileri
        n_expected = max(0, steps - 1)
        step_arr = np.empty(n_expected, dtype=float)
        time_arr = np.empty(n_expected, dtype=float)
        pitch_arr = np.empty(n_expected, dtype=float)
        est_err_arr = np.empty(n_expected, dtype=float)
        vel_arr = np.empty(n_expected, dtype=float)
        target_arr = np.empty(n_expected, dtype=float)
        left_v_arr = np.empty(n_expected, dtype=float)
        right_v_arr = np.empty(n_expected, dtype=float)
        box_arr = np.empty(n_expected, dtype=float)
        omega_arr = np.empty(n_expected, dtype=float)
        yaw_rate_arr = np.empty(n_expected, dtype=float)
        slip_arr = np.empty(n_expected, dtype=float)
        turn_omega_arr = np.empty(n_expected, dtype=float)
        turn_target_arr = np.empty(n_expected, dtype=float)
        yaw_deg_arr = np.empty(n_expected, dtype=float)

        push_schedule: dict[int, float] = {}
        test_push_seq = scen_env.get("TEST_PUSH_COMMANDS", "")
        if test_push_seq:
            for item in test_push_seq.split(","):
                if ":" in item:
                    s_str, f_str = item.split(":", 1)
                    push_schedule[int(s_str)] = float(f_str)
        test_drive_seq = scen_env.get("TEST_DRIVE_COMMANDS", "")

        last_raw_left_pos = 0.0
        last_raw_right_pos = 0.0
        last_left_pos = 0.0
        last_right_pos = 0.0
        prev_raw_vel = 0.0
        linear_accel_est = 0.0
        first_step = True
        step_count = 0
        sim_time = 0.0
        rec_idx = 0

        desired_v = 0.0
        desired_turn = 0.0
        target_velocity = 0.0
        turn_command = 0.0
        push_remaining_steps = 0
        push_force_y = 0.0
        box_dropped = False
        is_homing_scen = scen_name == "homing" or scen_name.startswith("homing_")
        homing_docked_seen = False
        homing_dock_time_s: float | None = None
        homing_max_front_y = -float("inf")
        homing_max_funnel_x = 0.0
        homing_final_yaw_deg = 0.0

        dt = self.dt
        c_off = math.cos(domain_pitch_offset_rad)
        s_off = math.sin(domain_pitch_offset_rad)
        has_pitch_offset = abs(domain_pitch_offset_rad) > 1e-9

        while self.robot.step(self.timestep) != -1:
            step_count += 1
            sim_time += dt

            gyro_vals = self.gyro.getValues()
            accel_vals = self.accel.getValues()
            raw_ay = accel_vals[1]
            raw_az = accel_vals[2]
            if has_pitch_offset:
                raw_ay, raw_az = (
                    raw_ay * c_off + raw_az * s_off,
                    -raw_ay * s_off + raw_az * c_off,
                )

            gyro_x = gyro_vals[0] + random.gauss(0.0, cfg.fusion.gyro_noise_std)
            accel_y = raw_ay + random.gauss(0.0, cfg.fusion.accel_noise_std)
            accel_z = raw_az + random.gauss(0.0, cfg.fusion.accel_noise_std)
            gyro_x, accel_y, accel_z = hw_plant.filter_imu(gyro_x, accel_y, accel_z, dt)

            raw_left_pos = self.left_encoder.getValue()
            raw_right_pos = self.right_encoder.getValue()
            left_pos = hw_plant.quantize_encoder(raw_left_pos)
            right_pos = hw_plant.quantize_encoder(raw_right_pos)

            if first_step:
                last_raw_left_pos = raw_left_pos
                last_raw_right_pos = raw_right_pos
                last_left_pos = left_pos
                last_right_pos = right_pos
                prev_raw_vel = 0.0
                linear_accel_est = 0.0
                fusion.update(gyro_x, accel_y, accel_z, dt)
                first_step = False
                continue

            phys_omega_left = (raw_left_pos - last_raw_left_pos) / dt
            phys_omega_right = (raw_right_pos - last_raw_right_pos) / dt
            last_raw_left_pos = raw_left_pos
            last_raw_right_pos = raw_right_pos
            omega_left = (left_pos - last_left_pos) / dt
            omega_right = (right_pos - last_right_pos) / dt
            last_left_pos = left_pos
            last_right_pos = right_pos

            raw_wheel_vel = -0.5 * (omega_left + omega_right) * cfg.mechanics.wheel_radius
            raw_linear_accel = (raw_wheel_vel - prev_raw_vel) / dt
            prev_raw_vel = raw_wheel_vel
            linear_accel_est = 0.80 * linear_accel_est + 0.20 * raw_linear_accel

            imu_rpy = self.imu.getRollPitchYaw()
            true_pitch_deg = math.degrees(imu_rpy[0])

            pitch_angle, filtered_rate = fusion.update(
                gyro_x, accel_y, accel_z, dt, linear_accel_y=linear_accel_est
            )
            pitch_deg = math.degrees(pitch_angle)
            controller.update_odometry(omega_left, omega_right, dt, pitch_rate=filtered_rate)

            if self.aspirin_node is not None:
                box_pos = self.aspirin_node.getPosition()
                rob_pos = self.robot_node.getPosition()
                dw = [box_pos[0] - rob_pos[0], box_pos[1] - rob_pos[1], box_pos[2] - rob_pos[2]]
                rot = self.robot_node.getOrientation()
                dx_loc = rot[0] * dw[0] + rot[3] * dw[1] + rot[6] * dw[2]
                dy_loc = rot[1] * dw[0] + rot[4] * dw[1] + rot[7] * dw[2]
                dz_loc = rot[2] * dw[0] + rot[5] * dw[1] + rot[8] * dw[2]
                if (
                    abs(dx_loc) > cfg.mechanics.payload_max_dx_m
                    or abs(dy_loc) > cfg.mechanics.payload_max_dy_m
                    or dz_loc < cfg.mechanics.payload_min_dz_m
                    or dz_loc > cfg.mechanics.payload_max_dz_m
                ):
                    self.left_motor.setTorque(0.0)
                    self.right_motor.setTorque(0.0)
                    return {
                        "scenario": scen_name,
                        "weight": float(weight),
                        "failure": "box_dropped_stdout",
                    }

            desired_v = 0.0
            desired_turn = 0.0
            sim_key = _parse_simulated_key(step_count, test_drive_seq)
            if step_count in push_schedule:
                push_remaining_steps = 8
                push_force_y = push_schedule[step_count]

            if sim_key > 0:
                if sim_key == ord("W"):
                    homing.stop()
                    desired_v += cfg.mechanics.drive_speed
                elif sim_key == ord("S"):
                    homing.stop()
                    desired_v -= cfg.mechanics.drive_speed
                elif sim_key == ord("A"):
                    homing.stop()
                    desired_turn -= cfg.mechanics.turn_speed
                elif sim_key == ord("D"):
                    homing.stop()
                    desired_turn += cfg.mechanics.turn_speed
                elif sim_key == ord("H"):
                    if not homing.active:
                        homing.start()
                elif sim_key == ord(" "):
                    homing.stop()
                    desired_v = 0.0
                    desired_turn = 0.0
                    target_velocity = 0.0

            if homing.active and self.dock_node is not None:
                homing.update_odometry(gyro_vals[2], dt)
                tcrt_val = self.tcrt5000.getValue() if self.tcrt5000 else None
                ir_reading = homing.observe_webots_receivers(
                    self.tsop_left,
                    self.tsop_right,
                    tcrt5000_raw=tcrt_val,
                )
                desired_v, desired_turn, is_docked = homing.compute_commands(ir_reading)
                if is_docked:
                    if homing_dock_time_s is None:
                        homing_dock_time_s = sim_time
                    if step_count % 20 == 0:
                        homing_docked_seen = True

            if max(abs(true_pitch_deg), abs(pitch_deg)) > cfg.mechanics.fall_limit_deg:
                self.left_motor.setTorque(0.0)
                self.right_motor.setTorque(0.0)
                return {
                    "scenario": scen_name,
                    "weight": float(weight),
                    "failure": "robot_tipped",
                }

            if homing.active and homing.docked:
                target_velocity = 0.0
                turn_command = 0.0
            else:
                vel_alpha = cfg.control.cmd_vel_alpha
                turn_alpha = cfg.control.cmd_turn_alpha
                target_velocity = (1.0 - vel_alpha) * target_velocity + vel_alpha * desired_v
                turn_command = (1.0 - turn_alpha) * turn_command + turn_alpha * desired_turn

            _, _, pwm_left, pwm_right = controller.compute(
                pitch_angle,
                filtered_rate,
                target_velocity,
                desired_v,
                turn_command,
                dt,
                v_battery_meas=v_batt_meas_step,
            )

            v_left = motor_model.pwm_to_voltage(pwm_left, v_battery_meas=v_batt_meas_step)
            v_right = motor_model.pwm_to_voltage(pwm_right, v_battery_meas=v_batt_meas_step)
            tau_left, tau_right, _, _, v_batt_meas_step = hw_plant.step_actuators(
                v_left,
                v_right,
                phys_omega_left,
                phys_omega_right,
                dt,
                physical_motor,
                domain_v_batt,
            )

            if push_remaining_steps > 0:
                push_remaining_steps -= 1
                try:
                    self.robot_node.addForceWithOffset(
                        [0.0, push_force_y, 0.0], [0.0, 0.0, 0.08], True
                    )
                except Exception:
                    try:
                        self.robot_node.addForce([0.0, push_force_y, 0.0], True)
                    except Exception:
                        pass

            self.left_motor.setTorque(tau_left)
            self.right_motor.setTorque(tau_right)

            orientation = self.robot_node.getOrientation()
            velocity = self.robot_node.getVelocity()
            rob_pos_step = self.robot_node.getPosition()
            if is_homing_scen:
                front_y = float(rob_pos_step[1]) + cfg.homing.receiver_forward_offset_m
                if front_y > homing_max_front_y:
                    homing_max_front_y = front_y
                if front_y >= 1.380:
                    homing_max_funnel_x = max(homing_max_funnel_x, abs(float(rob_pos_step[0])))
                homing_final_yaw_deg = abs(math.degrees(float(imu_rpy[2])))
            forward_velocity = sum(orientation[i * 3 + 1] * velocity[i] for i in range(3))
            wheel_slips = []
            for node in self.wheel_nodes:
                if node:
                    wv = node.getVelocity()
                    slip = (
                        (wv[0] - wv[4] * cfg.mechanics.wheel_radius) * orientation[1]
                        + (wv[1] + wv[3] * cfg.mechanics.wheel_radius) * orientation[4]
                    )
                    wheel_slips.append(slip)
            slip_speed = max((abs(x) for x in wheel_slips), default=float("nan"))

            if rec_idx < n_expected:
                step_arr[rec_idx] = float(step_count)
                time_arr[rec_idx] = sim_time
                pitch_arr[rec_idx] = true_pitch_deg
                est_err_arr[rec_idx] = pitch_deg - true_pitch_deg
                vel_arr[rec_idx] = forward_velocity
                target_arr[rec_idx] = target_velocity
                left_v_arr[rec_idx] = v_left
                right_v_arr[rec_idx] = v_right
                box_arr[rec_idx] = float(int(box_dropped))
                omega_arr[rec_idx] = 0.5 * (omega_left + omega_right)
                yaw_rate_arr[rec_idx] = velocity[5]
                slip_arr[rec_idx] = slip_speed
                turn_omega_arr[rec_idx] = controller.turn_omega
                turn_target_arr[rec_idx] = turn_command
                yaw_deg_arr[rec_idx] = math.degrees(float(imu_rpy[2]))
                rec_idx += 1

            if step_count >= steps:
                break

        self.left_motor.setTorque(0.0)
        self.right_motor.setTorque(0.0)

        return score_arrays(
            step=step_arr[:rec_idx],
            time_arr=time_arr[:rec_idx],
            pitch=pitch_arr[:rec_idx],
            velocity=vel_arr[:rec_idx],
            target=target_arr[:rec_idx],
            left_volts=left_v_arr[:rec_idx],
            right_volts=right_v_arr[:rec_idx],
            box_dropped=box_arr[:rec_idx],
            omega=omega_arr[:rec_idx],
            yaw_rate=yaw_rate_arr[:rec_idx],
            slip_speed=slip_arr[:rec_idx],
            est_pitch_err=est_err_arr[:rec_idx],
            turn_omega=turn_omega_arr[:rec_idx],
            turn_target=turn_target_arr[:rec_idx],
            yaw_deg=yaw_deg_arr[:rec_idx],
            steps=steps,
            scenario_name=scen_name,
            weight=weight,
            homing_docked_flag=homing_docked_seen,
            homing_dock_time_s=homing_dock_time_s,
            homing_max_front_y=homing_max_front_y if is_homing_scen else None,
            homing_max_funnel_x=homing_max_funnel_x if is_homing_scen else None,
            homing_final_yaw_deg=homing_final_yaw_deg if is_homing_scen else None,
            v_battery=domain_v_batt,
        )

    def __call__(
        self,
        trial_number: int,
        target: str,
        base_controller: str | None,
        params: dict[str, float],
    ) -> tuple[bool, float, dict[str, Any]]:
        try:
            cfg, _, _, controller, meta = _build_runtime_controller(
                target=target,
                base_controller=base_controller,
                params=params,
            )
        except (ValueError, RuntimeError) as exc:
            return False, 1e7, {"eligible": False, "failed_reasons": [str(exc)], "cost": 1e7}

        bundle: dict[str, dict[str, Any]] = {}
        early_stop = False
        for seed_idx, seed in enumerate(self.seeds):
            if early_stop:
                break
            domain_extra = domain_params_for_seed(seed) if (len(self.seeds) > 1 and seed_idx > 0) else {}
            domain_extra.pop("DOMAIN_ENCODER_PPR", None)
            for scen_name, (steps, weight, scen_env) in self.scenarios.items():
                run_key = f"seed_{seed}_{scen_name}"
                merged_env = dict(domain_extra)
                merged_env.update(scen_env)
                bundle[run_key] = self._run_scenario(
                    cfg=cfg,
                    controller=controller,
                    seed=seed,
                    scen_name=scen_name,
                    steps=steps,
                    weight=weight,
                    scen_env=merged_env,
                )
                if (
                    "failure" in bundle[run_key]
                    or bundle[run_key].get("box_dropped", False)
                    or bundle[run_key].get("peak_pitch_deg", 0.0)
                    > (20.0 if scen_name == "push_4n" else 15.0)
                ) and trial_number > 0:
                    early_stop = True
                    break

        eligible, total_cost, summary = score_run_bundle(
            bundle,
            total_expected=len(self.seeds) * len(self.scenarios),
            scoring_profile=scoring_profile_for_target(target),
        )
        summary["controller_meta"] = meta
        return eligible, total_cost, summary


def _suggest_trial_params(
    trial: optuna.Trial, space: dict[str, tuple[float, float]]
) -> dict[str, float]:
    params: dict[str, float] = {}
    for name, (low, high) in space.items():
        use_log = name in LOG_SCALE_PARAMS and low > 0.0
        params[name] = float(trial.suggest_float(name, low, high, log=use_log))
    return params


def _record_from_frozen_trial(trial: optuna.trial.FrozenTrial) -> dict[str, Any]:
    """Tamamlanmis SQLite denemesini rapor/trials.json uyumlu sozluge donusturur."""
    raw_summary = trial.user_attrs.get("summary_json")
    summary: dict[str, Any] = {}
    if isinstance(raw_summary, str) and raw_summary:
        try:
            summary = json.loads(raw_summary)
        except json.JSONDecodeError:
            summary = {}
    cost = float(trial.value) if trial.value is not None else 1e7
    eligible = bool(trial.user_attrs.get("eligible", summary.get("eligible", False)))
    return {
        "trial_number": int(trial.number),
        "params": {k: float(v) for k, v in trial.params.items()},
        "eligible": eligible,
        "cost": cost,
        "summary": summary,
    }


def _is_within_space(
    params: dict[str, float],
    space: dict[str, tuple[float, float]],
    tol: float = 1e-9,
) -> bool:
    for key, (low, high) in space.items():
        if key not in params:
            return False
        val = float(params[key])
        if not math.isfinite(val) or val < low - tol or val > high + tol:
            return False
    return True


def _clamp_to_space(
    params: dict[str, float],
    space: dict[str, tuple[float, float]],
) -> dict[str, float]:
    return {
        key: max(float(low), min(float(high), float(params[key])))
        for key, (low, high) in space.items()
        if key in params
    }


def _params_near_equal(
    a: dict[str, float],
    b: dict[str, float],
    keys: tuple[str, ...] | list[str] | Any,
    rel_tol: float = 1e-3,
) -> bool:
    for k in keys:
        va = float(a.get(k, 0.0))
        vb = float(b.get(k, 0.0))
        if abs(va - vb) > rel_tol * max(abs(va), abs(vb), 1e-12):
            return False
    return True


def extract_top_candidates(
    trial_records: list[dict[str, Any]],
    search_space: dict[str, tuple[float, float]],
    top_k: int = 5,
) -> list[dict[str, Any]]:
    """Uygun (eligible) denemeler arasindan benzersiz en iyi top-K adayini secer."""
    eligible_recs = [
        r
        for r in trial_records
        if r.get("eligible") and math.isfinite(float(r.get("cost", math.inf)))
    ]
    eligible_recs.sort(key=lambda r: float(r["cost"]))

    keys = list(search_space.keys())
    selected: list[dict[str, Any]] = []
    selected_params: list[dict[str, float]] = []
    for rec in eligible_recs:
        params = {k: float(rec["params"][k]) for k in keys if k in rec.get("params", {})}
        if len(params) != len(keys):
            continue
        if selected_params and not is_distinct_candidate(
            params,
            selected_params,
            search_space,
            log_scale_keys=LOG_SCALE_PARAMS,
            min_norm_dist=0.02,
        ):
            continue
        selected_params.append(params)
        selected.append(
            {
                "rank": len(selected) + 1,
                "trial_number": int(rec["trial_number"]),
                "cost": float(rec["cost"]),
                "params": params,
            }
        )
        if len(selected) >= max(1, int(top_k)):
            break
    return selected


def load_seed_candidates(
    seed_from: Path,
    search_space: dict[str, tuple[float, float]],
    top_k: int = 4,
    study_key: str = "pid",
) -> list[dict[str, float]]:
    """Asama-1 ciktisindan (dizin, *_python_presweep.json, top_candidates.json veya best_params.json) tohumlari yukler."""
    target_path = Path(seed_from)
    if not target_path.exists():
        raise FileNotFoundError(f"Seed path not found: {target_path}")
    loaded, resolved = load_presweep_candidates(
        study_key,
        search_space=search_space,
        max_candidates=top_k,
        presweep_path=target_path,
        log_scale_keys=LOG_SCALE_PARAMS,
    )
    if target_path.is_dir() and resolved is None:
        raise FileNotFoundError(
            f"Neither *_python_presweep.json, top_candidates.json nor best_params.json found in {seed_from}"
        )
    return loaded


def build_local_refine_space(
    global_space: dict[str, tuple[float, float]],
    center_params: dict[str, float],
    radius: float = 0.35,
) -> dict[str, tuple[float, float]]:
    """Secili merkez parametreleri etrafinda sinirli yerel ince ayar arama kutusu olusturur."""
    r = max(0.05, min(1.0, float(radius)))
    refined: dict[str, tuple[float, float]] = {}
    for name, (low, high) in global_space.items():
        center = max(float(low), min(float(high), float(center_params.get(name, 0.5 * (low + high)))))
        if name in LOG_SCALE_PARAMS and low > 0.0 and center > 0.0:
            factor = 10.0 ** r
            new_low = max(float(low), center / factor)
            new_high = min(float(high), center * factor)
        else:
            half_span = max(r * abs(center), 0.15 * r * (float(high) - float(low)))
            new_low = max(float(low), center - half_span)
            new_high = min(float(high), center + half_span)
        if new_high <= new_low:
            new_low, new_high = float(low), float(high)
        refined[name] = (float(new_low), float(new_high))
    return refined


def merge_enqueued_trials(
    primary_seeds: list[dict[str, float]],
    extra_seeds: list[dict[str, float]],
    search_space: dict[str, tuple[float, float]],
) -> list[dict[str, float]]:
    """Taban ve Asama-1 tohum adaylarini tekillestirip arama uzayi icinde birlestirir."""
    keys = list(search_space.keys())
    merged: list[dict[str, float]] = []
    for seed in primary_seeds:
        if _is_within_space(seed, search_space):
            clamped = _clamp_to_space(seed, search_space)
            if not merged or is_distinct_candidate(
                clamped, merged, search_space, log_scale_keys=LOG_SCALE_PARAMS, min_norm_dist=0.015
            ):
                merged.append(clamped)
    for seed in extra_seeds:
        if set(keys).issubset(seed.keys()):
            clamped = _clamp_to_space(seed, search_space)
            if not merged or is_distinct_candidate(
                clamped, merged, search_space, log_scale_keys=LOG_SCALE_PARAMS, min_norm_dist=0.015
            ):
                merged.append(clamped)
    if not merged and primary_seeds:
        merged.append(_clamp_to_space(primary_seeds[0], search_space))
    return merged


def _write_study_reports(
    *,
    target: str,
    resolved_base: str,
    out_dir: Path,
    trials_requested: int,
    seeds: tuple[int, ...],
    fast: bool,
    include_trim: bool,
    include_homing: bool,
    elapsed_s: float,
    trial_records: list[dict[str, Any]],
    backend: str = "webots",
    search_space: dict[str, tuple[float, float]] | None = None,
    seed_from: Path | None = None,
    local_refine: bool = False,
    presweep_json: Path | None = None,
    webots_results_json: Path | None = None,
) -> dict[str, Any]:
    """Deneme listesini JSON raporlara, schema 2.0 ciktiya ve best_materialized klasorune yazar."""
    baseline = baseline_trial_params(target, include_trim=include_trim)
    space = search_space or get_search_space(target, include_trim=include_trim)
    baseline_record = next((r for r in trial_records if r["trial_number"] == 0), None)
    best_eligible: dict[str, Any] | None = None
    for rec in trial_records:
        if rec["eligible"] and (best_eligible is None or rec["cost"] < best_eligible["cost"]):
            best_eligible = rec

    best_dir = out_dir / "best_materialized"
    selected = best_eligible or baseline_record
    selected_meta: dict[str, object] = {}
    if selected is not None:
        try:
            _, selected_meta = materialize_controller_files(
                target=target,
                base_controller=resolved_base,
                params=selected["params"],
                run_dir=best_dir,
            )
        except ValueError:
            selected_meta = {}

    baseline_cost = float(baseline_record["cost"]) if baseline_record else math.nan
    best_cost = float(best_eligible["cost"]) if best_eligible else math.nan
    improvement_pct = (
        float((baseline_cost - best_cost) / baseline_cost * 100.0)
        if best_eligible and baseline_record and baseline_cost > 0 and math.isfinite(baseline_cost)
        else 0.0
    )
    eligible_count = sum(1 for rec in trial_records if rec["eligible"])
    top_candidates = extract_top_candidates(trial_records, space, top_k=5)

    best_payload = {
        "target": target,
        "base_controller": resolved_base,
        "backend": backend,
        "found_eligible": best_eligible is not None,
        "trial_number": best_eligible["trial_number"] if best_eligible else None,
        "cost": best_cost if best_eligible else None,
        "baseline_cost": baseline_cost if baseline_record else None,
        "improvement_pct": improvement_pct,
        "params": best_eligible["params"] if best_eligible else baseline,
        "materialized": selected_meta,
    }

    top_payload = {
        "target": target,
        "base_controller": resolved_base,
        "backend": backend,
        "candidates": top_candidates,
    }

    report_payload: dict[str, Any] = {
        "target": target,
        "base_controller": resolved_base,
        "backend": backend,
        "seed_from": str(seed_from) if seed_from is not None else None,
        "local_refine": bool(local_refine),
        "search_space": {k: [float(lo), float(hi)] for k, (lo, hi) in space.items()},
        "trials_requested": int(trials_requested),
        "trials_completed": len(trial_records),
        "eligible_trials": eligible_count,
        "feasibility_rate": float(eligible_count / max(1, len(trial_records))),
        "seeds": list(seeds),
        "fast": bool(fast),
        "include_trim": bool(include_trim),
        "include_homing": bool(include_homing),
        "elapsed_seconds": float(elapsed_s),
        "baseline": baseline_record,
        "best_eligible": best_eligible,
        "top_candidates_count": len(top_candidates),
        "improvement_pct": improvement_pct,
        "source_files_modified": False,
    }

    atomic_write_json(out_dir / "trials.json", trial_records)
    atomic_write_json(out_dir / "best_params.json", best_payload)
    atomic_write_json(out_dir / "top_candidates.json", top_payload)

    if backend == "python":
        presweep_out = (
            Path(presweep_json).resolve()
            if presweep_json is not None
            else (out_dir / f"{target}_python_presweep.json")
        )
        saved_presweep = save_presweep_result(
            target,
            search_space=space,
            n_trials=len(trial_records),
            best_trial_number=best_eligible["trial_number"] if best_eligible else None,
            baseline_cost=baseline_cost if baseline_record else None,
            best_cost=best_cost if best_eligible else None,
            baseline_params=baseline_record["params"] if baseline_record else baseline,
            best_params=best_eligible["params"] if best_eligible else baseline,
            top_k_params=[c["params"] for c in top_candidates],
            log_scale_keys=LOG_SCALE_PARAMS,
            out_path=presweep_out,
        )
        report_payload["presweep_json"] = str(saved_presweep)
    elif backend == "webots" or webots_results_json is not None:
        webots_out = (
            Path(webots_results_json).resolve()
            if webots_results_json is not None
            else (out_dir / f"{target}_webots_optuna_results.json")
        )
        saved_webots = save_webots_result(
            target,
            report_payload=report_payload,
            search_space=space,
            out_path=webots_out,
        )
        report_payload["webots_results_json"] = str(saved_webots)

    atomic_write_json(out_dir / "report.json", report_payload)
    return report_payload


def _write_live_checkpoint(study: optuna.Study, ckpt_path: Path) -> None:
    """Paralel isci ilerleme izleyicisi ve erken okuma icin atomik kontrol noktasi yazar."""
    completed = [t for t in study.trials if t.state == optuna.trial.TrialState.COMPLETE]
    eligible_vals = [
        float(t.value)
        for t in completed
        if t.value is not None and bool(t.user_attrs.get("eligible", False))
    ]
    best_cost = min(eligible_vals) if eligible_vals else (
        float(study.best_value) if completed and study.best_value is not None else None
    )
    atomic_write_json(
        ckpt_path,
        {
            "n_complete": len(completed),
            "best_cost": best_cost,
        },
    )


def run_optimization(
    target: str,
    out_dir: Path,
    trials: int = 0,
    base_controller: str | None = None,
    seeds: tuple[int, ...] = (42,),
    include_trim: bool = False,
    include_homing: bool = False,
    fast: bool = False,
    optuna_seed: int = 731,
    workers: int = 1,
    port: int = 1420,
    fresh: bool = False,
    worker: bool = False,
    worker_trials: int | None = None,
    backend: str = "webots",
    seed_from: Path | None = None,
    seed_top_k: int = 4,
    local_refine: bool = False,
    refine_radius: float = 0.35,
    presweep_json: Path | None = None,
    webots_results_json: Path | None = None,
    evaluator: Callable[[int, str, str | None, dict[str, float]], tuple[bool, float, dict[str, Any]]]
    | None = None,
) -> dict[str, Any]:
    """Birlesik Optuna TPE aramasini (hizli Python ikizi veya paralel `<extern>` Webots) yurutur."""
    if backend not in ("webots", "python"):
        raise ValueError(f"Unsupported optimization backend: {backend!r}")

    resolved_base = resolve_base_controller(target, base_controller)
    out_dir = out_dir.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    global_space = get_search_space(
        target,
        include_trim=include_trim,
    )
    warm_start_source: Path | None = seed_from
    if warm_start_source is None and backend == "webots" and presweep_json is not None:
        if Path(presweep_json).exists():
            warm_start_source = Path(presweep_json)
    loaded_seeds: list[dict[str, float]] = (
        load_seed_candidates(warm_start_source, global_space, top_k=seed_top_k, study_key=target)
        if warm_start_source is not None
        else []
    )
    baseline = baseline_trial_params(target, include_trim=include_trim)
    if local_refine:
        center = loaded_seeds[0] if loaded_seeds else baseline
        search_space = build_local_refine_space(global_space, center, radius=refine_radius)
    else:
        search_space = global_space

    n_dim = len(search_space)
    if int(trials) <= 0:
        n_trials = (
            max(recommended_total_trials(n_dim), 30 * n_dim)
            if backend == "python"
            else recommended_total_trials(n_dim)
        )
    else:
        n_trials = int(trials)
    n_startup = recommended_startup_trials(n_dim, n_trials)

    primary_seeds = [baseline]
    if backend == "webots" and evaluator is None and warm_start_source is None:
        enqueued_trials, _ = build_webots_enqueued_trials(
            target,
            primary_seeds[0],
            search_space=search_space,
            extra_anchors=primary_seeds[1:],
            max_presweep=seed_top_k,
            presweep_path=None,
            log_scale_keys=LOG_SCALE_PARAMS,
        )
    else:
        enqueued_trials = merge_enqueued_trials(primary_seeds, loaded_seeds, search_space)

    optuna.logging.set_verbosity(optuna.logging.WARNING)
    t_start = time.perf_counter()

    # 1. Enjekte edilmis ozel evaluator veya hizli Python ikizi yolu (--backend python)
    active_evaluator = evaluator
    effective_backend = "custom" if evaluator is not None else backend
    if active_evaluator is None and backend == "python":
        from python_plant_sim import FastPythonPlantEvaluator

        active_evaluator = FastPythonPlantEvaluator(
            target=target,
            seeds=seeds,
            fast=fast,
            include_homing=include_homing,
        )

    if active_evaluator is not None:
        sampler = optuna.samplers.TPESampler(
            seed=optuna_seed,
            n_startup_trials=n_startup,
            multivariate=True,
        )
        study = optuna.create_study(direction="minimize", sampler=sampler)
        for seed_trial in enqueued_trials:
            study.enqueue_trial(seed_trial)
        ckpt_path = out_dir / "checkpoint.json"
        trial_records: list[dict[str, Any]] = []
        for _ in range(n_trials):
            stop_file = out_dir / "STOP"
            if stop_file.exists():
                print(f"[OPTUNA] STOP file detected ({stop_file}); halting cleanly.")
                break
            trial = study.ask()
            params = _suggest_trial_params(trial, search_space)
            eligible, cost, summary = active_evaluator(trial.number, target, resolved_base, params)
            trial.set_user_attr("eligible", bool(eligible))
            study.tell(trial, cost)
            _write_live_checkpoint(study, ckpt_path)
            trial_records.append(
                {
                    "trial_number": trial.number,
                    "params": params,
                    "eligible": bool(eligible),
                    "cost": float(cost),
                    "summary": summary,
                }
            )
            if backend == "python" and evaluator is None:
                status = "OK" if eligible else "FAIL"
                if trial.number == 0 or (trial.number + 1) % 20 == 0 or trial.number + 1 == n_trials:
                    print(
                        f"[PY | Trial {trial.number:03d}/{n_trials - 1:03d}] "
                        f"target={target} ({resolved_base}) status={status} cost={cost:.4f}",
                        flush=True,
                    )
        return _write_study_reports(
            target=target,
            resolved_base=resolved_base,
            out_dir=out_dir,
            trials_requested=n_trials,
            seeds=seeds,
            fast=fast,
            include_trim=include_trim,
            include_homing=include_homing,
            elapsed_s=time.perf_counter() - t_start,
            trial_records=trial_records,
            backend=effective_backend,
            search_space=search_space,
            seed_from=warm_start_source,
            local_refine=local_refine,
            presweep_json=presweep_json,
            webots_results_json=webots_results_json,
        )

    db_path = out_dir / "study.db"
    lock_path = out_dir / "study.lock"
    ckpt_path = out_dir / "checkpoint.json"
    study_name = f"{target}_{resolved_base}"

    # 2. Paralel isci alt surec modu (--worker)
    if worker:
        k_trials = int(worker_trials if worker_trials is not None else n_trials)
        sampler = optuna.samplers.TPESampler(
            seed=optuna_seed + int(port),
            n_startup_trials=n_startup,
            multivariate=True,
        )
        storage = make_rdb_storage(db_path)
        study = optuna.load_study(study_name=study_name, storage=storage, sampler=sampler)
        with PersistentWebotsRobotSession(
            seeds=seeds,
            fast=fast,
            include_homing=include_homing,
            port=port,
            target=target,
        ) as session:
            def _eval_worker(trial_num: int, params: dict[str, float]) -> tuple[float, dict[str, Any]]:
                eligible, cost, summary = session(trial_num, target, resolved_base, params)
                status = "OK" if eligible else "FAIL"
                print(
                    f"[Port {port} | Trial {trial_num:03d}] "
                    f"target={target} ({resolved_base}) status={status} cost={cost:.4f}",
                    flush=True,
                )
                return float(cost), {
                    "eligible": bool(eligible),
                    "summary_json": json.dumps(summary, ensure_ascii=False),
                }

            run_locked_ask_tell_optimize(
                study=study,
                lock_path=lock_path,
                n_trials=k_trials,
                suggest_fn=lambda tr: _suggest_trial_params(tr, search_space),
                eval_fn=_eval_worker,
                after_tell_fn=lambda st: _write_live_checkpoint(st, ckpt_path),
                stop_dir=out_dir,
            )
        return {"worker_port": int(port), "worker_trials": k_trials}

    # 3. Koordinator modu (WAL SQLite + 1..N kalici `<extern>` Webots iscisi)
    study, _ = init_wal_study(
        db_path=db_path,
        study_name=study_name,
        enqueued_trials=enqueued_trials,
        fresh=fresh,
        ckpt_path=ckpt_path,
    )

    if int(workers) > 1:
        ports = [int(port) + i for i in range(int(workers))]
        common_args = [
            "--target",
            target,
            "--trials",
            str(n_trials),
            "--seeds",
            *[str(s) for s in seeds],
            "--optuna-seed",
            str(optuna_seed),
            "--out-dir",
            str(out_dir),
        ]
        if base_controller is not None:
            common_args.extend(["--base-controller", base_controller])
        if include_trim:
            common_args.append("--include-trim")
        if include_homing:
            common_args.append("--include-homing")
        if fast:
            common_args.append("--fast")
        if seed_from is not None:
            common_args.extend(["--seed-from", str(seed_from), "--seed-top-k", str(seed_top_k)])
        if presweep_json is not None:
            common_args.extend(["--presweep-json", str(presweep_json)])
        if webots_results_json is not None:
            common_args.extend(["--webots-results-json", str(webots_results_json)])
        if local_refine:
            common_args.extend(["--local-refine", "--refine-radius", str(refine_radius)])

        run_parallel_worker_pool(
            python_exe=sys.executable,
            worker_script=Path(__file__).resolve(),
            common_args=common_args,
            ports=ports,
            total_trials=n_trials,
            db_path=db_path,
            study_name=study_name,
            ckpt_path=ckpt_path,
            progress_label=f"{target.upper()}:{resolved_base.upper()}",
        )
    else:
        existing_done = sum(
            1 for t in study.trials if t.state == optuna.trial.TrialState.COMPLETE
        )
        remaining = max(0, n_trials - existing_done)
        if remaining > 0:
            sampler = optuna.samplers.TPESampler(
                seed=optuna_seed,
                n_startup_trials=n_startup,
                multivariate=True,
            )
            study.sampler = sampler
            with PersistentWebotsRobotSession(
                seeds=seeds,
                fast=fast,
                include_homing=include_homing,
                port=port,
                target=target,
            ) as session:
                for _ in range(remaining):
                    stop_file = out_dir / "STOP"
                    if stop_file.exists():
                        print(f"[OPTUNA] STOP file detected ({stop_file}); halting cleanly.")
                        break
                    trial = study.ask()
                    params = _suggest_trial_params(trial, search_space)
                    eligible, cost, summary = session(
                        trial.number, target, resolved_base, params
                    )
                    trial.set_user_attr("eligible", bool(eligible))
                    trial.set_user_attr("summary_json", json.dumps(summary, ensure_ascii=False))
                    study.tell(trial, cost)
                    _write_live_checkpoint(study, ckpt_path)
                    status = "OK" if eligible else "FAIL"
                    print(
                        f"[Trial {trial.number:03d}/{n_trials - 1:03d}] "
                        f"target={target} ({resolved_base}) status={status} cost={cost:.4f}",
                        flush=True,
                    )

    study = optuna.load_study(study_name=study_name, storage=make_rdb_storage(db_path))
    completed_trials = sorted(
        (t for t in study.trials if t.state == optuna.trial.TrialState.COMPLETE),
        key=lambda t: t.number,
    )
    trial_records = [_record_from_frozen_trial(t) for t in completed_trials]
    return _write_study_reports(
        target=target,
        resolved_base=resolved_base,
        out_dir=out_dir,
        trials_requested=n_trials,
        seeds=seeds,
        fast=fast,
        include_trim=include_trim,
        include_homing=include_homing,
        elapsed_s=time.perf_counter() - t_start,
        trial_records=trial_records,
        backend="webots",
        search_space=search_space,
        seed_from=warm_start_source,
        local_refine=local_refine,
        presweep_json=presweep_json,
        webots_results_json=webots_results_json,
    )


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Unified Optuna TPE optimization suite for PID, Auto-LQI (DARE), DOB, "
            "Sensor Fusion, Turning, and IR Homing."
        )
    )
    parser.add_argument(
        "--target",
        choices=TARGETS,
        required=True,
        help="Optimization target: pid, lqi, dob, lqi_dob, pid_dob, fusion, turning, or homing.",
    )
    parser.add_argument(
        "--backend",
        choices=("webots", "python"),
        default="webots",
        help="Simulation backend: webots (physics twin) or python (fast Stage-1 nonlinear twin).",
    )
    parser.add_argument(
        "--base-controller",
        choices=("pid", "lqi"),
        default=None,
        help="Base controller when optimizing dob/fusion/turning/homing.",
    )
    parser.add_argument(
        "--trials",
        type=int,
        default=0,
        help="Total Optuna trials (0 = auto scaled to dimension).",
    )
    parser.add_argument(
        "--seeds",
        type=int,
        nargs="+",
        default=[42],
        help="Simulation random seeds (default: 42).",
    )
    parser.add_argument(
        "--include-trim",
        action="store_true",
        help="Also tune PID KI_VEL_TRIM via PID_TRIM_GAIN (for pid / pid_dob).",
    )
    parser.add_argument(
        "--include-homing",
        action="store_true",
        help="Include the 38 kHz IR homing docking scenario in each evaluation.",
    )
    parser.add_argument(
        "--fast",
        action="store_true",
        help="Run shorter stress scenarios for quick iteration.",
    )
    parser.add_argument(
        "--optuna-seed",
        type=int,
        default=731,
        help="Optuna TPESampler seed (default: 731).",
    )
    parser.add_argument(
        "--workers",
        type=int,
        default=1,
        help="Number of persistent parallel Webots <extern> workers (default: 1).",
    )
    parser.add_argument(
        "--port",
        type=int,
        default=1420,
        help="Base Webots --port for <extern> workers (default: 1420).",
    )
    parser.add_argument(
        "--fresh",
        action="store_true",
        help="Reset any existing SQLite study in --out-dir and start fresh.",
    )
    parser.add_argument(
        "--seed-from",
        type=Path,
        default=None,
        help="Path to Stage-1 output dir or top_candidates.json/best_params.json to seed Stage-2.",
    )
    parser.add_argument(
        "--seed-top-k",
        type=int,
        default=4,
        help="Number of Stage-1 top candidates to enqueue after baseline (default: 4).",
    )
    parser.add_argument(
        "--local-refine",
        action="store_true",
        help="Narrow search space locally around the Stage-1 #1 candidate (or baseline).",
    )
    parser.add_argument(
        "--refine-radius",
        type=float,
        default=0.35,
        help="Relative half-width (linear fraction or log10 decades) for --local-refine (default: 0.35).",
    )
    parser.add_argument(
        "--presweep-json",
        type=Path,
        default=None,
        help="Path to write (python backend) or read (webots backend) schema-2.0 presweep JSON.",
    )
    parser.add_argument(
        "--webots-results-json",
        type=Path,
        default=None,
        help="Path to write schema-2.0 Webots summary JSON.",
    )
    parser.add_argument(
        "--worker",
        action="store_true",
        help=argparse.SUPPRESS,
    )
    parser.add_argument(
        "--worker-trials",
        type=int,
        default=None,
        help=argparse.SUPPRESS,
    )
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=None,
        help="Output directory (defaults to logs/optuna/<target>_<timestamp>).",
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    out_dir = (args.out_dir or (ROOT / "logs" / "optuna" / f"{args.target}_{stamp}")).resolve()
    report = run_optimization(
        target=args.target,
        out_dir=out_dir,
        trials=args.trials,
        base_controller=args.base_controller,
        seeds=tuple(args.seeds),
        include_trim=args.include_trim,
        include_homing=args.include_homing,
        fast=args.fast,
        optuna_seed=args.optuna_seed,
        workers=args.workers,
        port=args.port,
        fresh=args.fresh,
        worker=args.worker,
        worker_trials=args.worker_trials,
        backend=args.backend,
        seed_from=args.seed_from,
        seed_top_k=args.seed_top_k,
        local_refine=args.local_refine,
        refine_radius=args.refine_radius,
        presweep_json=args.presweep_json,
        webots_results_json=args.webots_results_json,
    )
    if args.worker:
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(0)
    print(
        f"[DONE] target={report['target']} backend={report['backend']} "
        f"eligible={report['eligible_trials']}/{report['trials_completed']} "
        f"improvement={report['improvement_pct']:.2f}% -> {out_dir}"
    )
    if "controller" in sys.modules:
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(0)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
