"""
================================================================================
MODUL: ORTAM DEGISKENI GECERSIZ KILMA YUKLEYICISI (ENV OVERRIDES)
================================================================================
Optuna ve Webots alt surecleri icin `*_PARAMS_FILE` ve `PID_TRIM_GAIN` ortam
degiskenlerini tek merkezden okur ve dogrular. Cekirdek kontrol/fuzyon siniflari
(`PIDController`, `LQIController`, `DisturbanceObserver`, `SensorFusion`,
`IRHomingController`) bu sayede `__init__` icinde gizli `os.environ` yan
etkisinden arindirilmis olarak saf `RobotConfig` ile calisir; ortam degiskeni
yuklemesi yalnizca acik `.from_env()` / `load_config_from_env()` sinirinda yapilir.
================================================================================
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import replace as dc_replace
import json
import math
import os
from pathlib import Path

from .config import CONFIG, RobotConfig


def _validate_positive_finite(value: object, label: str) -> float:
    if (
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not math.isfinite(value)
        or float(value) <= 0.0
    ):
        raise ValueError(label)
    return float(value)


def load_pid_env_overrides(
    cfg: RobotConfig = CONFIG, env: Mapping[str, str] | None = None
) -> RobotConfig:
    """`PID_PARAMS_FILE` ve `PID_TRIM_GAIN` ortam degiskenlerini `cfg.control` uzerine uygular."""
    src = os.environ if env is None else env
    ctrl_updates: dict[str, float] = {}

    parameter_file = src.get("PID_PARAMS_FILE")
    if parameter_file:
        values = json.loads(Path(parameter_file).read_text(encoding="utf-8"))
        key_map = {
            "KP_VOLT": "kp_volt",
            "KD_VOLT": "kd_volt",
            "KV_VEL": "kv_vel",
            "KP_POS": "kp_pos",
            "KP_VEL_DRIVE": "kp_vel_drive",
        }
        if not isinstance(values, dict) or set(values) != set(key_map):
            raise ValueError("Parameter file must contain exactly the five voltage gains")
        for key, value in values.items():
            ctrl_updates[key_map[key]] = _validate_positive_finite(value, f"Invalid gain: {key}")

    trim_gain_env = src.get("PID_TRIM_GAIN")
    if trim_gain_env is not None and trim_gain_env.strip() != "":
        try:
            trim_gain = float(trim_gain_env)
        except ValueError as exc:
            raise ValueError(f"Invalid PID_TRIM_GAIN: {trim_gain_env!r}") from exc
        if not math.isfinite(trim_gain) or trim_gain < 0.0:
            raise ValueError(f"Invalid PID_TRIM_GAIN: {trim_gain_env!r}")
        ctrl_updates["ki_vel_trim"] = trim_gain

    if not ctrl_updates:
        return cfg
    return dc_replace(cfg, control=dc_replace(cfg.control, **ctrl_updates))


def load_lqi_env_overrides(
    cfg: RobotConfig = CONFIG, env: Mapping[str, str] | None = None
) -> RobotConfig:
    """`LQI_GAINS_FILE` ortam degiskenini `cfg.control` uzerine uygular."""
    src = os.environ if env is None else env
    gains_file = src.get("LQI_GAINS_FILE")
    if not gains_file:
        return cfg

    raw = json.loads(Path(gains_file).read_text(encoding="utf-8"))
    key_map = {
        "k_x": "lqi_k_x",
        "k_v": "lqi_k_v",
        "k_theta": "lqi_k_theta",
        "k_theta_dot": "lqi_k_theta_dot",
        "k_i": "lqi_k_i",
    }
    if not isinstance(raw, dict):
        raise ValueError("LQI gains file must contain a JSON object")
    ctrl_updates: dict[str, float] = {}
    for key, cfg_field in key_map.items():
        if key not in raw:
            raise ValueError(f"LQI gains file missing key: {key}")
        val = raw[key]
        ctrl_updates[cfg_field] = _validate_positive_finite(val, f"Invalid LQI gain {key}: {val}")
    return dc_replace(cfg, control=dc_replace(cfg.control, **ctrl_updates))


def load_dob_env_overrides(
    cfg: RobotConfig = CONFIG, env: Mapping[str, str] | None = None
) -> RobotConfig:
    """`DOB_PARAMS_FILE` ortam degiskenini `cfg.control` uzerine uygular."""
    src = os.environ if env is None else env
    dob_params_file = src.get("DOB_PARAMS_FILE")
    if not dob_params_file:
        return cfg

    values = json.loads(Path(dob_params_file).read_text(encoding="utf-8"))
    key_map = {
        "omega": "dob_omega",
        "q_omega": "dob_q_omega",
        "max_slew_rad_s": "dob_max_slew_rad_s",
        "max_angle_rad": "dob_max_angle_rad",
    }
    if not isinstance(values, dict) or not values:
        raise ValueError("DOB_PARAMS_FILE must contain a non-empty JSON object")
    unknown = set(values) - set(key_map)
    if unknown:
        raise ValueError(f"Unknown DOB parameter keys: {sorted(unknown)}")
    ctrl_updates: dict[str, float] = {}
    for key, value in values.items():
        ctrl_updates[key_map[key]] = _validate_positive_finite(
            value, f"Invalid DOB parameter {key}: {value!r}"
        )
    return dc_replace(cfg, control=dc_replace(cfg.control, **ctrl_updates))


def load_turn_env_overrides(
    cfg: RobotConfig = CONFIG, env: Mapping[str, str] | None = None
) -> RobotConfig:
    """`TURN_PARAMS_FILE` ortam degiskenini `cfg.control` uzerine uygular."""
    src = os.environ if env is None else env
    turn_params_file = src.get("TURN_PARAMS_FILE")
    if not turn_params_file:
        return cfg

    values = json.loads(Path(turn_params_file).read_text(encoding="utf-8"))
    allowed = {
        "kp_turn",
        "ki_turn",
        "kp_yaw_hold",
        "turn_friction_tanh_gain",
        "turn_damping_ke_ratio",
    }
    if not isinstance(values, dict) or not values:
        raise ValueError("TURN_PARAMS_FILE must contain a non-empty JSON object")
    unknown = set(values) - allowed
    if unknown:
        raise ValueError(f"Unknown turning parameter keys: {sorted(unknown)}")
    ctrl_updates: dict[str, float] = {}
    for key, value in values.items():
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(f"Invalid turning parameter {key}: {value!r}")
        val_f = float(value)
        if key == "turn_damping_ke_ratio":
            if val_f < 0.0:
                raise ValueError(f"Invalid turning parameter {key}: {value!r}")
        elif val_f <= 0.0:
            raise ValueError(f"Invalid turning parameter {key}: {value!r}")
        ctrl_updates[key] = val_f
    return dc_replace(cfg, control=dc_replace(cfg.control, **ctrl_updates))


def load_fusion_env_overrides(
    cfg: RobotConfig = CONFIG, env: Mapping[str, str] | None = None
) -> RobotConfig:
    """`FUSION_PARAMS_FILE` ortam degiskenini `cfg.fusion` uzerine uygular."""
    src = os.environ if env is None else env
    fusion_params_file = src.get("FUSION_PARAMS_FILE")
    if not fusion_params_file:
        return cfg

    values = json.loads(Path(fusion_params_file).read_text(encoding="utf-8"))
    allowed = {"kf_q_angle", "kf_q_bias", "kf_r_accel", "rate_ema_alpha"}
    if not isinstance(values, dict) or not values:
        raise ValueError("FUSION_PARAMS_FILE must contain a non-empty JSON object")
    unknown = set(values) - allowed
    if unknown:
        raise ValueError(f"Unknown fusion parameter keys: {sorted(unknown)}")
    fusion_updates: dict[str, float] = {}
    for key, value in values.items():
        val_f = _validate_positive_finite(value, f"Invalid fusion parameter {key}: {value!r}")
        if key == "rate_ema_alpha" and val_f > 1.0:
            raise ValueError(f"Invalid fusion parameter {key}: {value!r}")
        fusion_updates[key] = val_f
    return dc_replace(cfg, fusion=dc_replace(cfg.fusion, **fusion_updates))


def load_homing_env_overrides(
    cfg: RobotConfig = CONFIG, env: Mapping[str, str] | None = None
) -> RobotConfig:
    """`HOMING_PARAMS_FILE` ortam degiskenini `cfg.homing` uzerine uygular."""
    src = os.environ if env is None else env
    homing_params_file = src.get("HOMING_PARAMS_FILE")
    if not homing_params_file:
        return cfg

    values = json.loads(Path(homing_params_file).read_text(encoding="utf-8"))
    allowed = {
        "kp_ir_turn",
        "kp_bearing_turn",
        "cruise_speed_mps",
        "creep_speed_mps",
        "max_homing_turn_rate",
        "dock_align_tolerance_rad",
    }
    if not isinstance(values, dict) or not values:
        raise ValueError("HOMING_PARAMS_FILE must contain a non-empty JSON object")
    unknown = set(values) - allowed
    if unknown:
        raise ValueError(f"Unknown homing parameter keys: {sorted(unknown)}")
    homing_updates: dict[str, float] = {}
    for key, value in values.items():
        homing_updates[key] = _validate_positive_finite(
            value, f"Invalid homing parameter {key}: {value!r}"
        )
    return dc_replace(cfg, homing=dc_replace(cfg.homing, **homing_updates))


def load_config_from_env(
    cfg: RobotConfig = CONFIG, env: Mapping[str, str] | None = None
) -> RobotConfig:
    """Tum alt sistem `*_PARAMS_FILE` ve `PID_TRIM_GAIN` ortam gecersiz kilmalarini uygular."""
    src = os.environ if env is None else env
    updated = load_pid_env_overrides(cfg, src)
    updated = load_lqi_env_overrides(updated, src)
    updated = load_dob_env_overrides(updated, src)
    updated = load_turn_env_overrides(updated, src)
    updated = load_fusion_env_overrides(updated, src)
    updated = load_homing_env_overrides(updated, src)
    return updated
