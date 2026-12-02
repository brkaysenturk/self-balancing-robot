"""Degerlendiriciler arasinda paylasilan kontrolcu, LQI sentezi ve motor olusturucular."""

from __future__ import annotations

from dataclasses import replace as dc_replace
import json
import math
from pathlib import Path
from typing import Any

import numpy as np

from analysis.controllers.lqi.design_lqi import (
    PlantParameters,
    build_continuous_model,
    design_lqi,
    discretize_zoh,
)
from analysis.controllers.optuna_suite.scenarios import (
    FUSION_KEYS,
    HOMING_KEYS,
    PID_KEYS,
    TURNING_KEYS,
    resolve_base_controller,
)
import self_balancing_robot.config as _robot_cfg_mod
from self_balancing_robot import (
    DCMotorModel,
    LQIGains,
    LQIController,
    PIDController,
    RobotConfig,
)

_SIM_KEY_MAP: dict[str, int] = {
    "W": ord("W"),
    "UP": ord("W"),
    "S": ord("S"),
    "DOWN": ord("S"),
    "A": ord("A"),
    "LEFT": ord("A"),
    "D": ord("D"),
    "RIGHT": ord("D"),
    "H": ord("H"),
    "HOME": ord("H"),
    "DOCK": ord("H"),
    "M": ord("M"),
    "MODE": ord("M"),
    "O": ord("O"),
    "DOB": ord("O"),
    "SPACE": ord(" "),
    "STOP": ord(" "),
}


def build_motor_model(
    cfg: RobotConfig | None = None,
    *,
    v_battery: float | None = None,
) -> DCMotorModel:
    """SSOT motor yapilandirmasindan DCMotorModel ornegi uretir."""
    m = (cfg if cfg is not None else _robot_cfg_mod.CONFIG).motor
    return DCMotorModel(
        v_battery=float(v_battery) if v_battery is not None else m.v_battery,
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


def resolve_lqi_design(
    params: dict[str, float],
) -> tuple[tuple[float, float, float, float, float], float | None, dict[str, Any]]:
    """Dogrudan 5 LQI kazanci ya da DARE Q/R sentezinden gecerli kazanc demeti uretir."""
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


def _extract_target_components(
    target: str,
    base_controller: str | None,
    params: dict[str, float],
) -> tuple[str, bool, dict[str, Any], dict[str, object]]:
    """Deneme parametrelerinden dogrulanmis alt-sistem bilesenlerini ve meta ozeti cikarir."""
    controller_mode = resolve_base_controller(target, base_controller)
    dob_enabled = target in ("dob", "lqi_dob", "pid_dob")
    components: dict[str, Any] = {}
    meta: dict[str, object] = {
        "target": target,
        "base_controller": controller_mode,
        "dob_enabled": dob_enabled,
    }

    if target in ("pid", "pid_dob"):
        pid_payload = {k: float(params[k]) for k in PID_KEYS}
        components["pid_payload"] = pid_payload
        meta["pid_params"] = pid_payload
        if "KI_VEL_TRIM" in params:
            trim_val = float(params["KI_VEL_TRIM"])
            components["ki_vel_trim"] = trim_val
            meta["ki_vel_trim"] = trim_val

    if target in ("lqi", "lqi_dob"):
        gains_only, spectral_radius, lqi_payload = resolve_lqi_design(params)
        components["lqi_gains"] = gains_only
        components["lqi_payload"] = lqi_payload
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
        components["dob_payload"] = dob_payload
        meta["dob_params"] = dob_payload

    if target == "fusion":
        fusion_payload = {k: float(params[k]) for k in FUSION_KEYS}
        components["fusion_payload"] = fusion_payload
        meta["fusion_params"] = fusion_payload
    elif "RATE_EMA_ALPHA" in params:
        rate_alpha = float(params["RATE_EMA_ALPHA"])
        components["rate_ema_alpha"] = rate_alpha
        meta["rate_ema_alpha"] = rate_alpha

    if target == "turning":
        turn_payload = {k: float(params[k]) for k in TURNING_KEYS}
        components["turn_payload"] = turn_payload
        meta["turn_params"] = turn_payload

    if target == "homing":
        homing_payload = {k: float(params[k]) for k in HOMING_KEYS}
        components["homing_payload"] = homing_payload
        meta["homing_params"] = homing_payload

    return controller_mode, dob_enabled, components, meta


def materialize_controller_files(
    target: str,
    base_controller: str | None,
    params: dict[str, float],
    run_dir: Path,
) -> tuple[dict[str, str], dict[str, object]]:
    """Aday parametrelerini kontrolculerin okudugu JSON ve ortam dosyalarina donusturur."""
    controller, dob_enabled, components, meta = _extract_target_components(
        target, base_controller, params
    )
    run_dir.mkdir(parents=True, exist_ok=True)
    env_updates: dict[str, str] = {
        "ROBOT_CONTROLLER": "pid" if controller == "both" else controller,
        "ROBOT_ENABLE_DOB": "1" if dob_enabled else "0",
    }

    if "pid_payload" in components:
        pid_path = run_dir / "pid_params.json"
        pid_path.write_text(json.dumps(components["pid_payload"], indent=2), encoding="utf-8")
        env_updates["PID_PARAMS_FILE"] = str(pid_path)
    if "ki_vel_trim" in components:
        env_updates["PID_TRIM_GAIN"] = f"{components['ki_vel_trim']:.8g}"

    if "lqi_payload" in components:
        lqi_path = run_dir / "lqi_gains.json"
        lqi_path.write_text(json.dumps(components["lqi_payload"], indent=2), encoding="utf-8")
        env_updates["LQI_GAINS_FILE"] = str(lqi_path)

    if "dob_payload" in components:
        dob_path = run_dir / "dob_params.json"
        dob_path.write_text(json.dumps(components["dob_payload"], indent=2), encoding="utf-8")
        env_updates["DOB_PARAMS_FILE"] = str(dob_path)

    if "fusion_payload" in components:
        fusion_path = run_dir / "fusion_params.json"
        fusion_path.write_text(
            json.dumps(components["fusion_payload"], indent=2), encoding="utf-8"
        )
        env_updates["FUSION_PARAMS_FILE"] = str(fusion_path)
    elif "rate_ema_alpha" in components:
        env_updates["FUSION_RATE_EMA_ALPHA"] = f"{components['rate_ema_alpha']:.8g}"

    if "turn_payload" in components:
        turn_path = run_dir / "turn_params.json"
        turn_path.write_text(json.dumps(components["turn_payload"], indent=2), encoding="utf-8")
        env_updates["TURN_PARAMS_FILE"] = str(turn_path)

    if "homing_payload" in components:
        homing_path = run_dir / "homing_params.json"
        homing_path.write_text(
            json.dumps(components["homing_payload"], indent=2), encoding="utf-8"
        )
        env_updates["HOMING_PARAMS_FILE"] = str(homing_path)

    return env_updates, meta


def build_runtime_controller(
    target: str,
    base_controller: str | None,
    params: dict[str, float],
    *,
    base_config: RobotConfig | None = None,
) -> tuple[RobotConfig, str, bool, LQIController | PIDController, dict[str, object]]:
    """Deneme parametrelerinden bellek-ici RobotConfig ve kontrolcu ornegi olusturur."""
    active_cfg = base_config if base_config is not None else _robot_cfg_mod.CONFIG
    controller_mode, dob_enabled, components, meta = _extract_target_components(
        target, base_controller, params
    )
    ctrl_kwargs: dict[str, object] = {"enable_dob": dob_enabled}
    fusion_kwargs: dict[str, float] = {}
    homing_kwargs: dict[str, float] = {}

    if "pid_payload" in components:
        pid_p = components["pid_payload"]
        ctrl_kwargs.update(
            kp_volt=pid_p["KP_VOLT"],
            kd_volt=pid_p["KD_VOLT"],
            kv_vel=pid_p["KV_VEL"],
            kp_pos=pid_p["KP_POS"],
            kp_vel_drive=pid_p["KP_VEL_DRIVE"],
        )
    if "ki_vel_trim" in components:
        ctrl_kwargs["ki_vel_trim"] = components["ki_vel_trim"]

    lqi_gains: LQIGains | None = None
    if "lqi_gains" in components:
        gains_only = components["lqi_gains"]
        lqi_gains = LQIGains(*gains_only)
        ctrl_kwargs.update(
            lqi_k_x=gains_only[0],
            lqi_k_v=gains_only[1],
            lqi_k_theta=gains_only[2],
            lqi_k_theta_dot=gains_only[3],
            lqi_k_i=gains_only[4],
        )

    if "dob_payload" in components:
        dob_p = components["dob_payload"]
        ctrl_kwargs.update(
            dob_omega=dob_p["omega"],
            dob_q_omega=dob_p["q_omega"],
            dob_max_slew_rad_s=dob_p["max_slew_rad_s"],
            dob_max_angle_rad=dob_p["max_angle_rad"],
        )

    if "fusion_payload" in components:
        fusion_kwargs.update(components["fusion_payload"])
    elif "rate_ema_alpha" in components:
        fusion_kwargs["rate_ema_alpha"] = components["rate_ema_alpha"]

    if "turn_payload" in components:
        ctrl_kwargs.update(components["turn_payload"])

    if "homing_payload" in components:
        homing_kwargs.update(components["homing_payload"])

    fusion_cfg = dc_replace(active_cfg.fusion, **fusion_kwargs) if fusion_kwargs else active_cfg.fusion
    homing_cfg = dc_replace(active_cfg.homing, **homing_kwargs) if homing_kwargs else active_cfg.homing
    cfg = dc_replace(
        active_cfg,
        control=dc_replace(active_cfg.control, **ctrl_kwargs),
        fusion=fusion_cfg,
        homing=homing_cfg,
    )
    if controller_mode == "lqi":
        controller: LQIController | PIDController = LQIController(cfg, gains=lqi_gains)
    else:
        controller = PIDController(cfg)
    controller.dob.set_enabled(dob_enabled)
    return cfg, controller_mode, dob_enabled, controller, meta


def parse_simulated_key(step: int, seq_str: str) -> int:
    """Ortam degiskeninden gelen adim tabanli test surus komutlarini cozumler."""
    if not seq_str:
        return 0
    sim_key = 0
    for item in seq_str.split(","):
        if ":" in item:
            step_str, k_str = item.split(":", 1)
            if step >= int(step_str):
                mapped = _SIM_KEY_MAP.get(k_str.strip().upper())
                if mapped is not None:
                    sim_key = mapped
    return sim_key
