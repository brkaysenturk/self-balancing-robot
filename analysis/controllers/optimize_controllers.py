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
from datetime import datetime
import json
import math
import os
from pathlib import Path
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
for _p in (str(ROOT), str(PID_OPT_DIR), str(LQI_OPT_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from design_lqi import design_lqi  # noqa: E402
from self_balancing_robot import CONFIG, DCMotorModel  # noqa: E402
from simulation_runner import domain_params_for_seed, get_webots_executable  # noqa: E402

TARGETS: tuple[str, ...] = ("pid", "lqi", "dob", "lqi_dob", "pid_dob")

PID_KEYS: tuple[str, ...] = (
    "KP_VOLT",
    "KD_VOLT",
    "KV_VEL",
    "KP_POS",
    "KP_VEL_DRIVE",
)

PID_SPACE: dict[str, tuple[float, float]] = {
    "KP_VOLT": (40.0, 100.0),
    "KD_VOLT": (0.8, 3.0),
    "KV_VEL": (0.06, 0.55),
    "KP_POS": (0.08, 0.40),
    "KP_VEL_DRIVE": (0.06, 0.35),
}

PID_TRIM_SPACE: dict[str, tuple[float, float]] = {
    "KI_VEL_TRIM": (0.0, 0.35),
}

LQI_QR_SPACE: dict[str, tuple[float, float]] = {
    "q_x": (40.0, 1200.0),
    "q_v": (200.0, 4000.0),
    "q_theta": (4000.0, 45000.0),
    "q_theta_dot": (0.3, 15.0),
    "q_i": (10.0, 400.0),
    "r_weight": (0.05, 8.0),
}

DOB_SPACE: dict[str, tuple[float, float]] = {
    "dob_omega": (0.4, 5.0),
    "dob_q_omega": (1.5, 10.0),
    "dob_max_slew_rad_s": (0.008, 0.12),
    "dob_max_angle_rad": (0.020, 0.080),
}

LOG_SCALE_PARAMS: frozenset[str] = frozenset(LQI_QR_SPACE.keys())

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
        {"TEST_PUSH_COMMANDS": "500:1.5,1400:-1.5", "DOMAIN_PITCH_OFFSET_DEG": "1.0"},
    ),
    "low_batt": (
        2200,
        1.0,
        {
            "TEST_DRIVE_COMMANDS": "200:W,900:SPACE",
            "DOMAIN_V_BATTERY": "10.5",
            "DOMAIN_MASS_SCALE": "1.12",
            "DOMAIN_PITCH_OFFSET_DEG": "-0.5",
        },
    ),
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

CLEARED_ENV_KEYS: tuple[str, ...] = (
    "PID_PARAMS_FILE",
    "PID_TRIM_GAIN",
    "LQI_GAINS_FILE",
    "DOB_PARAMS_FILE",
    "TEST_INIT_POSE",
    "TEST_DRIVE_COMMANDS",
    "TEST_PUSH_COMMANDS",
    "DOMAIN_V_BATTERY",
    "DOMAIN_MASS_SCALE",
    "DOMAIN_PITCH_OFFSET_DEG",
    "DOMAIN_ENCODER_PPR",
)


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
    return base_controller or "lqi"


def get_search_space(target: str, include_trim: bool = False) -> dict[str, tuple[float, float]]:
    """Secili hedef icin Optuna arama uzayini olusturur."""
    if target not in TARGETS:
        raise ValueError(f"Unsupported optimization target: {target!r}")

    space: dict[str, tuple[float, float]] = {}
    if target in ("pid", "pid_dob"):
        space.update(PID_SPACE)
        if include_trim:
            space.update(PID_TRIM_SPACE)
    if target in ("lqi", "lqi_dob"):
        space.update(LQI_QR_SPACE)
    if target in ("dob", "lqi_dob", "pid_dob"):
        space.update(DOB_SPACE)
    return space


def baseline_trial_params(target: str, include_trim: bool = False) -> dict[str, float]:
    """Trial 0 karsilastirmasi icin mevcut SSOT taban parametrelerini dondurur."""
    if target not in TARGETS:
        raise ValueError(f"Unsupported optimization target: {target!r}")

    c = CONFIG.control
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
                "q_x": 873.9217,
                "q_v": 331.2999,
                "q_theta": 31604.7882,
                "q_theta_dot": 0.3701,
                "q_i": 314.8866,
                "r_weight": 0.6158,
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
    return params


def materialize_controller_files(
    target: str,
    base_controller: str | None,
    params: dict[str, float],
    run_dir: Path,
) -> tuple[dict[str, str], dict[str, object]]:
    """
    Aday parametrelerini kontrolculerin okudugu JSON/ortam dosyalarina donusturur.
    LQI hedefleri icin DARE sentezler ve kararsiz cozumleri reddeder.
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

        lqi_path = run_dir / "lqi_gains.json"
        lqi_path.write_text(json.dumps(lqi_result, indent=2), encoding="utf-8")
        env_updates["LQI_GAINS_FILE"] = str(lqi_path)
        meta["lqi_design"] = {
            "k_x": gains_only[0],
            "k_v": gains_only[1],
            "k_theta": gains_only[2],
            "k_theta_dot": gains_only[3],
            "k_i": gains_only[4],
            "spectral_radius": spectral_radius,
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

    if not rows or len(rows) != steps - 1 or int(float(rows[-1]["step"])) != steps:
        return {
            "scenario": scenario_name,
            "weight": weight,
            "failure": f"Incomplete trace ({len(rows)}/{steps - 1} rows)",
        }

    trace = {key: np.array([float(row[key]) for row in rows]) for key in rows[0]}
    if not all(np.isfinite(values).all() for values in trace.values()):
        return {
            "scenario": scenario_name,
            "weight": weight,
            "failure": "Non-finite telemetry values",
        }

    expected_steps = np.arange(2, steps + 1, dtype=float)
    if not np.array_equal(trace["step"], expected_steps) or not np.allclose(
        np.diff(trace["time"]), 0.01, atol=1e-4
    ):
        return {
            "scenario": scenario_name,
            "weight": weight,
            "failure": "Disordered sample timestamps",
        }

    motor = _build_motor_model()
    wheel_half_track = CONFIG.mechanics.track_width / (2.0 * CONFIG.mechanics.wheel_radius)
    yaw_rate = trace.get("yaw_rate", np.zeros_like(trace["omega"]))
    left_volts = trace["left_volts"]
    right_volts = trace["right_volts"]
    omega_arr = trace["omega"]

    batt_currents = np.empty(len(rows), dtype=float)
    for idx in range(len(rows)):
        dw = float(yaw_rate[idx]) * wheel_half_track
        _, i_l = motor.compute_torque(float(left_volts[idx]), float(omega_arr[idx]) + dw)
        _, i_r = motor.compute_torque(float(right_volts[idx]), float(omega_arr[idx]) - dw)
        batt_currents[idx] = motor.estimate_battery_current(
            float(left_volts[idx]), i_l, float(right_volts[idx]), i_r, v_batt=v_battery
        )

    tail = trace["time"] >= (steps * 0.01 - 3.0)
    if not tail.any():
        tail = np.ones(len(rows), dtype=bool)

    dv = np.diff(np.column_stack([left_volts, right_volts]), axis=0) / 0.01
    slip = trace.get("slip_speed", np.zeros_like(trace["pitch"]))

    homing_required = scenario_name == "homing"
    homing_docked = "[IR DOCKED]" in stdout if homing_required else True

    return {
        "scenario": scenario_name,
        "weight": float(weight),
        "box_dropped": bool(trace["box_dropped"].any()),
        "peak_pitch_deg": float(np.max(np.abs(trace["pitch"]))),
        "pitch_rms_deg": float(np.sqrt(np.mean(trace["pitch"] ** 2))),
        "vel_err_rms": float(np.sqrt(np.mean((trace["velocity"] - trace["target"]) ** 2))),
        "tail_rms_speed": float(np.sqrt(np.mean(trace["velocity"][tail] ** 2))),
        "tail_max_speed": float(np.max(np.abs(trace["velocity"][tail]))),
        "voltage_rms": float(np.sqrt(np.mean(0.5 * (left_volts ** 2 + right_volts ** 2)))),
        "voltage_slew_rms": float(np.sqrt(np.mean(dv ** 2))) if len(dv) else 0.0,
        "slip_rms": float(np.sqrt(np.mean(slip ** 2))),
        "slip_over_005_fraction": float(np.mean(np.abs(slip) > 0.05)),
        "batt_current_rms": float(np.sqrt(np.mean(batt_currents ** 2))),
        "homing_required": homing_required,
        "homing_docked": homing_docked,
    }


def score_run_bundle(bundle: dict[str, dict[str, Any]]) -> tuple[bool, float, dict[str, Any]]:
    """
    Cok-senaryolu Webots olcum paketini sert uygunluk kosullari + agirlikli
    cok-hedefli fiziksel maliyet ile puanlar.

    Dondurur: `(is_eligible, total_cost, summary_dict)`.
    """
    if not bundle:
        raise ValueError("Simulation run bundle cannot be empty")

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
        if peak_pitch > 15.0:
            scenario_fail.append(f"peak_pitch={peak_pitch:.2f}>15")
        if slip_frac > 0.05:
            scenario_fail.append(f"slip_frac={slip_frac:.3f}>0.05")
        if homing_required and not homing_docked:
            scenario_fail.append("homing_not_docked")

        raw_cost = (
            (pitch_rms / 1.0) ** 2
            + (vel_err_rms / 0.05) ** 2
            + 2.0 * (tail_rms / 0.02) ** 2
            + 0.1 * (voltage_rms / 12.0) ** 2
            + 0.2 * (voltage_slew_rms / 100.0) ** 2
            + 0.05 * (batt_current_rms / 1.0) ** 2
            + 0.02 * (peak_pitch / 10.0) ** 2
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
        mean_partial = float(sum(weighted_costs) / sum(weights)) if weights else 0.0
        penalty = float(1e6 + 1e4 * len(failed_reasons) + min(mean_partial, 9999.0))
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
        port: int = 1320,
        executable: str | None = None,
    ) -> None:
        self.out_dir = out_dir
        self.seeds = tuple(seeds) if seeds else (42,)
        self.fast = fast
        self.include_homing = include_homing
        self.port = int(port)
        self.executable = executable or get_webots_executable()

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

        base_scenarios = dict(FAST_SCENARIOS if fast else DEFAULT_SCENARIOS)
        if include_homing:
            base_scenarios["homing"] = HOMING_SCENARIO
        self.scenarios = base_scenarios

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
                    env.update(domain_params_for_seed(seed))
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
                    or bundle[run_key].get("peak_pitch_deg", 0.0) > 15.0
                ) and trial_number > 0:
                    early_stop = True
                    break

        eligible, total_cost, summary = score_run_bundle(bundle)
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


def run_optimization(
    target: str,
    out_dir: Path,
    trials: int = 20,
    base_controller: str | None = None,
    seeds: tuple[int, ...] = (42,),
    include_trim: bool = False,
    include_homing: bool = False,
    fast: bool = False,
    optuna_seed: int = 731,
    evaluator: Callable[[int, str, str | None, dict[str, float]], tuple[bool, float, dict[str, Any]]]
    | None = None,
) -> dict[str, Any]:
    """Birlesik Optuna TPE aramasini yurutur ve yalnizca `out_dir` altina raporlar."""
    if trials < 1:
        raise ValueError("trials must be >= 1")

    resolved_base = resolve_base_controller(target, base_controller)
    out_dir.mkdir(parents=True, exist_ok=True)
    search_space = get_search_space(target, include_trim=include_trim)
    baseline = baseline_trial_params(target, include_trim=include_trim)

    optuna.logging.set_verbosity(optuna.logging.WARNING)
    sampler = optuna.samplers.TPESampler(seed=optuna_seed)
    study = optuna.create_study(direction="minimize", sampler=sampler)
    study.enqueue_trial(baseline)

    trial_records: list[dict[str, Any]] = []
    best_eligible: dict[str, Any] | None = None
    baseline_record: dict[str, Any] | None = None
    t_start = time.perf_counter()

    own_evaluator: UnifiedWebotsEvaluator | None = None
    active_eval = evaluator
    if active_eval is None:
        own_evaluator = UnifiedWebotsEvaluator(
            out_dir=out_dir,
            seeds=seeds,
            fast=fast,
            include_homing=include_homing,
        )
        active_eval = own_evaluator

    try:
        for _ in range(trials):
            stop_file = out_dir / "STOP"
            if stop_file.exists():
                print(f"[OPTUNA] STOP file detected ({stop_file}); halting cleanly.")
                break

            trial = study.ask()
            params = _suggest_trial_params(trial, search_space)
            eligible, cost, summary = active_eval(trial.number, target, resolved_base, params)
            study.tell(trial, cost)

            record: dict[str, Any] = {
                "trial_number": trial.number,
                "params": params,
                "eligible": bool(eligible),
                "cost": float(cost),
                "summary": summary,
            }
            trial_records.append(record)
            if trial.number == 0:
                baseline_record = record
            if eligible and (best_eligible is None or cost < best_eligible["cost"]):
                best_eligible = record

            status = "OK" if eligible else "FAIL"
            print(
                f"[Trial {trial.number:03d}/{trials - 1:03d}] "
                f"target={target} ({resolved_base}) status={status} cost={cost:.4f}"
            )
    finally:
        if own_evaluator is not None:
            own_evaluator.close()

    elapsed_s = time.perf_counter() - t_start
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

    best_payload = {
        "target": target,
        "base_controller": resolved_base,
        "found_eligible": best_eligible is not None,
        "trial_number": best_eligible["trial_number"] if best_eligible else None,
        "cost": best_cost if best_eligible else None,
        "baseline_cost": baseline_cost if baseline_record else None,
        "improvement_pct": improvement_pct,
        "params": best_eligible["params"] if best_eligible else baseline,
        "materialized": selected_meta,
    }

    report_payload = {
        "target": target,
        "base_controller": resolved_base,
        "trials_requested": trials,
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
        "improvement_pct": improvement_pct,
        "source_files_modified": False,
    }

    (out_dir / "trials.json").write_text(
        json.dumps(trial_records, indent=2, ensure_ascii=False), encoding="utf-8"
    )
    (out_dir / "best_params.json").write_text(
        json.dumps(best_payload, indent=2, ensure_ascii=False), encoding="utf-8"
    )
    (out_dir / "report.json").write_text(
        json.dumps(report_payload, indent=2, ensure_ascii=False), encoding="utf-8"
    )
    return report_payload


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Unified Optuna TPE optimization suite for PID, Auto-LQI (DARE), and DOB."
    )
    parser.add_argument(
        "--target",
        choices=TARGETS,
        required=True,
        help="Optimization target: pid, lqi, dob, lqi_dob, or pid_dob.",
    )
    parser.add_argument(
        "--base-controller",
        choices=("pid", "lqi"),
        default=None,
        help="Base controller when --target dob (default: lqi).",
    )
    parser.add_argument(
        "--trials",
        type=int,
        default=25,
        help="Number of Optuna trials including baseline Trial 0 (default: 25).",
    )
    parser.add_argument(
        "--seeds",
        type=int,
        nargs="+",
        default=[42],
        help="Webots random seeds (default: 42).",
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
        help="Run shorter driving + imu_offset stress scenarios for quick iteration.",
    )
    parser.add_argument(
        "--optuna-seed",
        type=int,
        default=731,
        help="Optuna TPESampler seed (default: 731).",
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
    out_dir = args.out_dir or (ROOT / "logs" / "optuna" / f"{args.target}_{stamp}")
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
    )
    print(
        f"[DONE] target={report['target']} eligible={report['eligible_trials']}/"
        f"{report['trials_completed']} improvement={report['improvement_pct']:.2f}% "
        f"-> {out_dir}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
