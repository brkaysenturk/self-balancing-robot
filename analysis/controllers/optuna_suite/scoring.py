"""Fiziksel telemetri puanlamasi, kesin uygunluk kapilari ve erken durdurma kurallari."""

from __future__ import annotations

import csv
import math
from pathlib import Path
from typing import Any

import numpy as np

from analysis.controllers.optuna_suite.runtime_builders import build_motor_model
import self_balancing_robot.config as _robot_cfg_mod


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
            errs.append(yaw_deg[idx + 10 : end] - yaw_deg[idx + 10])
        idx = end
    if not errs:
        return 0.0
    cat = np.concatenate(errs)
    return float(np.sqrt(np.mean(cat ** 2)))


def should_early_stop(
    metrics: dict[str, Any],
    scen_name: str,
    trial_number: int,
) -> bool:
    """Deneme #1+ kosularinda agir fiziksel ihlal tespit edilirse kalan senaryolari keser."""
    if int(trial_number) <= 0:
        return False
    if "failure" in metrics or bool(metrics.get("box_dropped", False)):
        return True
    max_pitch_limit = 18.0 if scen_name in ("tilt_pos10", "tilt_neg10") else 15.0
    return float(metrics.get("peak_pitch_deg", 0.0)) > max_pitch_limit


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
    v_battery: float | None = None,
) -> dict[str, Any]:
    """Bellek ici dizilerden veya CSV'den fiziksel metrik sozlugunu hesaplar."""
    cfg = _robot_cfg_mod.CONFIG
    v_batt = float(v_battery) if v_battery is not None else cfg.motor.v_battery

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

    motor = build_motor_model(cfg, v_battery=v_batt)
    wheel_half_track = cfg.mechanics.track_width / (2.0 * cfg.mechanics.wheel_radius)

    batt_currents = np.empty(n_rows, dtype=float)
    for idx in range(n_rows):
        dw = float(yaw_rate_arr[idx]) * wheel_half_track
        _, i_l = motor.compute_torque(float(left_volts[idx]), float(omega[idx]) + dw)
        _, i_r = motor.compute_torque(float(right_volts[idx]), float(omega[idx]) - dw)
        batt_currents[idx] = motor.estimate_battery_current(
            float(left_volts[idx]), i_l, float(right_volts[idx]), i_r, v_batt=v_batt
        )

    tilt_recovery_checked = bool(
        scenario_name in ("tilt_pos10", "tilt_neg10") and steps >= 950
    )
    tail = time_arr >= 8.0 if tilt_recovery_checked else time_arr >= (steps * 0.01 - 3.0)
    if not tail.any():
        tail = np.ones(n_rows, dtype=bool)
    tail_peak_pitch_deg = float(np.max(np.abs(pitch[tail])))

    drive_dist_checked = False
    drive_dist_m = 0.0
    drive_stop_mean_vel = 0.0
    drive_stop_max_vel = 0.0
    rev_drive_dist_checked = False
    rev_drive_dist_m = 0.0
    rev_stop_mean_vel = 0.0
    rev_stop_max_vel = 0.0
    if scenario_name == "driving" and steps >= 2500:
        pos = np.cumsum(velocity) * 0.01
        fwd_win = (time_arr >= 13.0) & (time_arr < 16.0)
        if bool(fwd_win.any()):
            drive_dist_checked = True
            fwd_mean_pos = float(np.mean(pos[fwd_win]))
            drive_dist_m = fwd_mean_pos - float(pos[0])
            drive_stop_mean_vel = float(np.mean(np.abs(velocity[fwd_win])))
            drive_stop_max_vel = float(np.max(np.abs(velocity[fwd_win])))
            rev_win = (time_arr >= 23.0) & (time_arr < 26.0)
            if bool(rev_win.any()):
                rev_drive_dist_checked = True
                rev_mean_pos = float(np.mean(pos[rev_win]))
                rev_drive_dist_m = fwd_mean_pos - rev_mean_pos
                rev_stop_mean_vel = float(np.mean(np.abs(velocity[rev_win])))
                rev_stop_max_vel = float(np.max(np.abs(velocity[rev_win])))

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
        "tilt_recovery_checked": tilt_recovery_checked,
        "drive_dist_checked": drive_dist_checked,
        "drive_dist_m": drive_dist_m,
        "drive_stop_mean_vel": drive_stop_mean_vel,
        "drive_stop_max_vel": drive_stop_max_vel,
        "rev_drive_dist_checked": rev_drive_dist_checked,
        "rev_drive_dist_m": rev_drive_dist_m,
        "rev_stop_mean_vel": rev_stop_mean_vel,
        "rev_stop_max_vel": rev_stop_max_vel,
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
    v_battery: float | None = None,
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
    yaw_deg_arr = np.degrees(np.unwrap(trace["yaw"])) if "yaw" in trace else None
    if "yaw_target" in trace:
        mech = _robot_cfg_mod.CONFIG.mechanics
        turn_target_arr: np.ndarray | None = -trace["yaw_target"] * (
            mech.track_width / (2.0 * mech.wheel_radius)
        )
    else:
        turn_target_arr = None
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
        turn_target=turn_target_arr,
        yaw_deg=yaw_deg_arr,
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
        tilt_recovery_checked = bool(m.get("tilt_recovery_checked", False))
        drive_dist_checked = bool(m.get("drive_dist_checked", False))
        drive_dist_m = float(m.get("drive_dist_m", 0.0))
        drive_stop_mean_vel = float(m.get("drive_stop_mean_vel", 0.0))
        drive_stop_max_vel = float(m.get("drive_stop_max_vel", 0.0))
        rev_drive_dist_checked = bool(m.get("rev_drive_dist_checked", False))
        rev_drive_dist_m = float(m.get("rev_drive_dist_m", 0.0))
        rev_stop_mean_vel = float(m.get("rev_stop_mean_vel", 0.0))
        rev_stop_max_vel = float(m.get("rev_stop_max_vel", 0.0))
        voltage_rms = float(m.get("voltage_rms", 0.0))
        voltage_slew_rms = float(m.get("voltage_slew_rms", 0.0))
        batt_current_rms = float(m.get("batt_current_rms", 0.0))
        slip_frac = float(m.get("slip_over_005_fraction", 0.0))
        pitch_est_err_rms = float(m.get("pitch_est_err_rms_deg", 0.0))
        turn_err_rms = float(m.get("turn_err_rms", 0.0))
        yaw_hold_err_rms = float(m.get("yaw_hold_err_rms_deg", 0.0))
        h_dock_raw = m.get("homing_dock_time_s")
        h_dock_t = float(h_dock_raw) if h_dock_raw is not None else 15.0
        h_front_y_raw = m.get("homing_max_front_y")
        h_funnel_raw = m.get("homing_max_funnel_x")
        h_yaw_raw = m.get("homing_final_yaw_deg")
        h_front_y = float(h_front_y_raw) if h_front_y_raw is not None else 0.0
        h_funnel_val = float(h_funnel_raw) if h_funnel_raw is not None else 0.0
        h_yaw_val = float(h_yaw_raw) if h_yaw_raw is not None else 0.0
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
            rev_drive_dist_m,
            rev_stop_mean_vel,
            rev_stop_max_vel,
            voltage_rms,
            voltage_slew_rms,
            batt_current_rms,
            slip_frac,
            pitch_est_err_rms,
            turn_err_rms,
            yaw_hold_err_rms,
            h_dock_t,
            h_front_y,
            h_funnel_val,
            h_yaw_val,
        )
        if not all(math.isfinite(val) for val in numeric_fields):
            failed_reasons.append(f"{key}:non_finite")
            per_scenario[key] = {"eligible": False, "failure": "non_finite", "cost": 1e6}
            continue

        scenario_fail: list[str] = []
        if box_dropped:
            scenario_fail.append("box_dropped")
        max_pitch_limit = 18.0 if tilt_recovery_checked else 15.0
        if peak_pitch > max_pitch_limit:
            scenario_fail.append(f"peak_pitch={peak_pitch:.2f}>{max_pitch_limit:.0f}")
        if tilt_recovery_checked:
            if tail_peak_pitch > 2.0:
                scenario_fail.append(f"tilt_tail_pitch={tail_peak_pitch:.2f}>2.0")
            if tail_max_speed > 0.05:
                scenario_fail.append(f"tilt_tail_vel={tail_max_speed:.3f}>0.05")
        if drive_dist_checked:
            if not (0.80 <= drive_dist_m <= 1.20):
                scenario_fail.append(f"drive_dist={drive_dist_m:.3f}m_out_of_[0.8,1.2]")
            if drive_stop_mean_vel >= 0.02:
                scenario_fail.append(f"drive_stop_mean_vel={drive_stop_mean_vel:.3f}>=0.02")
            if drive_stop_max_vel >= 0.04:
                scenario_fail.append(f"drive_stop_max_vel={drive_stop_max_vel:.3f}>=0.04")
        if rev_drive_dist_checked:
            if not (0.80 <= rev_drive_dist_m <= 1.20):
                scenario_fail.append(f"rev_dist={rev_drive_dist_m:.3f}m_out_of_[0.8,1.2]")
            if rev_stop_mean_vel >= 0.02:
                scenario_fail.append(f"rev_stop_mean_vel={rev_stop_mean_vel:.3f}>=0.02")
            if rev_stop_max_vel >= 0.04:
                scenario_fail.append(f"rev_stop_max_vel={rev_stop_max_vel:.3f}>=0.04")
        if slip_frac > 0.05:
            scenario_fail.append(f"slip_frac={slip_frac:.3f}>0.05")
        if homing_required and not homing_docked:
            scenario_fail.append("homing_not_docked")
        if homing_required:
            if h_front_y_raw is not None and h_front_y > 1.448:
                scenario_fail.append(f"homing_bumper_hit={h_front_y:.4f}>1.4480")
            if h_funnel_raw is not None and h_funnel_val > 0.014:
                scenario_fail.append(f"homing_funnel_x={h_funnel_val:.4f}>0.0140")
            if h_yaw_raw is not None and h_yaw_val > 6.0:
                scenario_fail.append(f"homing_yaw={h_yaw_val:.2f}>6.00")

        raw_cost = (
            (pitch_rms / 1.0) ** 2
            + (vel_err_rms / 0.05) ** 2
            + 2.0 * (tail_rms / 0.02) ** 2
            + 0.1 * (voltage_rms / 12.0) ** 2
            + 1.5 * (voltage_slew_rms / 30.0) ** 2
            + 0.05 * (batt_current_rms / 1.0) ** 2
            + 0.02 * (peak_pitch / 10.0) ** 2
        )
        if drive_dist_checked:
            raw_cost += 0.5 * ((drive_dist_m - 1.0) / 0.10) ** 2
        if rev_drive_dist_checked:
            raw_cost += 0.5 * ((rev_drive_dist_m - 1.0) / 0.10) ** 2
        if scoring_profile == "fusion":
            raw_cost += 1.5 * (pitch_est_err_rms / 0.30) ** 2
        elif scoring_profile == "turning":
            raw_cost += 2.0 * (turn_err_rms / 0.12) ** 2 + 0.5 * (yaw_hold_err_rms / 1.5) ** 2
        elif scoring_profile == "homing":
            raw_cost += (
                0.8 * (h_dock_t / 15.0) ** 2
                + 1.5 * (h_yaw_val / 3.0) ** 2
                + 1.5 * (h_funnel_val / 0.008) ** 2
            )

        if not math.isfinite(raw_cost):
            failed_reasons.append(f"{key}:non_finite")
            per_scenario[key] = {"eligible": False, "failure": "non_finite", "cost": 1e6}
            continue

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
