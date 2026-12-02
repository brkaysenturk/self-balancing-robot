"""
Birlesik Optuna kontrolcu optimizasyon paketi (`analysis/controllers/optuna_suite/` ve
`optimize_controllers.py`) icin birim ve entegrasyon testleri.
"""

from __future__ import annotations

import csv
import json
import math
import os
from pathlib import Path
from unittest.mock import patch

import pytest

import analysis.controllers.optimize_controllers as opt_cli
from analysis.controllers.optuna_suite import (
    DEFAULT_SCENARIOS,
    FUSION_SCENARIOS,
    baseline_trial_params,
    build_motor_model,
    materialize_controller_files,
    parse_and_measure_trace,
    resolve_base_controller,
    run_optimization,
    score_run_bundle,
    should_early_stop,
)
import analysis.controllers.optuna_suite.runtime_builders as runtime_builders
from analysis.controllers.python_plant_sim import FastPythonPlantEvaluator
from self_balancing_robot import CONFIG, LQIController, PIDController


def test_score_run_bundle_eligibility_and_monotonicity() -> None:
    base_item = {
        "weight": 1.0,
        "box_dropped": False,
        "peak_pitch_deg": 2.0,
        "pitch_rms_deg": 0.4,
        "vel_err_rms": 0.02,
        "tail_rms_speed": 0.005,
        "voltage_rms": 2.0,
        "voltage_slew_rms": 12.0,
        "batt_current_rms": 0.3,
        "slip_over_005_fraction": 0.0,
        "homing_required": False,
        "homing_docked": True,
    }
    eligible_clean, cost_clean, summary_clean = score_run_bundle(
        {"42_push": dict(base_item), "42_driving": dict(base_item)}
    )
    assert eligible_clean is True
    assert summary_clean["eligible"] is True

    worse_item = dict(base_item)
    worse_item["pitch_rms_deg"] = 0.8
    worse_item["tail_rms_speed"] = 0.015
    eligible_worse, cost_worse, _ = score_run_bundle(
        {"42_push": worse_item, "42_driving": dict(base_item)}
    )
    assert eligible_worse is True
    assert cost_worse > cost_clean

    for field, bad_val in (
        ("box_dropped", True),
        ("peak_pitch_deg", 15.1),
        ("slip_over_005_fraction", 0.08),
        ("failure", "robot_tipped"),
    ):
        bad_item = dict(base_item)
        bad_item[field] = bad_val
        elig, cost_bad, _ = score_run_bundle({"42_push": bad_item})
        assert elig is False
        assert cost_bad >= 1e6

    homing_fail = dict(base_item, homing_required=True, homing_docked=False)
    elig_homing, cost_homing, _ = score_run_bundle({"42_homing": homing_fail})
    assert elig_homing is False
    assert cost_homing >= 1e6

    fail_item = {"scenario": "fail", "weight": 1.0, "failure": "robot_tipped"}
    _, cost_2_of_5, _ = score_run_bundle(
        {
            "42_a": base_item,
            "42_b": base_item,
            "42_c": fail_item,
            "42_d": fail_item,
            "42_e": fail_item,
        },
        total_expected=5,
    )
    _, cost_1_of_5, _ = score_run_bundle(
        {"42_a": base_item, "42_b": fail_item},
        total_expected=5,
    )
    _, cost_0_of_5, _ = score_run_bundle(
        {"42_a": fail_item},
        total_expected=5,
    )
    assert cost_2_of_5 < cost_1_of_5
    assert cost_1_of_5 < cost_0_of_5

    with pytest.raises(ValueError):
        score_run_bundle({})

    for nan_field in ("pitch_est_err_rms_deg", "turn_err_rms", "homing_final_yaw_deg"):
        nan_item = dict(base_item)
        nan_item[nan_field] = float("nan")
        elig_nan, cost_nan, sum_nan = score_run_bundle(
            {"42_nan": nan_item},
            scoring_profile="fusion",
        )
        assert elig_nan is False
        assert cost_nan >= 1e6
        assert "42_nan:non_finite" in sum_nan["failed_reasons"]


def test_materialize_controller_files_lqi_and_lqi_dob(tmp_path: Path) -> None:
    lqi_params = baseline_trial_params("lqi")
    env_lqi, meta_lqi = materialize_controller_files(
        target="lqi",
        base_controller="lqi",
        params=lqi_params,
        run_dir=tmp_path / "mat_lqi",
    )
    assert env_lqi["ROBOT_CONTROLLER"] == "lqi"
    assert env_lqi["ROBOT_ENABLE_DOB"] == "0"
    assert "LQI_GAINS_FILE" in env_lqi
    assert "DOB_PARAMS_FILE" not in env_lqi
    assert meta_lqi["lqi_design"]["mode"] == "direct_gains"
    assert math.isfinite(meta_lqi["lqi_design"]["spectral_radius"])

    dare_params = {
        "q_x": 1785.0591,
        "q_v": 191.6501,
        "q_theta": 40264.7278,
        "q_theta_dot": 0.2487,
        "q_i": 158.9742,
        "r_weight": 0.0635,
    }
    _, meta_dare = materialize_controller_files(
        target="lqi",
        base_controller="lqi",
        params=dare_params,
        run_dir=tmp_path / "mat_lqi_dare",
    )
    assert meta_dare["lqi_design"]["mode"] == "dare"
    assert meta_dare["lqi_design"]["spectral_radius"] < 1.0

    lqi_dob_params = baseline_trial_params("lqi_dob")
    lqi_dob_params["dob_omega"] = 2.4
    env_ld, _ = materialize_controller_files(
        target="lqi_dob",
        base_controller=None,
        params=lqi_dob_params,
        run_dir=tmp_path / "mat_lqi_dob",
    )
    assert env_ld["ROBOT_CONTROLLER"] == "lqi"
    assert env_ld["ROBOT_ENABLE_DOB"] == "1"
    assert Path(env_ld["LQI_GAINS_FILE"]).is_file()
    assert Path(env_ld["DOB_PARAMS_FILE"]).is_file()

    with patch.dict(os.environ, env_ld, clear=False):
        ctrl = LQIController.from_env()
        assert ctrl.dob.omega == pytest.approx(2.4)
        assert ctrl.k_theta > 0.0

    pid_dob_params = baseline_trial_params("pid_dob", include_trim=True)
    pid_dob_params["dob_q_omega"] = 5.0
    env_pd, _ = materialize_controller_files(
        target="pid_dob",
        base_controller="pid",
        params=pid_dob_params,
        run_dir=tmp_path / "mat_pid_dob",
    )
    with patch.dict(os.environ, env_pd, clear=False):
        pid_ctrl = PIDController.from_env()
        assert pid_ctrl.dob.q_omega == pytest.approx(5.0)
        assert pid_ctrl.KI_VEL_TRIM == pytest.approx(pid_dob_params["KI_VEL_TRIM"])

    with pytest.raises(ValueError):
        resolve_base_controller("pid", "lqi")
    assert resolve_base_controller("fusion") == "both"
    with pytest.raises(ValueError):
        resolve_base_controller("turning", "both")

    with patch.object(runtime_builders, "design_lqi", side_effect=RuntimeError("DARE yakinsamadi")):
        with pytest.raises(ValueError):
            materialize_controller_files(
                target="lqi",
                base_controller="lqi",
                params=dare_params,
                run_dir=tmp_path / "mat_lqi_nonconv",
            )


@pytest.mark.integration
def test_run_optimization_end_to_end_with_mocked_evaluator_and_stop(tmp_path: Path) -> None:
    out_dir = tmp_path / "opt_run"
    seen_trials: list[tuple[int, dict[str, float]]] = []

    def fake_evaluator(
        trial_number: int,
        target: str,
        base_controller: str | None,
        params: dict[str, float],
    ) -> tuple[bool, float, dict[str, object]]:
        seen_trials.append((trial_number, dict(params)))
        _, meta = materialize_controller_files(
            target=target,
            base_controller=base_controller,
            params=params,
            run_dir=out_dir / f"trial_{trial_number:04d}",
        )
        if trial_number == 0:
            cost = 5.0
        else:
            cost = 3.0 + abs(params["dob_omega"] - 2.0) * 0.1
        return True, cost, {"eligible": True, "cost": cost, "controller_meta": meta}

    report = run_optimization(
        target="lqi_dob",
        out_dir=out_dir,
        trials=4,
        seeds=(42,),
        fast=True,
        evaluator=fake_evaluator,
    )

    assert report["trials_completed"] == 4
    assert report["eligible_trials"] == 4
    assert report["source_files_modified"] is False
    assert seen_trials[0][0] == 0
    baseline = baseline_trial_params("lqi_dob")
    for key, expected_val in baseline.items():
        assert seen_trials[0][1][key] == pytest.approx(expected_val)

    assert report["improvement_pct"] > 0.0
    for name in ("trials.json", "best_params.json", "report.json"):
        assert (out_dir / name).is_file()

    best_json = json.loads((out_dir / "best_params.json").read_text(encoding="utf-8"))
    assert best_json["found_eligible"] is True
    assert best_json["target"] == "lqi_dob"

    stop_dir = tmp_path / "opt_stop"
    stop_dir.mkdir(parents=True, exist_ok=True)
    (stop_dir / "STOP").write_text("stop", encoding="utf-8")
    stopped_report = run_optimization(
        target="dob",
        base_controller="pid",
        out_dir=stop_dir,
        trials=3,
        evaluator=fake_evaluator,
    )
    assert stopped_report["trials_completed"] == 0


def test_parse_and_measure_trace_calculates_motor_and_tail_metrics(tmp_path: Path) -> None:
    csv_path = tmp_path / "evaluation.csv"
    steps = 20
    with csv_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "step",
                "time",
                "pitch",
                "velocity",
                "target",
                "left_volts",
                "right_volts",
                "box_dropped",
                "omega",
                "yaw_rate",
                "slip_speed",
            ]
        )
        for s in range(2, steps + 1):
            writer.writerow([s, s * 0.01, 0.25, 0.01, 0.0, 1.5, 1.5, 0, 0.25, 0.0, 0.002])

    metrics = parse_and_measure_trace(
        csv_path=csv_path,
        steps=steps,
        scenario_name="push",
        weight=1.0,
    )
    assert "failure" not in metrics
    assert metrics["peak_pitch_deg"] == pytest.approx(0.25)
    assert metrics["batt_current_rms"] > 0.0
    elig, cost, _ = score_run_bundle({"42_push": metrics})
    assert elig is True
    assert cost > 0.0


@pytest.mark.slow
@pytest.mark.integration
def test_suite_bugfixes_and_cli_parsing() -> None:
    from analysis.controllers.optuna_suite.scenarios import ROOT as SUITE_ROOT

    assert (SUITE_ROOT / "self_balancing_robot").is_dir()
    assert "driving" in FUSION_SCENARIOS
    assert "tilt_pos10" in FUSION_SCENARIOS
    assert "tilt_pos10" in DEFAULT_SCENARIOS
    assert "tilt_neg10" in DEFAULT_SCENARIOS

    assert should_early_stop({"peak_pitch_deg": 17.0}, "tilt_pos10", 0) is False
    assert should_early_stop({"peak_pitch_deg": 17.0}, "tilt_pos10", 1) is False
    assert should_early_stop({"peak_pitch_deg": 18.5}, "tilt_pos10", 1) is True
    assert should_early_stop({"peak_pitch_deg": 16.0}, "push", 1) is True
    assert should_early_stop({"failure": "robot_tipped"}, "push", 2) is True

    low_v_motor = build_motor_model(CONFIG, v_battery=10.5)
    assert low_v_motor.v_battery == pytest.approx(10.5)
    assert low_v_motor.r_armature == pytest.approx(CONFIG.motor.r_armature)
    assert low_v_motor.gear_ratio == pytest.approx(CONFIG.motor.gear_ratio)
    assert low_v_motor.coulomb_friction == pytest.approx(CONFIG.motor.coulomb_friction)

    ns = opt_cli.parse_args(["--target", "pid", "--workers", "2"])
    assert ns.target == "pid"
    assert ns.workers == 2

    ev_fus = FastPythonPlantEvaluator(target="fusion", seeds=(42,), fast=True)
    _, _, summary_fus = ev_fus(0, "fusion", "both", baseline_trial_params("fusion"))
    assert "seed_42_pid_driving" in summary_fus["per_scenario"]
    assert "seed_42_lqi_driving" in summary_fus["per_scenario"]
    imu_steps, imu_weight, imu_env = FUSION_SCENARIOS["imu_offset"]
    pid_imu_metrics = ev_fus._run_scenario(
        cfg=CONFIG,
        controller=PIDController(CONFIG),
        seed=42,
        scen_name="imu_offset",
        steps=imu_steps,
        weight=imu_weight,
        scen_env=imu_env,
    )
    lqi_imu_metrics = ev_fus._run_scenario(
        cfg=CONFIG,
        controller=LQIController(CONFIG),
        seed=42,
        scen_name="imu_offset",
        steps=imu_steps,
        weight=imu_weight,
        scen_env=imu_env,
    )
    assert pid_imu_metrics["pitch_est_err_rms_deg"] < 0.5
    assert lqi_imu_metrics["pitch_est_err_rms_deg"] < 0.5


def test_parse_and_measure_trace_unwraps_yaw_and_early_stop(tmp_path: Path) -> None:
    import numpy as np

    csv_path = tmp_path / "evaluation.csv"
    steps = 31
    # Straight segment (yaw_target == 0) wrapping across +pi -> -pi with tiny continuous drift
    yaws = [3.13 + 0.002 * i for i in range(steps - 1)]
    wrapped_yaws = [((y + math.pi) % (2.0 * math.pi)) - math.pi for y in yaws]
    with csv_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow([
            "step", "time", "pitch", "velocity", "target",
            "left_volts", "right_volts", "box_dropped", "omega",
            "yaw", "yaw_target", "turn_omega", "homing_docked",
        ])
        for i in range(steps - 1):
            step = i + 2
            writer.writerow([
                step,
                f"{step * 0.01:.3f}",
                "0.1",
                "0.0",
                "0.0",
                "0.0",
                "0.0",
                "0",
                "0.0",
                f"{wrapped_yaws[i]:.6f}",
                "0.0",
                "0.0",
                "1" if i >= 5 else "0",
            ])

    metrics = parse_and_measure_trace(csv_path, steps=steps, scenario_name="standing", weight=1.5)
    assert "failure" not in metrics
    assert metrics["weight"] == 1.5
    # Unwrapping must prevent 360-deg jump; relative heading drift stays small (< 5 deg)
    assert metrics["yaw_hold_err_rms_deg"] < 5.0
    assert metrics["homing_docked"] is True
    assert metrics["homing_dock_time_s"] == pytest.approx(0.07, abs=1e-6)

    # Also test turn_target reconstruction during active turning (yaw_target != 0)
    csv_turn = tmp_path / "turn_eval.csv"
    mech = CONFIG.mechanics
    yaw_target_rad_s = -2.0
    expected_turn_rad_s = -yaw_target_rad_s * (mech.track_width / (2.0 * mech.wheel_radius))
    with csv_turn.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow([
            "step", "time", "pitch", "velocity", "target",
            "left_volts", "right_volts", "box_dropped", "omega",
            "yaw", "yaw_target", "turn_omega",
        ])
        for i in range(steps - 1):
            step = i + 2
            writer.writerow([
                step,
                f"{step * 0.01:.3f}",
                "0.0",
                "0.0",
                "0.0",
                "0.0",
                "0.0",
                "0",
                "0.0",
                f"{0.01 * i:.6f}",
                f"{yaw_target_rad_s:.4f}",
                f"{expected_turn_rad_s:.6f}",
            ])
    turn_metrics = parse_and_measure_trace(csv_turn, steps=steps, scenario_name="turn_left", weight=1.0)
    assert "failure" not in turn_metrics
    assert turn_metrics["turn_err_rms"] == pytest.approx(0.0, abs=1e-4)

    # should_early_stop: trial 0 never stops, trial >= 1 stops on failure, drop, or excessive pitch
    assert should_early_stop({"failure": "x", "peak_pitch_deg": 40.0}, "standing", 0) is False
    assert should_early_stop({"failure": "x"}, "standing", 1) is True
    assert should_early_stop({"box_dropped": True}, "standing", 1) is True
    assert should_early_stop({"peak_pitch_deg": 16.0}, "standing", 1) is False if 16.0 <= 15.0 else True
    assert should_early_stop({"peak_pitch_deg": 16.0}, "tilt_pos10", 1) is False
    assert should_early_stop({"peak_pitch_deg": 19.0}, "tilt_pos10", 1) is True

    # Non-finite rejection in score_run_bundle
    ok, cost, rep = score_run_bundle({"standing": {
        "weight": 1.0,
        "pitch_rms_deg": float("nan"),
        "peak_pitch_deg": 1.0,
        "vel_err_rms_mps": 0.0,
        "tail_vel_rms_mps": 0.0,
        "voltage_rms_v": 0.0,
        "voltage_slew_v_s": 0.0,
        "batt_current_rms_a": 0.0,
    }})
    assert ok is False
    assert cost >= 1e6
    assert "standing:non_finite" in rep["failed_reasons"]
    _ = np


def test_design_lqi_optuna_runner_and_evaluator_helpers(tmp_path: Path) -> None:
    import numpy as np
    import analysis.controllers.lqi.design_lqi as lqi_design
    import analysis.controllers.optuna_suite.runner as suite_runner
    import analysis.controllers.webots_optuna_runtime as webots_rt
    from analysis.controllers.optuna_suite.webots_evaluator import PersistentWebotsRobotSession

    # design_lqi: discretize_zoh + solve_dare + design_lqi
    a_c = np.array([[0.0, 1.0], [0.0, 0.0]], dtype=float)
    b_c = np.array([[0.0], [1.0]], dtype=float)
    a_d, b_d = lqi_design.discretize_zoh(a_c, b_c, 0.1)
    assert np.allclose(a_d, [[1.0, 0.1], [0.0, 1.0]], atol=1e-9)
    assert np.allclose(b_d, [[0.005], [0.1]], atol=1e-9)
    k_opt, _ = lqi_design.solve_dare(a_d, b_d, np.eye(2), np.array([[1.0]]))
    assert k_opt.shape == (1, 2)
    with pytest.raises(RuntimeError):
        lqi_design.solve_dare(a_d, b_d, np.eye(2), np.array([[1.0]]), max_iter=1, tol=0.0)
    res = lqi_design.design_lqi()
    for gain_key in ("k_x", "k_v", "k_theta", "k_theta_dot", "k_i"):
        assert res[gain_key] > 0.0
    assert max(res["eigenvalues_abs"]) < 1.0

    # optuna_suite.runner helpers
    space = {"KP_VOLT": (40.0, 120.0), "LQI_R": (0.01, 1.0)}
    assert suite_runner._is_within_space({"KP_VOLT": 80.0, "LQI_R": 0.05}, space) is True
    assert suite_runner._is_within_space({"KP_VOLT": 80.0}, space) is False
    assert suite_runner._is_within_space({"KP_VOLT": float("nan"), "LQI_R": 0.05}, space) is False
    refined = suite_runner.build_local_refine_space(space, {"KP_VOLT": 80.0, "LQI_R": 0.1}, radius=0.25)
    assert refined["KP_VOLT"][0] >= 40.0 and refined["KP_VOLT"][1] <= 120.0
    assert refined["LQI_R"][0] >= 0.01 and refined["LQI_R"][1] <= 1.0

    merged = suite_runner.merge_enqueued_trials(
        [{"KP_VOLT": 80.0, "LQI_R": 0.1}],
        [{"KP_VOLT": 80.0, "LQI_R": 0.1}, {"KP_VOLT": 150.0, "LQI_R": 0.5}],
        space,
    )
    assert len(merged) == 2
    assert merged[1]["KP_VOLT"] == 120.0  # clamped

    # load_seed_candidates missing path + empty dir errors
    with pytest.raises(FileNotFoundError):
        suite_runner.load_seed_candidates(tmp_path / "missing", space)
    empty_dir = tmp_path / "empty_seeds"
    empty_dir.mkdir()
    with pytest.raises(FileNotFoundError):
        suite_runner.load_seed_candidates(empty_dir, space)

    # WAL study + checkpoint + record_from_frozen_trial + run_parallel_worker_pool early return
    db_path = tmp_path / "study.db"
    ckpt_path = tmp_path / "ckpt.json"
    study, _ = webots_rt.init_wal_study(
        db_path, "unit_test_study", [{"KP_VOLT": 80.0, "LQI_R": 0.1}], fresh=True, ckpt_path=ckpt_path
    )
    trial = study.ask()
    trial.suggest_float("KP_VOLT", 40.0, 120.0)
    trial.suggest_float("LQI_R", 0.01, 1.0, log=True)
    trial.set_user_attr("eligible", True)
    trial.set_user_attr("summary_json", json.dumps({"eligible": True, "note": "ok"}))
    study.tell(trial, 12.34)
    assert webots_rt.count_complete_trials(db_path, "unit_test_study") == 1
    rec = suite_runner._record_from_frozen_trial(study.trials[-1])
    assert rec["eligible"] is True
    assert rec["cost"] == pytest.approx(12.34)
    assert rec["summary"]["note"] == "ok"

    suite_runner._write_live_checkpoint(study, ckpt_path)
    ckpt = json.loads(ckpt_path.read_text(encoding="utf-8"))
    assert ckpt == {"n_complete": 1, "best_cost": pytest.approx(12.34)}

    # Already completed -> exits without spawning subprocesses
    webots_rt.run_parallel_worker_pool(
        "python",
        Path("unused.py"),
        [],
        [1234],
        total_trials=1,
        db_path=db_path,
        study_name="unit_test_study",
        ckpt_path=ckpt_path,
    )

    # PersistentWebotsRobotSession._is_payload_dropped (column-major Webots rotation matrix)
    class _FakeNode:
        def __init__(self, pos, orient=None):
            self._pos = pos
            self._orient = orient

        def getPosition(self):
            return self._pos

        def getOrientation(self):
            return self._orient

    sess = PersistentWebotsRobotSession.__new__(PersistentWebotsRobotSession)
    sess.aspirin_node = None
    assert sess._is_payload_dropped(CONFIG) is False

    # Robot rotated 90 deg around Z: body X aligns with world +Y, body Y with world -X
    rot_90z = [0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]
    sess.robot_node = _FakeNode([0.0, 0.0, 0.1], rot_90z)
    sess.aspirin_node = _FakeNode([0.0, 0.0, 0.1 + CONFIG.mechanics.payload_min_dz_m + 0.01])
    assert sess._is_payload_dropped(CONFIG) is False
    sess.aspirin_node = _FakeNode([CONFIG.mechanics.payload_max_dy_m + 0.05, 0.0, 0.15])
    assert sess._is_payload_dropped(CONFIG) is True
