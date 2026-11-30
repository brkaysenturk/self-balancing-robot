"""
Birlesik Optuna kontrolcu optimizasyon paketi (`analysis/controllers/optuna_suite/` ve
`optimize_controllers.py`), `DOB_PARAMS_FILE` ve `PID_TRIM_GAIN` icin birim testleri.
"""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

import pytest

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import analysis.controllers.optimize_controllers as opt_cli  # noqa: E402
from analysis.controllers.optuna_suite import (  # noqa: E402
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
import analysis.controllers.optuna_suite.runtime_builders as runtime_builders  # noqa: E402
from self_balancing_robot import CONFIG, DisturbanceObserver, LQIController, PIDController  # noqa: E402


class UnifiedOptimizerUnitTests(unittest.TestCase):
    def _clean_env(self) -> dict[str, str]:
        env = os.environ.copy()
        for key in ("PID_PARAMS_FILE", "PID_TRIM_GAIN", "LQI_GAINS_FILE", "DOB_PARAMS_FILE"):
            env.pop(key, None)
        return env

    def test_dob_params_file_valid_and_invalid(self) -> None:
        with pytest.MonkeyPatch.context() as mp:
            for key in ("DOB_PARAMS_FILE", "PID_PARAMS_FILE", "LQI_GAINS_FILE", "PID_TRIM_GAIN"):
                mp.delenv(key, raising=False)

            tmp = Path(self._tempdir_path())
            valid_file = tmp / "dob_valid.json"
            valid_file.write_text(
                json.dumps(
                    {
                        "omega": 2.6,
                        "q_omega": 5.5,
                        "max_slew_rad_s": 0.045,
                        "max_angle_rad": 0.055,
                    }
                ),
                encoding="utf-8",
            )
            mp.setenv("DOB_PARAMS_FILE", str(valid_file))
            dob = DisturbanceObserver()
            self.assertAlmostEqual(dob.omega, 2.6)
            self.assertAlmostEqual(dob.q_omega, 5.5)
            self.assertAlmostEqual(dob.max_slew_rad_s, 0.045)
            self.assertAlmostEqual(dob.max_angle_rad, 0.055)

            for bad_payload in (
                {},
                {"unknown_param": 1.0},
                {"omega": True},
                {"omega": 0.0},
                {"q_omega": -1.5},
                {"max_slew_rad_s": float("nan")},
                {"max_angle_rad": float("inf")},
            ):
                bad_file = tmp / "dob_bad.json"
                bad_file.write_text(json.dumps(bad_payload), encoding="utf-8")
                mp.setenv("DOB_PARAMS_FILE", str(bad_file))
                with self.assertRaises(ValueError):
                    DisturbanceObserver()

    def test_pid_trim_gain_override_and_validation(self) -> None:
        with pytest.MonkeyPatch.context() as mp:
            for key in ("DOB_PARAMS_FILE", "PID_PARAMS_FILE", "LQI_GAINS_FILE", "PID_TRIM_GAIN"):
                mp.delenv(key, raising=False)

            tmp = Path(self._tempdir_path())
            pid_file = tmp / "pid_6.json"
            pid_file.write_text(
                json.dumps(baseline_trial_params("pid", include_trim=False)),
                encoding="utf-8",
            )
            mp.setenv("PID_PARAMS_FILE", str(pid_file))
            mp.setenv("PID_TRIM_GAIN", "0.24")
            pid = PIDController()
            self.assertAlmostEqual(pid.KI_VEL_TRIM, 0.24)

            mp.setenv("PID_TRIM_GAIN", "0.0")
            pid_zero = PIDController()
            self.assertAlmostEqual(pid_zero.KI_VEL_TRIM, 0.0)

            for bad_trim in ("-0.01", "nan", "inf", "abc"):
                mp.setenv("PID_TRIM_GAIN", bad_trim)
                with self.assertRaises(ValueError):
                    PIDController()

    def test_score_run_bundle_eligibility_and_monotonicity(self) -> None:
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
        self.assertTrue(eligible_clean)
        self.assertTrue(summary_clean["eligible"])

        worse_item = dict(base_item)
        worse_item["pitch_rms_deg"] = 0.8
        worse_item["tail_rms_speed"] = 0.015
        eligible_worse, cost_worse, _ = score_run_bundle(
            {"42_push": worse_item, "42_driving": dict(base_item)}
        )
        self.assertTrue(eligible_worse)
        self.assertGreater(cost_worse, cost_clean)

        for field, bad_val in (
            ("box_dropped", True),
            ("peak_pitch_deg", 15.1),
            ("slip_over_005_fraction", 0.08),
            ("failure", "robot_tipped"),
        ):
            bad_item = dict(base_item)
            bad_item[field] = bad_val
            elig, cost_bad, _ = score_run_bundle({"42_push": bad_item})
            self.assertFalse(elig)
            self.assertGreaterEqual(cost_bad, 1e6)

        homing_fail = dict(base_item, homing_required=True, homing_docked=False)
        elig_homing, cost_homing, _ = score_run_bundle({"42_homing": homing_fail})
        self.assertFalse(elig_homing)
        self.assertGreaterEqual(cost_homing, 1e6)

        # Erken durdurma (early_stop) tekilligi: 2/5 gecen her zaman 1/5 ve 0/5 gecenden iyi puanlanmalidir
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
        self.assertLess(cost_2_of_5, cost_1_of_5)
        self.assertLess(cost_1_of_5, cost_0_of_5)

        with self.assertRaises(ValueError):
            score_run_bundle({})

        for nan_field in ("pitch_est_err_rms_deg", "turn_err_rms", "homing_final_yaw_deg"):
            nan_item = dict(base_item)
            nan_item[nan_field] = float("nan")
            elig_nan, cost_nan, sum_nan = score_run_bundle(
                {"42_nan": nan_item},
                scoring_profile="fusion",
            )
            self.assertFalse(elig_nan)
            self.assertGreaterEqual(cost_nan, 1e6)
            self.assertIn("42_nan:non_finite", sum_nan["failed_reasons"])

    def test_materialize_controller_files_lqi_and_lqi_dob(self) -> None:
        tmp = Path(self._tempdir_path())
        lqi_params = baseline_trial_params("lqi")
        env_lqi, meta_lqi = materialize_controller_files(
            target="lqi",
            base_controller="lqi",
            params=lqi_params,
            run_dir=tmp / "mat_lqi",
        )
        self.assertEqual(env_lqi["ROBOT_CONTROLLER"], "lqi")
        self.assertEqual(env_lqi["ROBOT_ENABLE_DOB"], "0")
        self.assertIn("LQI_GAINS_FILE", env_lqi)
        self.assertNotIn("DOB_PARAMS_FILE", env_lqi)
        self.assertEqual(meta_lqi["lqi_design"]["mode"], "direct_gains")
        self.assertTrue(math.isfinite(meta_lqi["lqi_design"]["spectral_radius"]))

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
            run_dir=tmp / "mat_lqi_dare",
        )
        self.assertEqual(meta_dare["lqi_design"]["mode"], "dare")
        self.assertLess(meta_dare["lqi_design"]["spectral_radius"], 1.0)

        lqi_dob_params = baseline_trial_params("lqi_dob")
        lqi_dob_params["dob_omega"] = 2.4
        env_ld, _ = materialize_controller_files(
            target="lqi_dob",
            base_controller=None,
            params=lqi_dob_params,
            run_dir=tmp / "mat_lqi_dob",
        )
        self.assertEqual(env_ld["ROBOT_CONTROLLER"], "lqi")
        self.assertEqual(env_ld["ROBOT_ENABLE_DOB"], "1")
        self.assertTrue(Path(env_ld["LQI_GAINS_FILE"]).is_file())
        self.assertTrue(Path(env_ld["DOB_PARAMS_FILE"]).is_file())

        with patch.dict(os.environ, env_ld, clear=False):
            ctrl = LQIController()
            self.assertAlmostEqual(ctrl.dob.omega, 2.4)
            self.assertGreater(ctrl.k_theta, 0.0)

        pid_dob_params = baseline_trial_params("pid_dob", include_trim=True)
        pid_dob_params["dob_q_omega"] = 5.0
        env_pd, _ = materialize_controller_files(
            target="pid_dob",
            base_controller="pid",
            params=pid_dob_params,
            run_dir=tmp / "mat_pid_dob",
        )
        with patch.dict(os.environ, env_pd, clear=False):
            pid_ctrl = PIDController()
            self.assertAlmostEqual(pid_ctrl.dob.q_omega, 5.0)
            self.assertAlmostEqual(pid_ctrl.KI_VEL_TRIM, pid_dob_params["KI_VEL_TRIM"])

        with self.assertRaises(ValueError):
            resolve_base_controller("pid", "lqi")
        self.assertEqual(resolve_base_controller("fusion"), "both")
        with self.assertRaises(ValueError):
            resolve_base_controller("turning", "both")

        with patch.object(runtime_builders, "design_lqi", side_effect=RuntimeError("DARE yakinsamadi")):
            with self.assertRaises(ValueError):
                materialize_controller_files(
                    target="lqi",
                    base_controller="lqi",
                    params=dare_params,
                    run_dir=tmp / "mat_lqi_nonconv",
                )

    def test_run_optimization_end_to_end_with_mocked_evaluator_and_stop(self) -> None:
        tmp = Path(self._tempdir_path()) / "opt_run"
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
                run_dir=tmp / f"trial_{trial_number:04d}",
            )
            if trial_number == 0:
                cost = 5.0
            else:
                cost = 3.0 + abs(params["dob_omega"] - 2.0) * 0.1
            return True, cost, {"eligible": True, "cost": cost, "controller_meta": meta}

        report = run_optimization(
            target="lqi_dob",
            out_dir=tmp,
            trials=4,
            seeds=(42,),
            fast=True,
            evaluator=fake_evaluator,
        )

        self.assertEqual(report["trials_completed"], 4)
        self.assertEqual(report["eligible_trials"], 4)
        self.assertFalse(report["source_files_modified"])
        self.assertEqual(seen_trials[0][0], 0)
        baseline = baseline_trial_params("lqi_dob")
        for key, expected_val in baseline.items():
            self.assertAlmostEqual(seen_trials[0][1][key], expected_val)

        self.assertGreater(report["improvement_pct"], 0.0)
        for name in ("trials.json", "best_params.json", "report.json"):
            self.assertTrue((tmp / name).is_file())

        best_json = json.loads((tmp / "best_params.json").read_text(encoding="utf-8"))
        self.assertTrue(best_json["found_eligible"])
        self.assertEqual(best_json["target"], "lqi_dob")

        stop_dir = Path(self._tempdir_path()) / "opt_stop"
        stop_dir.mkdir(parents=True, exist_ok=True)
        (stop_dir / "STOP").write_text("stop", encoding="utf-8")
        stopped_report = run_optimization(
            target="dob",
            base_controller="pid",
            out_dir=stop_dir,
            trials=3,
            evaluator=fake_evaluator,
        )
        self.assertEqual(stopped_report["trials_completed"], 0)

    def test_parse_and_measure_trace_calculates_motor_and_tail_metrics(self) -> None:
        import csv

        tmp = Path(self._tempdir_path())
        csv_path = tmp / "evaluation.csv"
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
        self.assertNotIn("failure", metrics)
        self.assertAlmostEqual(metrics["peak_pitch_deg"], 0.25)
        self.assertGreater(metrics["batt_current_rms"], 0.0)
        elig, cost, _ = score_run_bundle({"42_push": metrics})
        self.assertTrue(elig)
        self.assertGreater(cost, 0.0)

    def test_suite_bugfixes_and_cli_parsing(self) -> None:
        from analysis.controllers.optuna_suite.scenarios import ROOT as SUITE_ROOT

        self.assertTrue((SUITE_ROOT / "self_balancing_robot").is_dir())
        self.assertIn("driving", FUSION_SCENARIOS)
        self.assertIn("tilt_pos10", FUSION_SCENARIOS)
        self.assertIn("tilt_pos10", DEFAULT_SCENARIOS)
        self.assertIn("tilt_neg10", DEFAULT_SCENARIOS)

        self.assertFalse(should_early_stop({"peak_pitch_deg": 17.0}, "tilt_pos10", 0))
        self.assertFalse(should_early_stop({"peak_pitch_deg": 17.0}, "tilt_pos10", 1))
        self.assertTrue(should_early_stop({"peak_pitch_deg": 18.5}, "tilt_pos10", 1))
        self.assertTrue(should_early_stop({"peak_pitch_deg": 16.0}, "push", 1))
        self.assertTrue(should_early_stop({"failure": "robot_tipped"}, "push", 2))

        low_v_motor = build_motor_model(CONFIG, v_battery=10.5)
        self.assertAlmostEqual(low_v_motor.v_battery, 10.5)
        self.assertAlmostEqual(low_v_motor.r_armature, CONFIG.motor.r_armature)
        self.assertAlmostEqual(low_v_motor.gear_ratio, CONFIG.motor.gear_ratio)
        self.assertAlmostEqual(low_v_motor.coulomb_friction, CONFIG.motor.coulomb_friction)

        ns = opt_cli.parse_args(["--target", "pid", "--workers", "2"])
        self.assertEqual(ns.target, "pid")
        self.assertEqual(ns.workers, 2)

        from analysis.controllers.python_plant_sim import FastPythonPlantEvaluator

        ev_fus = FastPythonPlantEvaluator(target="fusion", seeds=(42,), fast=True)
        _, _, summary_fus = ev_fus(0, "fusion", "both", baseline_trial_params("fusion"))
        self.assertIn("seed_42_pid_driving", summary_fus["per_scenario"])
        self.assertIn("seed_42_lqi_driving", summary_fus["per_scenario"])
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
        self.assertLess(pid_imu_metrics["pitch_est_err_rms_deg"], 0.5)
        self.assertLess(lqi_imu_metrics["pitch_est_err_rms_deg"], 0.5)

    def _tempdir_path(self) -> str:
        import tempfile

        td = tempfile.TemporaryDirectory()
        self.addCleanup(td.cleanup)
        return td.name


if __name__ == "__main__":
    unittest.main()
