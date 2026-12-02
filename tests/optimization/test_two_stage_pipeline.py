"""
Iki asamali Optuna optimizasyon boru hatti (`python_plant_sim.py`, `optimize_controllers.py`,
`optuna_registry.py` ve `run_optuna_pipeline.py`) ile `FUSION_PARAMS_FILE`, `TURN_PARAMS_FILE`,
`HOMING_PARAMS_FILE` ortam degiskeni gecersiz kilmalari icin birim ve entegrasyon testleri.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import sys
import tempfile
import unittest

import pytest

ROOT = Path(__file__).resolve().parents[2]
CTRL_DIR = ROOT / "analysis" / "controllers"
for _p in (str(ROOT), str(CTRL_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import analysis.controllers.optuna_suite as opt  # noqa: E402
import analysis.optuna_registry as reg  # noqa: E402
import analysis.run_optuna_pipeline as master_pipe  # noqa: E402
from python_plant_sim import FastPythonPlantEvaluator  # noqa: E402
from self_balancing_robot import (  # noqa: E402
    CONFIG,
    IRHomingController,
    PIDController,
    SensorFusion,
)


class TwoStagePipelineTests(unittest.TestCase):
    def _tempdir_path(self) -> Path:
        td = tempfile.TemporaryDirectory()
        self.addCleanup(td.cleanup)
        return Path(td.name)

    def test_env_param_overrides_validation(self) -> None:
        with pytest.MonkeyPatch.context() as mp:
            for k in ("FUSION_PARAMS_FILE", "TURN_PARAMS_FILE", "HOMING_PARAMS_FILE"):
                mp.delenv(k, raising=False)
            tmp = self._tempdir_path()

            # 1. FUSION_PARAMS_FILE
            f_ok = tmp / "fusion_ok.json"
            f_ok.write_text(
                json.dumps(
                    {
                        "kf_q_angle": 1.2e-5,
                        "kf_q_bias": 3.0e-7,
                        "kf_r_accel": 0.035,
                        "rate_ema_alpha": 0.65,
                    }
                ),
                encoding="utf-8",
            )
            mp.setenv("FUSION_PARAMS_FILE", str(f_ok))
            fus = SensorFusion.from_config(CONFIG)
            self.assertAlmostEqual(fus.kf_q_angle, 1.2e-5)
            self.assertAlmostEqual(fus.kf_q_bias, 3.0e-7)
            self.assertAlmostEqual(fus.kf_r_accel, 0.035)
            self.assertAlmostEqual(fus.rate_ema_alpha, 0.65)

            for bad in ({}, {"unknown": 0.5}, {"rate_ema_alpha": 1.5}, {"kf_r_accel": -0.1}, {"kf_q_angle": True}):
                f_bad = tmp / "fusion_bad.json"
                f_bad.write_text(json.dumps(bad), encoding="utf-8")
                mp.setenv("FUSION_PARAMS_FILE", str(f_bad))
                with self.assertRaises(ValueError):
                    SensorFusion.from_config(CONFIG)
            mp.delenv("FUSION_PARAMS_FILE", raising=False)

            # 2. TURN_PARAMS_FILE
            t_ok = tmp / "turn_ok.json"
            t_ok.write_text(
                json.dumps(
                    {
                        "kp_turn": 0.95,
                        "ki_turn": 4.5,
                        "kp_yaw_hold": 2.1,
                        "turn_friction_tanh_gain": 7.0,
                        "turn_damping_ke_ratio": 0.0,
                    }
                ),
                encoding="utf-8",
            )
            mp.setenv("TURN_PARAMS_FILE", str(t_ok))
            pid = PIDController(CONFIG)
            self.assertAlmostEqual(pid.KP_TURN, 0.95)
            self.assertAlmostEqual(pid.KI_TURN, 4.5)
            self.assertAlmostEqual(pid.kp_yaw_hold, 2.1)
            self.assertAlmostEqual(pid.turn_friction_tanh_gain, 7.0)
            self.assertAlmostEqual(pid.turn_damping_ke_ratio, 0.0)

            for bad in ({}, {"unknown": 1.0}, {"kp_turn": 0.0}, {"turn_damping_ke_ratio": -0.1}, {"ki_turn": True}):
                t_bad = tmp / "turn_bad.json"
                t_bad.write_text(json.dumps(bad), encoding="utf-8")
                mp.setenv("TURN_PARAMS_FILE", str(t_bad))
                with self.assertRaises(ValueError):
                    PIDController(CONFIG)
            mp.delenv("TURN_PARAMS_FILE", raising=False)

            # 3. HOMING_PARAMS_FILE
            h_ok = tmp / "homing_ok.json"
            h_ok.write_text(
                json.dumps(
                    {
                        "kp_ir_turn": 2.5,
                        "kp_bearing_turn": 2.0,
                        "cruise_speed_mps": 0.18,
                        "creep_speed_mps": 0.09,
                        "max_homing_turn_rate": 1.25,
                        "dock_align_tolerance_rad": 0.05,
                    }
                ),
                encoding="utf-8",
            )
            mp.setenv("HOMING_PARAMS_FILE", str(h_ok))
            hom = IRHomingController(CONFIG)
            self.assertAlmostEqual(hom.cfg.homing.kp_ir_turn, 2.5)
            self.assertAlmostEqual(hom.cfg.homing.cruise_speed_mps, 0.18)
            self.assertAlmostEqual(hom.cfg.homing.dock_align_tolerance_rad, 0.05)

            for bad in ({}, {"unknown": 1.0}, {"cruise_speed_mps": 0.0}, {"kp_ir_turn": False}):
                h_bad = tmp / "homing_bad.json"
                h_bad.write_text(json.dumps(bad), encoding="utf-8")
                mp.setenv("HOMING_PARAMS_FILE", str(h_bad))
                with self.assertRaises(ValueError):
                    IRHomingController(CONFIG)

    def test_fast_python_plant_baseline_eligibility_all_targets(self) -> None:
        for target in opt.TARGETS:
            include_trim = target in ("pid", "pid_dob")
            ev = FastPythonPlantEvaluator(target=target, seeds=(42,), fast=True)
            base_params = opt.baseline_trial_params(target, include_trim=include_trim)
            elig, cost, summary = ev(0, target, None, base_params)
            self.assertEqual(summary.get("backend"), "python")
            self.assertIn("per_scenario", summary)
            self.assertTrue(math.isfinite(cost) and cost > 0.0)
            self.assertTrue(
                elig,
                f"Baseline failed for target={target}: {summary.get('failed_reasons')}",
            )
            self.assertLess(
                cost,
                500.0,
                f"Unexpectedly high cost for target={target}: {cost}",
            )

    def test_fast_python_plant_full_scenarios_baseline_eligibility(self) -> None:
        for target in ("fusion", "dob", "pid", "lqi"):
            include_trim = target == "pid"
            ev = FastPythonPlantEvaluator(target=target, seeds=(42,), fast=False)
            base_params = opt.baseline_trial_params(target, include_trim=include_trim)
            elig, cost, summary = ev(0, target, None, base_params)
            self.assertTrue(
                elig,
                f"Full-scenario baseline failed for target={target}: {summary.get('failed_reasons')}",
            )
            self.assertLess(
                cost,
                15.0,
                f"Unexpectedly high full-scenario cost for target={target}: {cost}",
            )

    def test_backend_python_generates_top_candidates_and_stage2_handoff(self) -> None:
        tmp = self._tempdir_path()
        s1_dir = tmp / "stage1"
        s1_report = opt.run_optimization(
            target="dob",
            out_dir=s1_dir,
            trials=5,
            seeds=(42,),
            fast=True,
            backend="python",
        )
        self.assertEqual(s1_report["backend"], "python")
        self.assertEqual(s1_report["trials_completed"], 5)
        self.assertGreater(s1_report["eligible_trials"], 0)
        self.assertFalse(s1_report["source_files_modified"])
        for fname in ("trials.json", "best_params.json", "top_candidates.json", "report.json"):
            self.assertTrue((s1_dir / fname).is_file(), f"Missing {fname}")

        top_data = json.loads((s1_dir / "top_candidates.json").read_text(encoding="utf-8"))
        self.assertGreaterEqual(len(top_data["candidates"]), 1)

        # Stage-2 handoff with full space + --seed-from
        seen_s2: list[tuple[int, dict[str, float]]] = []

        def fake_webots_eval(
            trial_number: int,
            target: str,
            base_controller: str | None,
            params: dict[str, float],
        ) -> tuple[bool, float, dict[str, object]]:
            seen_s2.append((trial_number, dict(params)))
            return True, 1.0 + 0.05 * trial_number, {"eligible": True}

        s2_dir = tmp / "stage2_full"
        opt.run_optimization(
            target="dob",
            out_dir=s2_dir,
            trials=4,
            seeds=(42,),
            fast=True,
            seed_from=s1_dir,
            seed_top_k=3,
            evaluator=fake_webots_eval,
        )
        # Trial 0 must stay SSOT baseline; Trial 1 must match Stage-1 rank 1
        baseline = opt.baseline_trial_params("dob")
        for k, v in baseline.items():
            self.assertAlmostEqual(seen_s2[0][1][k], v, places=6)
        s1_best_params = top_data["candidates"][0]["params"]
        if not all(
            math.isclose(s1_best_params[k], baseline[k], rel_tol=1e-3) for k in baseline
        ):
            for k, v in s1_best_params.items():
                self.assertAlmostEqual(seen_s2[1][1][k], v, places=6)

        # Stage-2 handoff with --local-refine
        s2_ref_dir = tmp / "stage2_refine"
        ref_report = opt.run_optimization(
            target="dob",
            out_dir=s2_ref_dir,
            trials=3,
            seeds=(42,),
            fast=True,
            seed_from=s1_dir,
            seed_top_k=2,
            local_refine=True,
            refine_radius=0.35,
            evaluator=fake_webots_eval,
        )
        self.assertTrue(ref_report["local_refine"])
        global_space = opt.get_search_space("dob")
        refined_space = ref_report["search_space"]
        for k, (r_lo, r_hi) in refined_space.items():
            g_lo, g_hi = global_space[k]
            self.assertGreaterEqual(r_lo, g_lo - 1e-12)
            self.assertLessEqual(r_hi, g_hi + 1e-12)
            self.assertLessEqual(r_lo, s1_best_params[k] + 1e-12)
            self.assertGreaterEqual(r_hi, s1_best_params[k] - 1e-12)

    def test_optuna_registry_contract_and_schema_v2(self) -> None:
        from analysis.controllers.optuna_utils import recommended_total_trials

        self.assertEqual(reg.STUDY_ORDER, ("fusion", "pid", "lqi", "dob", "turning", "homing"))
        for key in reg.ALL_STUDY_KEYS:
            spec = reg.get_study_spec(key)
            dim = len(spec.search_space)
            self.assertEqual(spec.default_presweep_trials, 60 * dim)
            self.assertEqual(spec.default_webots_trials, 30 * dim)
            self.assertEqual(recommended_total_trials(dim), 30 * dim)
        spec_pid = reg.get_study_spec("pid")
        self.assertIn("canonical", str(spec_pid.presweep_json))
        self.assertNotIn("canonical_hw", str(spec_pid.presweep_json))
        self.assertTrue(spec_pid.presweep_json.name.endswith("pid_python_presweep.json"))
        self.assertEqual(spec_pid.default_port, 1420)
        self.assertEqual(reg.get_study_spec("homing").default_port, 1445)
        self.assertEqual(reg.get_study_spec("pid_dob").default_port, 1455)
        with self.assertRaises(KeyError):
            reg.get_study_spec("nonexistent_study")

        space = {"a": (1.0, 10.0), "q": (1e-6, 1e-2)}
        self.assertIsNone(reg.normalize_params({"a": 2.0}, space))
        self.assertIsNone(reg.normalize_params({"a": True, "q": 1e-4}, space))
        clipped = reg.normalize_params({"a": 50.0, "q": 1e-4}, space)
        self.assertEqual(clipped, {"a": 10.0, "q": 1e-4})

        # Log10-space distinctness check
        c0 = {"a": 5.0, "q": 1e-5}
        c_near = {"a": 5.0, "q": 1.01e-5}
        c_far = {"a": 5.0, "q": 1e-3}
        self.assertFalse(
            reg.is_distinct_candidate(c_near, [c0], space, log_scale_keys=frozenset({"q"}), min_norm_dist=0.05)
        )
        self.assertTrue(
            reg.is_distinct_candidate(c_far, [c0], space, log_scale_keys=frozenset({"q"}), min_norm_dist=0.05)
        )

        tmp = self._tempdir_path()
        presweep_path = tmp / "fusion" / "fusion_python_presweep.json"
        f_space = opt.get_search_space("fusion")
        f_base = opt.baseline_trial_params("fusion")
        f_best = {**f_base, "kf_r_accel": 0.04}
        saved = reg.save_presweep_result(
            "fusion",
            search_space=f_space,
            n_trials=12,
            best_trial_number=7,
            baseline_cost=10.0,
            best_cost=6.5,
            baseline_params=f_base,
            best_params=f_best,
            top_k_params=[f_best, {**f_base, "kf_r_accel": 0.08}],
            log_scale_keys=opt.LOG_SCALE_PARAMS,
            out_path=presweep_path,
        )
        data = json.loads(saved.read_text(encoding="utf-8"))
        self.assertEqual(data["schema_version"], "2.0")
        self.assertEqual(data["stage"], "python_presweep")
        self.assertTrue(data["accepted"])
        self.assertGreaterEqual(len(data["top_k_params"]), 2)

        enqueued, meta = reg.build_webots_enqueued_trials(
            "fusion",
            f_base,
            search_space=f_space,
            max_presweep=3,
            presweep_path=presweep_path,
            log_scale_keys=opt.LOG_SCALE_PARAMS,
        )
        self.assertEqual(meta["presweep_source"], str(presweep_path))
        self.assertGreaterEqual(meta["n_presweep_enqueued"], 1)
        self.assertAlmostEqual(enqueued[0]["kf_r_accel"], f_base["kf_r_accel"])
        self.assertAlmostEqual(enqueued[1]["kf_r_accel"], 0.04)

    def test_master_run_optuna_pipeline_auto_discovery_and_dry_run(self) -> None:
        self.assertEqual(master_pipe.resolve_study_keys(None), list(reg.STUDY_ORDER))
        self.assertEqual(master_pipe.resolve_study_keys(["pid,fusion", "pid"]), ["pid", "fusion"])
        self.assertEqual(master_pipe.resolve_study_keys(["all"]), list(reg.STUDY_ORDER))

        tmp = self._tempdir_path()
        # Dry run produces no files and returns []
        self.assertEqual(
            master_pipe.run_pipeline(stage="all", studies=["pid,fusion"], dry_run=True, out_dir=tmp / "dry"),
            [],
        )

        # Stage 1 (presweep) -> Stage 2 (webots) with canonical auto-discovery inside out_dir
        seen_cmds: list[list[str]] = []

        def fake_subprocess_runner(cmd: list[str], cwd: Path, env: dict[str, str]) -> int:
            seen_cmds.append(list(cmd))
            # Parse flags from cmd
            tgt = cmd[cmd.index("--target") + 1]
            backend = cmd[cmd.index("--backend") + 1]
            out_d = Path(cmd[cmd.index("--out-dir") + 1])
            p_json = Path(cmd[cmd.index("--presweep-json") + 1])
            if backend == "python":
                opt.run_optimization(
                    target=tgt,
                    out_dir=out_d,
                    trials=3,
                    seeds=(42,),
                    fast=True,
                    backend="python",
                    presweep_json=p_json,
                )
            else:
                w_json = Path(cmd[cmd.index("--webots-results-json") + 1])
                opt.run_optimization(
                    target=tgt,
                    out_dir=out_d,
                    trials=3,
                    seeds=(42,),
                    fast=True,
                    presweep_json=p_json,
                    webots_results_json=w_json,
                    evaluator=FastPythonPlantEvaluator(target=tgt, seeds=(42,), fast=True),
                )
            return 0

        canon_tmp = tmp / "canonical_test"
        s1_rows = master_pipe.run_pipeline(
            stage="presweep",
            studies=["dob"],
            presweep_trials=3,
            fast=True,
            out_dir=canon_tmp,
            runner=fake_subprocess_runner,
        )
        self.assertEqual(len(s1_rows), 1)
        presweep_file = canon_tmp / "dob" / "dob_python_presweep.json"
        self.assertTrue(presweep_file.is_file())

        # Separate stage="webots" invocation automatically picks up canon_tmp/dob/dob_python_presweep.json
        s2_rows = master_pipe.run_pipeline(
            stage="webots",
            studies=["dob"],
            webots_trials=3,
            workers=2,
            fast=True,
            out_dir=canon_tmp,
            runner=fake_subprocess_runner,
        )
        self.assertEqual(len(s2_rows), 1)
        webots_file = canon_tmp / "dob" / "dob_webots_optuna_results.json"
        self.assertTrue(webots_file.is_file())
        self.assertIsNotNone(s2_rows[0]["presweep_best"])
        self.assertIsNotNone(s2_rows[0]["webots_best"])
        self.assertTrue((canon_tmp / "pipeline_summary.json").is_file())
        self.assertTrue((canon_tmp / "pipeline_summary.md").is_file())
        w_data = json.loads(webots_file.read_text(encoding="utf-8"))
        self.assertEqual(w_data["schema_version"], "2.0")
        self.assertEqual(w_data["stage"], "webots_optuna")
        self.assertFalse(w_data["source_files_modified"])


if __name__ == "__main__":
    unittest.main()
