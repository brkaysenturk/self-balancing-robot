"""
Iki asamali Optuna optimizasyon boru hatti (`python_plant_sim.py`, `optimize_controllers.py`,
`optuna_registry.py` ve `run_optuna_pipeline.py`) icin birim ve entegrasyon testleri.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

import analysis.controllers.optuna_suite as opt
from analysis.controllers.python_plant_sim import FastPythonPlantEvaluator
import analysis.optuna_registry as reg
import analysis.run_optuna_pipeline as master_pipe


@pytest.mark.slow
@pytest.mark.integration
def test_fast_python_plant_baseline_eligibility_all_targets() -> None:
    for target in opt.TARGETS:
        include_trim = target in ("pid", "pid_dob")
        ev = FastPythonPlantEvaluator(target=target, seeds=(42,), fast=True)
        base_params = opt.baseline_trial_params(target, include_trim=include_trim)
        elig, cost, summary = ev(0, target, None, base_params)
        assert summary.get("backend") == "python"
        assert "per_scenario" in summary
        assert math.isfinite(cost) and cost > 0.0
        assert elig, f"Baseline failed for target={target}: {summary.get('failed_reasons')}"
        assert cost < 500.0, f"Unexpectedly high cost for target={target}: {cost}"


@pytest.mark.slow
@pytest.mark.integration
def test_fast_python_plant_full_scenarios_baseline_eligibility() -> None:
    for target in ("fusion", "dob", "pid", "lqi"):
        include_trim = target == "pid"
        ev = FastPythonPlantEvaluator(target=target, seeds=(42,), fast=False)
        base_params = opt.baseline_trial_params(target, include_trim=include_trim)
        elig, cost, summary = ev(0, target, None, base_params)
        assert elig, f"Full-scenario baseline failed for target={target}: {summary.get('failed_reasons')}"
        assert cost < 15.0, f"Unexpectedly high full-scenario cost for target={target}: {cost}"


@pytest.mark.slow
@pytest.mark.integration
def test_backend_python_generates_top_candidates_and_stage2_handoff(tmp_path: Path) -> None:
    s1_dir = tmp_path / "stage1"
    s1_report = opt.run_optimization(
        target="dob",
        out_dir=s1_dir,
        trials=5,
        seeds=(42,),
        fast=True,
        backend="python",
    )
    assert s1_report["backend"] == "python"
    assert s1_report["trials_completed"] == 5
    assert s1_report["eligible_trials"] > 0
    assert not s1_report["source_files_modified"]
    for fname in ("trials.json", "best_params.json", "top_candidates.json", "report.json"):
        assert (s1_dir / fname).is_file(), f"Missing {fname}"

    top_data = json.loads((s1_dir / "top_candidates.json").read_text(encoding="utf-8"))
    assert len(top_data["candidates"]) >= 1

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

    s2_dir = tmp_path / "stage2_full"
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
    baseline = opt.baseline_trial_params("dob")
    for k, v in baseline.items():
        assert seen_s2[0][1][k] == pytest.approx(v, abs=1e-6)
    s1_best_params = top_data["candidates"][0]["params"]
    if not all(
        math.isclose(s1_best_params[k], baseline[k], rel_tol=1e-3) for k in baseline
    ):
        for k, v in s1_best_params.items():
            assert seen_s2[1][1][k] == pytest.approx(v, abs=1e-6)

    # Stage-2 handoff with --local-refine
    s2_ref_dir = tmp_path / "stage2_refine"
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
    assert ref_report["local_refine"] is True
    global_space = opt.get_search_space("dob")
    refined_space = ref_report["search_space"]
    for k, (r_lo, r_hi) in refined_space.items():
        g_lo, g_hi = global_space[k]
        assert r_lo >= g_lo - 1e-12
        assert r_hi <= g_hi + 1e-12
        assert r_lo <= s1_best_params[k] + 1e-12
        assert r_hi >= s1_best_params[k] - 1e-12


def test_optuna_registry_contract_and_schema_v2(tmp_path: Path) -> None:
    from analysis.controllers.optuna_utils import recommended_total_trials

    assert reg.STUDY_ORDER == ("fusion", "pid", "lqi", "dob", "turning", "homing")
    for key in reg.ALL_STUDY_KEYS:
        spec = reg.get_study_spec(key)
        dim = len(spec.search_space)
        assert spec.default_presweep_trials == 60 * dim
        assert spec.default_webots_trials == 30 * dim
        assert recommended_total_trials(dim) == 30 * dim
    spec_pid = reg.get_study_spec("pid")
    assert "canonical" in str(spec_pid.presweep_json)
    assert "canonical_hw" not in str(spec_pid.presweep_json)
    assert spec_pid.presweep_json.name.endswith("pid_python_presweep.json")
    assert spec_pid.default_port == 1420
    assert reg.get_study_spec("homing").default_port == 1445
    assert reg.get_study_spec("pid_dob").default_port == 1455
    with pytest.raises(KeyError):
        reg.get_study_spec("nonexistent_study")

    space = {"a": (1.0, 10.0), "q": (1e-6, 1e-2)}
    assert reg.normalize_params({"a": 2.0}, space) is None
    assert reg.normalize_params({"a": True, "q": 1e-4}, space) is None
    clipped = reg.normalize_params({"a": 50.0, "q": 1e-4}, space)
    assert clipped == {"a": 10.0, "q": 1e-4}

    c0 = {"a": 5.0, "q": 1e-5}
    c_near = {"a": 5.0, "q": 1.01e-5}
    c_far = {"a": 5.0, "q": 1e-3}
    assert reg.is_distinct_candidate(c_near, [c0], space, log_scale_keys=frozenset({"q"}), min_norm_dist=0.05) is False
    assert reg.is_distinct_candidate(c_far, [c0], space, log_scale_keys=frozenset({"q"}), min_norm_dist=0.05) is True

    presweep_path = tmp_path / "fusion" / "fusion_python_presweep.json"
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
    assert data["schema_version"] == "2.0"
    assert data["stage"] == "python_presweep"
    assert data["accepted"] is True
    assert len(data["top_k_params"]) >= 2

    enqueued, meta = reg.build_webots_enqueued_trials(
        "fusion",
        f_base,
        search_space=f_space,
        max_presweep=3,
        presweep_path=presweep_path,
        log_scale_keys=opt.LOG_SCALE_PARAMS,
    )
    assert meta["presweep_source"] == str(presweep_path)
    assert meta["n_presweep_enqueued"] >= 1
    assert enqueued[0]["kf_r_accel"] == pytest.approx(f_base["kf_r_accel"])
    assert enqueued[1]["kf_r_accel"] == pytest.approx(0.04)


@pytest.mark.slow
@pytest.mark.integration
def test_master_run_optuna_pipeline_auto_discovery_and_dry_run(tmp_path: Path) -> None:
    assert master_pipe.resolve_study_keys(None) == list(reg.STUDY_ORDER)
    assert master_pipe.resolve_study_keys(["pid,fusion", "pid"]) == ["pid", "fusion"]
    assert master_pipe.resolve_study_keys(["all"]) == list(reg.STUDY_ORDER)

    assert master_pipe.run_pipeline(stage="all", studies=["pid,fusion"], dry_run=True, out_dir=tmp_path / "dry") == []

    seen_cmds: list[list[str]] = []

    def fake_subprocess_runner(cmd: list[str], cwd: Path, env: dict[str, str]) -> int:
        seen_cmds.append(list(cmd))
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

    canon_tmp = tmp_path / "canonical_test"
    s1_rows = master_pipe.run_pipeline(
        stage="presweep",
        studies=["dob"],
        presweep_trials=3,
        fast=True,
        out_dir=canon_tmp,
        runner=fake_subprocess_runner,
    )
    assert len(s1_rows) == 1
    presweep_file = canon_tmp / "dob" / "dob_python_presweep.json"
    assert presweep_file.is_file()

    s2_rows = master_pipe.run_pipeline(
        stage="webots",
        studies=["dob"],
        webots_trials=3,
        workers=2,
        fast=True,
        out_dir=canon_tmp,
        runner=fake_subprocess_runner,
    )
    assert len(s2_rows) == 1
    assert len(seen_cmds) == 2
    assert seen_cmds[0][seen_cmds[0].index("--backend") + 1] == "python"
    assert seen_cmds[1][seen_cmds[1].index("--backend") + 1] == "webots"
    assert seen_cmds[0][seen_cmds[0].index("--target") + 1] == "dob"
    assert seen_cmds[1][seen_cmds[1].index("--target") + 1] == "dob"

    webots_file = canon_tmp / "dob" / "dob_webots_optuna_results.json"
    assert webots_file.is_file()
    assert s2_rows[0]["presweep_best"] is not None
    assert s2_rows[0]["webots_best"] is not None
    assert (canon_tmp / "pipeline_summary.json").is_file()
    assert (canon_tmp / "pipeline_summary.md").is_file()
    w_data = json.loads(webots_file.read_text(encoding="utf-8"))
    assert w_data["schema_version"] == "2.0"
    assert w_data["stage"] == "webots_optuna"
    assert w_data["source_files_modified"] is False


def test_run_pipeline_validation_and_subprocess_errors(tmp_path: Path):
    with pytest.raises(KeyError):
        master_pipe.run_pipeline(stage="presweep", studies=["nonexistent_study"], out_dir=tmp_path)

    with pytest.raises(RuntimeError, match="failed with exit code 3"):
        master_pipe.run_pipeline(
            stage="presweep",
            studies=["pid"],
            presweep_trials=2,
            fast=True,
            out_dir=tmp_path / "fail_rc",
            runner=lambda _cmd, _cwd, _env: 3,
        )

    with pytest.raises(FileNotFoundError, match="without writing expected file"):
        master_pipe.run_pipeline(
            stage="presweep",
            studies=["pid"],
            presweep_trials=2,
            fast=True,
            out_dir=tmp_path / "missing_json",
            runner=lambda _cmd, _cwd, _env: 0,
        )
