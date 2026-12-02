"""Optuna TPE calisma yurutucusu, tohum yonetimi, ara kayit (checkpoint) ve rapor uretimi."""

from __future__ import annotations

import json
import math
from pathlib import Path
import sys
import time
from typing import Any, Callable

import optuna

from analysis.controllers.optuna_suite.runtime_builders import materialize_controller_files
from analysis.controllers.optuna_suite.scenarios import (
    LOG_SCALE_PARAMS,
    ROOT,
    baseline_trial_params,
    get_search_space,
    resolve_base_controller,
)
from analysis.controllers.optuna_suite.webots_evaluator import PersistentWebotsRobotSession
from analysis.controllers.optuna_utils import (
    recommended_startup_trials,
    recommended_total_trials,
)
from analysis.controllers.webots_optuna_runtime import (
    atomic_write_json,
    init_wal_study,
    make_rdb_storage,
    run_locked_ask_tell_optimize,
    run_parallel_worker_pool,
)
from analysis.optuna_registry import (
    build_webots_enqueued_trials,
    is_distinct_candidate,
    load_presweep_candidates,
    save_presweep_result,
    save_webots_result,
)

CLI_SCRIPT = ROOT / "analysis" / "controllers" / "optimize_controllers.py"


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
    """Asama-1 ciktisindan tohum adaylarini yukler."""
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


def _run_inprocess_study(
    *,
    evaluator: Callable[[int, str, str | None, dict[str, float]], tuple[bool, float, dict[str, Any]]],
    target: str,
    resolved_base: str,
    out_dir: Path,
    n_trials: int,
    n_startup: int,
    optuna_seed: int,
    search_space: dict[str, tuple[float, float]],
    enqueued_trials: list[dict[str, float]],
    show_python_progress: bool,
) -> list[dict[str, Any]]:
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
        eligible, cost, summary = evaluator(trial.number, target, resolved_base, params)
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
        if show_python_progress:
            status = "OK" if eligible else "FAIL"
            if trial.number == 0 or (trial.number + 1) % 20 == 0 or trial.number + 1 == n_trials:
                print(
                    f"[PY | Trial {trial.number:03d}/{n_trials - 1:03d}] "
                    f"target={target} ({resolved_base}) status={status} cost={cost:.4f}",
                    flush=True,
                )
    return trial_records


def _run_worker_process(
    *,
    target: str,
    resolved_base: str,
    out_dir: Path,
    db_path: Path,
    lock_path: Path,
    ckpt_path: Path,
    study_name: str,
    k_trials: int,
    n_startup: int,
    optuna_seed: int,
    port: int,
    seeds: tuple[int, ...],
    fast: bool,
    include_homing: bool,
    search_space: dict[str, tuple[float, float]],
) -> dict[str, Any]:
    sampler = optuna.samplers.TPESampler(
        seed=optuna_seed + int(port),
        n_startup_trials=n_startup,
        multivariate=True,
        constant_liar=True,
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


def _run_coordinator_study(
    *,
    target: str,
    base_controller: str | None,
    resolved_base: str,
    out_dir: Path,
    db_path: Path,
    ckpt_path: Path,
    study_name: str,
    n_trials: int,
    n_startup: int,
    optuna_seed: int,
    workers: int,
    port: int,
    fresh: bool,
    seeds: tuple[int, ...],
    include_trim: bool,
    include_homing: bool,
    fast: bool,
    seed_from: Path | None,
    seed_top_k: int,
    local_refine: bool,
    refine_radius: float,
    presweep_json: Path | None,
    webots_results_json: Path | None,
    search_space: dict[str, tuple[float, float]],
    enqueued_trials: list[dict[str, float]],
) -> None:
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
            worker_script=CLI_SCRIPT,
            common_args=common_args,
            ports=ports,
            total_trials=n_trials,
            db_path=db_path,
            study_name=study_name,
            ckpt_path=ckpt_path,
            progress_label=f"{target.upper()}:{resolved_base.upper()}",
        )
        return

    existing_done = sum(
        1 for t in study.trials if t.state == optuna.trial.TrialState.COMPLETE
    )
    remaining = max(0, n_trials - existing_done)
    if remaining <= 0:
        return

    study.sampler = optuna.samplers.TPESampler(
        seed=optuna_seed,
        n_startup_trials=n_startup,
        multivariate=True,
    )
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
            eligible, cost, summary = session(trial.number, target, resolved_base, params)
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
    global_space = get_search_space(target, include_trim=include_trim)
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
            max(recommended_total_trials(n_dim), 60 * n_dim)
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

    active_evaluator = evaluator
    effective_backend = "custom" if evaluator is not None else backend
    if active_evaluator is None and backend == "python":
        from analysis.controllers.python_plant_sim import FastPythonPlantEvaluator

        active_evaluator = FastPythonPlantEvaluator(
            target=target,
            seeds=seeds,
            fast=fast,
            include_homing=include_homing,
        )

    if active_evaluator is not None:
        trial_records = _run_inprocess_study(
            evaluator=active_evaluator,
            target=target,
            resolved_base=resolved_base,
            out_dir=out_dir,
            n_trials=n_trials,
            n_startup=n_startup,
            optuna_seed=optuna_seed,
            search_space=search_space,
            enqueued_trials=enqueued_trials,
            show_python_progress=(backend == "python" and evaluator is None),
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

    if worker:
        k_trials = int(worker_trials if worker_trials is not None else n_trials)
        return _run_worker_process(
            target=target,
            resolved_base=resolved_base,
            out_dir=out_dir,
            db_path=db_path,
            lock_path=lock_path,
            ckpt_path=ckpt_path,
            study_name=study_name,
            k_trials=k_trials,
            n_startup=n_startup,
            optuna_seed=optuna_seed,
            port=port,
            seeds=seeds,
            fast=fast,
            include_homing=include_homing,
            search_space=search_space,
        )

    _run_coordinator_study(
        target=target,
        base_controller=base_controller,
        resolved_base=resolved_base,
        out_dir=out_dir,
        db_path=db_path,
        ckpt_path=ckpt_path,
        study_name=study_name,
        n_trials=n_trials,
        n_startup=n_startup,
        optuna_seed=optuna_seed,
        workers=workers,
        port=port,
        fresh=fresh,
        seeds=seeds,
        include_trim=include_trim,
        include_homing=include_homing,
        fast=fast,
        seed_from=seed_from,
        seed_top_k=seed_top_k,
        local_refine=local_refine,
        refine_radius=refine_radius,
        presweep_json=presweep_json,
        webots_results_json=webots_results_json,
        search_space=search_space,
        enqueued_trials=enqueued_trials,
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
