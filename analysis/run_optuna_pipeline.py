#!/usr/bin/env python3
"""
================================================================================
MODUL: ANA 2-ASAMALI OPTUNA BORU HATTI ORKESTRATORU (PYTHON PRESWEEP -> WEBOTS)
================================================================================
Tum calismalar `analysis/optuna_registry.py` icinde tanimli 2-asamali akisi izler:
  1. Asama 1 (`presweep`): Hizli Python Optuna TPE kanonik arama uzayini tarar
     ve `self_balancing_robot/config.py` dosyasini degistirmeden
     `logs/optuna/canonical/` altina `<key>_python_presweep.json` yazar.
  2. Asama 2 (`webots`): Kalici paralel Webots Optuna TPE aktif tabani (Trial #0)
     ve Asama 1 on taramasinin en iyi adaylarini (Trial #1..K) sicak baslangic
     olarak yukler; tam gercekci arama uzayini korur (veya `--local-refine`
     ile yerel olarak daraltir).

Kullanim:
  python -B analysis/run_optuna_pipeline.py --dry-run
  python -B analysis/run_optuna_pipeline.py --stage all --study pid,fusion --workers 3
  python -B analysis/run_optuna_pipeline.py --stage presweep --study all
  python -B analysis/run_optuna_pipeline.py --stage webots --study all --workers 3
================================================================================
"""

from __future__ import annotations

import argparse
from datetime import datetime
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time
from typing import Any, Callable

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from analysis.optuna_registry import (  # noqa: E402
    ALL_STUDY_KEYS,
    CANONICAL_ROOT,
    STUDY_ORDER,
    StudySpec,
    _atomic_write_json,
    get_study_spec,
)

OPTIMIZE_SCRIPT = PROJECT_ROOT / "analysis" / "controllers" / "optimize_controllers.py"


def resolve_study_keys(raw_studies: list[str] | None) -> list[str]:
    """Parses `--study` arguments (supports 'all', comma-separated, or repeated flags)."""
    if not raw_studies:
        return list(STUDY_ORDER)
    tokens: list[str] = []
    for item in raw_studies:
        for part in item.split(","):
            tok = part.strip()
            if tok:
                tokens.append(tok)
    if not tokens or "all" in tokens:
        return list(STUDY_ORDER)
    ordered: list[str] = []
    seen: set[str] = set()
    for tok in tokens:
        get_study_spec(tok)
        if tok not in seen:
            ordered.append(tok)
            seen.add(tok)
    return ordered


def build_stage_commands(
    spec: StudySpec,
    *,
    stage: str,
    workers: int,
    presweep_trials: int | None,
    webots_trials: int | None,
    seeds: tuple[int, ...] = (42,),
    seed_top_k: int = 4,
    local_refine: bool = False,
    refine_radius: float = 0.35,
    fast: bool = False,
    fresh: bool = False,
) -> list[tuple[str, list[str]]]:
    """Builds ordered (stage_label, command_argv) steps for a single StudySpec."""
    cmds: list[tuple[str, list[str]]] = []
    p_trials = int(presweep_trials) if presweep_trials is not None else spec.default_presweep_trials
    w_trials = int(webots_trials) if webots_trials is not None else spec.default_webots_trials

    shared_flags: list[str] = ["--seeds", *[str(s) for s in seeds]]
    if spec.base_controller is not None:
        shared_flags.extend(["--base-controller", spec.base_controller])
    if spec.include_trim:
        shared_flags.append("--include-trim")
    if fast:
        shared_flags.append("--fast")

    if stage in ("presweep", "all"):
        cmds.append(
            (
                "presweep",
                [
                    sys.executable,
                    "-B",
                    str(OPTIMIZE_SCRIPT),
                    "--target",
                    spec.key,
                    "--backend",
                    "python",
                    "--trials",
                    str(p_trials),
                    "--optuna-seed",
                    str(spec.default_optuna_seed),
                    "--out-dir",
                    str(spec.presweep_dir),
                    "--presweep-json",
                    str(spec.presweep_json),
                    *shared_flags,
                ],
            )
        )

    if stage in ("webots", "all"):
        w_cmd = [
            sys.executable,
            "-B",
            str(OPTIMIZE_SCRIPT),
            "--target",
            spec.key,
            "--backend",
            "webots",
            "--trials",
            str(w_trials),
            "--workers",
            str(int(workers)),
            "--port",
            str(spec.default_port),
            "--optuna-seed",
            str(spec.default_optuna_seed + 100),
            "--out-dir",
            str(spec.webots_dir),
            "--presweep-json",
            str(spec.presweep_json),
            "--webots-results-json",
            str(spec.webots_json),
            "--seed-top-k",
            str(int(seed_top_k)),
            *shared_flags,
        ]
        if local_refine:
            w_cmd.extend(["--local-refine", "--refine-radius", str(float(refine_radius))])
        if fresh:
            w_cmd.append("--fresh")
        cmds.append(("webots", w_cmd))

    return cmds


def _read_cost_summary(path: Path) -> tuple[float | None, float | None]:
    if not path.exists():
        return None, None
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None, None
    base = data.get("baseline_cost", data.get("baseline_value"))
    best = data.get("best_cost", data.get("best_value"))
    base_f = float(base) if base is not None and math.isfinite(float(base)) else None
    best_f = float(best) if best is not None and math.isfinite(float(best)) else None
    return base_f, best_f


def print_dry_run_plan(
    specs: list[StudySpec],
    *,
    stage: str,
    workers: int,
    presweep_trials: int | None,
    webots_trials: int | None,
    seeds: tuple[int, ...],
    seed_top_k: int,
    local_refine: bool,
    refine_radius: float,
    fast: bool,
    fresh: bool,
) -> None:
    print("=" * 92)
    print(
        f"  OPTUNA 2-ASAMALI BORU HATTI PLANI (DRY-RUN) | STAGE={stage.upper()} | "
        f"CALISMA={len(specs)} | WORKERS={workers}"
    )
    print("=" * 92)
    for idx, spec in enumerate(specs, start=1):
        p_trials = presweep_trials if presweep_trials is not None else spec.default_presweep_trials
        w_trials = webots_trials if webots_trials is not None else spec.default_webots_trials
        dim = len(spec.search_space)
        print(f"\n[{idx}/{len(specs)}] {spec.key} - {spec.label} (dim={dim})")
        if stage in ("presweep", "all"):
            print(f"  Stage 1 (Python Presweep, N={p_trials}): {OPTIMIZE_SCRIPT.relative_to(PROJECT_ROOT)}")
            print(f"    -> Output JSON: {spec.presweep_json}")
        if stage in ("webots", "all"):
            print(f"  Stage 2 (Webots Optuna, N={w_trials}, port={spec.default_port}): {OPTIMIZE_SCRIPT.relative_to(PROJECT_ROOT)}")
            print(f"    <- Warm-Start : {spec.presweep_json}")
            print(f"    -> Output JSON: {spec.webots_json}")
        cmds = build_stage_commands(
            spec,
            stage=stage,
            workers=workers,
            presweep_trials=presweep_trials,
            webots_trials=webots_trials,
            seeds=seeds,
            seed_top_k=seed_top_k,
            local_refine=local_refine,
            refine_radius=refine_radius,
            fast=fast,
            fresh=fresh,
        )
        for st_name, cmd in cmds:
            print(f"    cmd[{st_name}]: {' '.join(cmd)}")
    print("\n" + "=" * 92)


def _build_markdown_summary(summary: dict[str, Any]) -> str:
    lines = [
        "# 2-Asamali Optuna Boru Hatti Ozeti",
        "",
        f"- Tarih/Saat: {summary['timestamp']}",
        f"- Stage: {summary['stage']} | Fast={summary['fast']} | Seeds={summary['seeds']}",
        f"- Webots Workers: {summary['workers']} | Seed Top-K: {summary['seed_top_k']} | "
        f"Local Refine: {summary['local_refine']}",
        f"- Kanonik Kok Dizin: {summary['root_dir']}",
        f"- Kaynak Dosyalar Degistirildi mi (`config.py`): {summary['source_files_modified']}",
        "",
        "| Calisma | Presweep Base | Presweep Best | Webots Base | Webots Best |",
        "| --- | ---: | ---: | ---: | ---: |",
    ]
    for row in summary["studies"]:
        pb = f"{row['presweep_base']:.4f}" if row["presweep_base"] is not None else "-"
        pbest = f"{row['presweep_best']:.4f}" if row["presweep_best"] is not None else "-"
        wb = f"{row['webots_base']:.4f}" if row["webots_base"] is not None else "-"
        wbest = f"{row['webots_best']:.4f}" if row["webots_best"] is not None else "-"
        lines.append(f"| {row['key']} | {pb} | {pbest} | {wb} | {wbest} |")
    lines.append("")
    return "\n".join(lines)


def run_pipeline(
    *,
    stage: str = "all",
    studies: list[str] | None = None,
    workers: int = 3,
    presweep_trials: int | None = None,
    webots_trials: int | None = None,
    seeds: tuple[int, ...] = (42,),
    seed_top_k: int = 4,
    local_refine: bool = False,
    refine_radius: float = 0.35,
    fast: bool = False,
    fresh: bool = False,
    dry_run: bool = False,
    out_dir: Path | None = None,
    runner: Callable[[list[str], Path, dict[str, str]], int] | None = None,
) -> list[dict[str, Any]]:
    """Runs Stage-1 (Python presweep) and/or Stage-2 (Webots Optuna) across selected studies."""
    study_keys = resolve_study_keys(studies)
    root_dir = Path(out_dir).resolve() if out_dir is not None else CANONICAL_ROOT
    specs = [get_study_spec(k, root_dir=root_dir) for k in study_keys]

    if dry_run:
        print_dry_run_plan(
            specs,
            stage=stage,
            workers=workers,
            presweep_trials=presweep_trials,
            webots_trials=webots_trials,
            seeds=seeds,
            seed_top_k=seed_top_k,
            local_refine=local_refine,
            refine_radius=refine_radius,
            fast=fast,
            fresh=fresh,
        )
        return []

    env = os.environ.copy()
    env["PYTHONDONTWRITEBYTECODE"] = "1"
    env["PYTHONUTF8"] = "1"
    root_dir.mkdir(parents=True, exist_ok=True)

    t_all0 = time.perf_counter()
    summary_rows: list[dict[str, Any]] = []

    print("=" * 92)
    print(
        f"  SISTEMATIK 2-ASAMALI OPTUNA BORU HATTI | STAGE={stage.upper()} | "
        f"CALISMA={len(specs)} | ROOT={root_dir}"
    )
    print("=" * 92, flush=True)

    for idx, spec in enumerate(specs, start=1):
        print(f"\n>>> [{idx}/{len(specs)}] {spec.key} ({spec.label}) baslatiliyor...", flush=True)
        cmds = build_stage_commands(
            spec,
            stage=stage,
            workers=workers,
            presweep_trials=presweep_trials,
            webots_trials=webots_trials,
            seeds=seeds,
            seed_top_k=seed_top_k,
            local_refine=local_refine,
            refine_radius=refine_radius,
            fast=fast,
            fresh=fresh,
        )
        for st_name, cmd in cmds:
            t0 = time.perf_counter()
            print(f"  -> [{spec.key}::{st_name}] calistiriliyor...", flush=True)
            if runner is not None:
                rc = int(runner(cmd, PROJECT_ROOT, env))
            else:
                res = subprocess.run(cmd, cwd=str(PROJECT_ROOT), env=env)
                rc = int(res.returncode)
            if rc != 0:
                raise RuntimeError(
                    f"Study '{spec.key}' stage '{st_name}' failed with exit code {rc}"
                )
            if st_name == "presweep" and not spec.presweep_json.exists():
                raise FileNotFoundError(
                    f"Stage 1 presweep completed without writing expected file: {spec.presweep_json}"
                )
            dur_min = (time.perf_counter() - t0) / 60.0
            print(f"  <- [{spec.key}::{st_name}] tamamlandi ({dur_min:.2f} dk)", flush=True)

        p_base, p_best = _read_cost_summary(spec.presweep_json)
        w_base, w_best = _read_cost_summary(spec.webots_json)
        summary_rows.append(
            {
                "key": spec.key,
                "presweep_base": p_base,
                "presweep_best": p_best,
                "webots_base": w_base,
                "webots_best": w_best,
                "presweep_json": str(spec.presweep_json),
                "webots_json": str(spec.webots_json),
            }
        )

    total_s = time.perf_counter() - t_all0
    total_min = total_s / 60.0
    print("\n" + "=" * 92)
    print(f"  BORU HATTI TAMAMLANDI! Toplam Sure: {total_min:.2f} dk")
    print("-" * 92)
    print(f"  {'Calisma':14s} | {'Presweep Base -> Best':26s} | {'Webots Base -> Best':26s}")
    print("-" * 92)
    for row in summary_rows:
        p_str = (
            f"{row['presweep_base']:.3f} -> {row['presweep_best']:.3f}"
            if row["presweep_base"] is not None and row["presweep_best"] is not None
            else "-"
        )
        w_str = (
            f"{row['webots_base']:.3f} -> {row['webots_best']:.3f}"
            if row["webots_base"] is not None and row["webots_best"] is not None
            else "-"
        )
        print(f"  {row['key']:14s} | {p_str:26s} | {w_str:26s}")
    print("=" * 92, flush=True)

    summary_payload = {
        "timestamp": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        "stage": stage,
        "root_dir": str(root_dir),
        "fast": bool(fast),
        "seeds": list(seeds),
        "workers": int(workers),
        "seed_top_k": int(seed_top_k),
        "local_refine": bool(local_refine),
        "refine_radius": float(refine_radius),
        "elapsed_seconds": float(total_s),
        "source_files_modified": False,
        "studies": summary_rows,
    }
    _atomic_write_json(root_dir / "pipeline_summary.json", summary_payload)
    (root_dir / "pipeline_summary.md").write_text(
        _build_markdown_summary(summary_payload), encoding="utf-8"
    )
    return summary_rows


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(
        description="Systematic 2-stage Optuna pipeline (Python presweep -> Webots Optuna)"
    )
    parser.add_argument(
        "--stage",
        choices=["presweep", "webots", "all"],
        default="all",
        help="Pipeline stage(s) to execute (default: all)",
    )
    parser.add_argument(
        "--study",
        action="append",
        default=None,
        help=(
            "Study key(s) (comma-separated or repeated), or 'all' (default: all). "
            f"Valid keys: {', '.join(ALL_STUDY_KEYS)}"
        ),
    )
    parser.add_argument("--workers", type=int, default=3, help="Parallel Webots workers per study (default: 3)")
    parser.add_argument("--presweep-trials", type=int, default=None, help="Override Stage-1 trial count")
    parser.add_argument("--webots-trials", type=int, default=None, help="Override Stage-2 Webots trial count")
    parser.add_argument("--seed-top-k", type=int, default=4, help="Stage-1 top-K warm-start count (default: 4)")
    parser.add_argument("--seeds", type=int, nargs="+", default=[42], help="Simulation random seeds (default: 42)")
    parser.add_argument("--local-refine", action="store_true", help="Narrow Stage-2 bounds around Stage-1 #1")
    parser.add_argument("--refine-radius", type=float, default=0.35, help="Local refinement radius (default: 0.35)")
    parser.add_argument("--fast", action="store_true", help="Use shorter stress scenarios")
    parser.add_argument("--fresh", action="store_true", help="Reset Webots SQLite DBs and start fresh")
    parser.add_argument("--dry-run", action="store_true", help="Print planned commands and handoff paths only")
    parser.add_argument("--out-dir", type=Path, default=None, help="Override canonical root directory")
    args = parser.parse_args(argv)

    run_pipeline(
        stage=args.stage,
        studies=args.study,
        workers=args.workers,
        presweep_trials=args.presweep_trials,
        webots_trials=args.webots_trials,
        seeds=tuple(args.seeds),
        seed_top_k=args.seed_top_k,
        local_refine=args.local_refine,
        refine_radius=args.refine_radius,
        fast=args.fast,
        fresh=args.fresh,
        dry_run=args.dry_run,
        out_dir=args.out_dir,
    )


if __name__ == "__main__":
    main()
