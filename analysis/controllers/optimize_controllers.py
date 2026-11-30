#!/usr/bin/env python3
"""
================================================================================
MODUL: BIRLESIK OPTUNA TPE KONTROLCU OPTIMIZASYON CLI (PID / LQI / DOB / FUSION)
================================================================================
Kaskad PID, Auto-LQI, Paylasilan Acisal-Momentum Bozucu Gozlemleyicisi (DOB),
Sensor Fuzyonu, Donus ve IR Yanasmanin Optuna TPE optimizasyonu icin CLI giris
noktasidir. Cekirdek mantik `analysis/controllers/optuna_suite/` altindadir.

Guvenlik siniri: Bu betik kaynak kodlardaki (`config.py`, `lqi_gains.json`)
onayli kazanc degerlerini OTOMATIK OLARAK DEGISTIRMEZ; tum sonuclari
yalnizca `--out-dir` altina yazar.
================================================================================
"""

from __future__ import annotations

import argparse
from datetime import datetime
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from analysis.controllers.optuna_suite.runner import run_optimization  # noqa: E402
from analysis.controllers.optuna_suite.scenarios import TARGETS  # noqa: E402


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Unified Optuna TPE optimization suite for PID, Auto-LQI (DARE), DOB, "
            "Sensor Fusion, Turning, and IR Homing."
        )
    )
    parser.add_argument(
        "--target",
        choices=TARGETS,
        required=True,
        help="Optimization target: pid, lqi, dob, lqi_dob, pid_dob, fusion, turning, or homing.",
    )
    parser.add_argument(
        "--backend",
        choices=("webots", "python"),
        default="webots",
        help="Simulation backend: webots (physics twin) or python (fast Stage-1 nonlinear twin).",
    )
    parser.add_argument(
        "--base-controller",
        choices=("pid", "lqi", "both"),
        default=None,
        help="Base controller when optimizing dob/fusion/turning/homing ('both' for joint PID+LQI fusion).",
    )
    parser.add_argument(
        "--trials",
        type=int,
        default=0,
        help="Total Optuna trials (0 = auto scaled to dimension).",
    )
    parser.add_argument(
        "--seeds",
        type=int,
        nargs="+",
        default=[42],
        help="Simulation random seeds (default: 42).",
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
        help="Run shorter stress scenarios for quick iteration.",
    )
    parser.add_argument(
        "--optuna-seed",
        type=int,
        default=731,
        help="Optuna TPESampler seed (default: 731).",
    )
    parser.add_argument(
        "--workers",
        type=int,
        default=1,
        help="Number of persistent parallel Webots <extern> workers (default: 1).",
    )
    parser.add_argument(
        "--port",
        type=int,
        default=1420,
        help="Base Webots --port for <extern> workers (default: 1420).",
    )
    parser.add_argument(
        "--fresh",
        action="store_true",
        help="Reset any existing SQLite study in --out-dir and start fresh.",
    )
    parser.add_argument(
        "--seed-from",
        type=Path,
        default=None,
        help="Path to Stage-1 output dir or top_candidates.json/best_params.json to seed Stage-2.",
    )
    parser.add_argument(
        "--seed-top-k",
        type=int,
        default=4,
        help="Number of Stage-1 top candidates to enqueue after baseline (default: 4).",
    )
    parser.add_argument(
        "--local-refine",
        action="store_true",
        help="Narrow search space locally around the Stage-1 #1 candidate (or baseline).",
    )
    parser.add_argument(
        "--refine-radius",
        type=float,
        default=0.35,
        help="Relative half-width (linear fraction or log10 decades) for --local-refine (default: 0.35).",
    )
    parser.add_argument(
        "--presweep-json",
        type=Path,
        default=None,
        help="Path to write (python backend) or read (webots backend) schema-2.0 presweep JSON.",
    )
    parser.add_argument(
        "--webots-results-json",
        type=Path,
        default=None,
        help="Path to write schema-2.0 Webots summary JSON.",
    )
    parser.add_argument(
        "--worker",
        action="store_true",
        help=argparse.SUPPRESS,
    )
    parser.add_argument(
        "--worker-trials",
        type=int,
        default=None,
        help=argparse.SUPPRESS,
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
    out_dir = (args.out_dir or (ROOT / "logs" / "optuna" / f"{args.target}_{stamp}")).resolve()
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
        workers=args.workers,
        port=args.port,
        fresh=args.fresh,
        worker=args.worker,
        worker_trials=args.worker_trials,
        backend=args.backend,
        seed_from=args.seed_from,
        seed_top_k=args.seed_top_k,
        local_refine=args.local_refine,
        refine_radius=args.refine_radius,
        presweep_json=args.presweep_json,
        webots_results_json=args.webots_results_json,
    )
    if args.worker:
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(0)
    print(
        f"[DONE] target={report['target']} backend={report['backend']} "
        f"eligible={report['eligible_trials']}/{report['trials_completed']} "
        f"improvement={report['improvement_pct']:.2f}% -> {out_dir}"
    )
    if "controller" in sys.modules:
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(0)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
