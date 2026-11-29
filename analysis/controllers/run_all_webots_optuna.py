#!/usr/bin/env python3
"""
Compatibility wrapper forwarding legacy `analysis/controllers/run_all_webots_optuna.py`
invocations to `analysis/run_optuna_pipeline.py`.
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from analysis.run_optuna_pipeline import run_pipeline


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Run Optuna studies via analysis/run_optuna_pipeline.py")
    parser.add_argument("--workers", type=int, default=3, help="Parallel Webots workers per study.")
    parser.add_argument("--fresh", action="store_true", help="Reset SQLite studies from scratch.")
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=None,
        help="Optional root output directory override.",
    )
    parser.add_argument(
        "--only",
        nargs="+",
        choices=("pid", "lqi", "dob"),
        default=None,
        help="Legacy subset filter (use --study for all studies).",
    )
    parser.add_argument(
        "--with-presweep",
        action="store_true",
        help="Run Stage-1 Python presweep before Stage-2 Webots Optuna.",
    )
    parser.add_argument(
        "--study",
        action="append",
        default=None,
        help="Study filter (comma-separated or repeated, or 'all').",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Print planned execution steps and exit.",
    )
    args = parser.parse_args(argv)

    studies = args.study if args.study is not None else (list(args.only) if args.only else ["pid", "lqi", "dob"])
    run_pipeline(
        stage="all" if args.with_presweep else "webots",
        studies=studies,
        workers=args.workers,
        fresh=args.fresh,
        dry_run=args.dry_run,
        out_dir=args.out_dir,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
