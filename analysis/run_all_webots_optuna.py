#!/usr/bin/env python3
"""
Webots Optuna paketini `run_optuna_pipeline.py` uzerinden calistiran uyumluluk
sarmalayicisi.

Tarihsel CLI davranisini korumak icin varsayilan olarak `--stage webots` ile
calisir; Asama 1 (hizli Python Optuna) on taramasini once kosturmak icin
`--with-presweep` bayragini ekleyin.
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from analysis.run_optuna_pipeline import run_pipeline


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="Run Optuna studies via run_optuna_pipeline.py")
    parser.add_argument("--workers", type=int, default=3, help="Parallel Webots workers per study (default: 3)")
    parser.add_argument("--fresh", action="store_true", help="Start Webots studies from scratch")
    parser.add_argument(
        "--with-presweep",
        action="store_true",
        help="Run Stage-1 Python presweep before Stage-2 Webots Optuna",
    )
    parser.add_argument("--study", action="append", default=None, help="Study filter (default: all)")
    parser.add_argument("--dry-run", action="store_true", help="Print planned execution steps and exit")
    args = parser.parse_args(argv)

    run_pipeline(
        stage="all" if args.with_presweep else "webots",
        studies=args.study,
        workers=args.workers,
        fresh=args.fresh,
        dry_run=args.dry_run,
    )


if __name__ == "__main__":
    main()
