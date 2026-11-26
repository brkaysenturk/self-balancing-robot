"""Sequentially runs all 3 parallel Webots Optuna studies (PID, LQI, DOB)."""

from __future__ import annotations

import argparse
from datetime import datetime
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / "analysis" / "controllers" / "optimize_controllers.py"

STUDIES: list[dict[str, object]] = [
    {
        "label": "PID (6D, include_trim)",
        "target": "pid",
        "args": ["--include-trim", "--seeds", "42", "--optuna-seed", "731"],
        "trials": 120,
        "port": 1320,
        "subdir": "pid",
    },
    {
        "label": "LQI (6D DARE Q/R)",
        "target": "lqi",
        "args": ["--seeds", "42", "--optuna-seed", "732"],
        "trials": 120,
        "port": 1325,
        "subdir": "lqi",
    },
    {
        "label": "DOB (4D Shared Momentum)",
        "target": "dob",
        "args": ["--base-controller", "lqi", "--seeds", "42", "--optuna-seed", "733"],
        "trials": 80,
        "port": 1330,
        "subdir": "dob",
    },
]


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Run all 3 parallel Webots Optuna studies.")
    parser.add_argument("--workers", type=int, default=3, help="Parallel Webots workers per study.")
    parser.add_argument("--fresh", action="store_true", help="Reset SQLite studies from scratch.")
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=None,
        help="Root output directory (default: logs/optuna/full_sweep_<timestamp>).",
    )
    parser.add_argument(
        "--hardware-fidelity",
        action="store_true",
        help="Enable HardwarePlantModel delays/backlash/CoM asymmetry in all studies.",
    )
    parser.add_argument(
        "--only",
        nargs="+",
        choices=("pid", "lqi", "dob"),
        default=None,
        help="Optionally run only a subset of studies.",
    )
    args = parser.parse_args(argv)

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    base_out = (args.out_dir or (ROOT / "logs" / "optuna" / f"full_sweep_{stamp}")).resolve()
    base_out.mkdir(parents=True, exist_ok=True)

    selected = [s for s in STUDIES if args.only is None or s["target"] in args.only]
    t0 = time.perf_counter()

    for idx, study_cfg in enumerate(selected, start=1):
        study_dir = base_out / str(study_cfg["subdir"])
        cmd = [
            sys.executable,
            "-u",
            str(SCRIPT),
            "--target",
            str(study_cfg["target"]),
            "--trials",
            str(study_cfg["trials"]),
            "--workers",
            str(args.workers),
            "--port",
            str(study_cfg["port"]),
            "--out-dir",
            str(study_dir),
            *list(study_cfg["args"]),
        ]
        if args.fresh:
            cmd.append("--fresh")
        if args.hardware_fidelity:
            cmd.append("--hardware-fidelity")

        print("=" * 72, flush=True)
        print(
            f"[{idx}/{len(selected)}] Baslatiliyor: {study_cfg['label']} | "
            f"trials={study_cfg['trials']} | workers={args.workers} | out={study_dir}",
            flush=True,
        )
        print("=" * 72, flush=True)

        res = subprocess.run(cmd, cwd=str(ROOT), check=False)
        if res.returncode != 0:
            print(f"[HATA] {study_cfg['label']} basarisiz oldu (rc={res.returncode}).", flush=True)
            return int(res.returncode)

    elapsed_min = (time.perf_counter() - t0) / 60.0
    print("=" * 72, flush=True)
    print(f"[TAMAMLANDI] Tum secili Optuna calismalari bitti ({elapsed_min:.1f} dk) -> {base_out}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
