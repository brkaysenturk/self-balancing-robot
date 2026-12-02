"""
================================================================================
MODUL: KOK BASLATICI (UNIFIED ROBOT LAUNCHER)
================================================================================
Self-Balancing Robot dijital ikiz simulasyonunu, birim/entegrasyon testlerini ve
300 DPI analiz grafik uretimini tek komutla baslatir.
================================================================================
"""

from __future__ import annotations

import argparse
import importlib.util
import os
from pathlib import Path
import subprocess
import sys

from self_balancing_robot.webots_env import (
    configure_webots_runtime_ini,
    ensure_local_env_file,
    find_project_root,
    find_webots_executable,
)

ROOT = find_project_root(Path(__file__).resolve())
WORLD_PATH = ROOT / "webots" / "worlds" / "self_balancing_robot.wbt"


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="self-balancing-robot",
        description="YTU CDTP Self-Balancing Robot Unified Launcher (sim / test / plots / setup-webots)",
    )
    parser.add_argument(
        "--mode",
        choices=("sim", "test", "plots", "setup-webots"),
        default="sim",
        help="Calistirma kipi: sim (Webots dijital ikiz), test (pytest), plots (300 DPI figurler), setup-webots (runtime.ini)",
    )
    parser.add_argument(
        "--python",
        default=None,
        help="setup-webots kipinde Webots runtime.ini COMMAND alani icin Python yolu (varsayilan: aktif Python)",
    )
    parser.add_argument(
        "--controller",
        choices=("pid", "lqi"),
        default="pid",
        help="Webots kontrolcusu secimi (varsayilan: pid)",
    )
    dob_group = parser.add_mutually_exclusive_group()
    dob_group.add_argument(
        "--dob",
        action="store_true",
        help="Paylasilan acisal-momentum DOB gozlemleyicisini etkinlestir",
    )
    dob_group.add_argument(
        "--no-dob",
        action="store_true",
        help="DOB gozlemleyicisini devre disi birak (varsayilan)",
    )
    parser.add_argument(
        "--batch",
        action="store_true",
        help="Webots simulasyonunu batch kipinde baslat",
    )
    parser.add_argument(
        "--no-rendering",
        action="store_true",
        help="Webots arayuz cizimini kapat (--no-rendering)",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    root = find_project_root(Path(__file__).resolve())
    world_path = root / "webots" / "worlds" / "self_balancing_robot.wbt"
    env = os.environ.copy()
    env["PYTHONDONTWRITEBYTECODE"] = "1"

    if args.mode == "setup-webots":
        env_file = ensure_local_env_file(root)
        written = configure_webots_runtime_ini(root, python_executable=args.python)
        if env_file is not None:
            print(f"[SETUP] Yerel .env hazir: {env_file}")
        for ini_path in written:
            print(f"[SETUP] Webots runtime.ini yazildi: {ini_path}")
        if not written:
            print(
                "[UYARI] Hicbir Webots kontrolcu dizini bulunamadi. "
                "Bu komutu depo kok dizini icinden calistirdiginizdan emin olun.",
                file=sys.stderr,
            )
            return 1
        return 0

    if args.mode == "test":
        if importlib.util.find_spec("pytest") is None:
            print(
                "[HATA] pytest kurulu degil. Kurmak icin: pip install -e \".[test]\"",
                file=sys.stderr,
            )
            return 1
        cmd = [sys.executable, "-B", "-m", "pytest", "tests/", "-q"]
        res = subprocess.run(cmd, cwd=str(root), env=env, check=False)
        if res.returncode != 0 and not (root / "tests").is_dir():
            print(
                f"[HATA] tests/ dizini bulunamadi ({root}). --mode test yalnizca depo kokunde calisir.",
                file=sys.stderr,
            )
        return res.returncode

    if args.mode == "plots":
        env.setdefault("MPLBACKEND", "Agg")
        plot_script = root / "analysis" / "comparison" / "plot_tuned_system.py"
        cmd = [sys.executable, "-B", str(plot_script)]
        res = subprocess.run(cmd, cwd=str(root), env=env, check=False)
        if res.returncode != 0 and not plot_script.is_file():
            print(
                f"[HATA] Analiz grafik betigi bulunamadi: {plot_script}. --mode plots yalnizca depo kokunde calisir.",
                file=sys.stderr,
            )
        return res.returncode

    if not world_path.is_file():
        print(f"[HATA] Webots dunya dosyasi bulunamadi: {world_path}", file=sys.stderr)
        return 1

    try:
        webots_exe = find_webots_executable()
    except FileNotFoundError as exc:
        print(f"[HATA] {exc}", file=sys.stderr)
        return 1

    env["ROBOT_CONTROLLER"] = args.controller
    env["ROBOT_ENABLE_DOB"] = "1" if args.dob else "0"

    cmd = [webots_exe]
    if args.batch:
        cmd.append("--batch")
    if args.no_rendering:
        cmd.append("--no-rendering")
    cmd.append(str(world_path))

    print(
        f"[LAUNCHER] Webots baslatiliyor (controller={args.controller.upper()}, "
        f"dob={'ON' if args.dob else 'OFF'})..."
    )
    return subprocess.run(cmd, cwd=str(root), env=env, check=False).returncode


if __name__ == "__main__":
    raise SystemExit(main())

