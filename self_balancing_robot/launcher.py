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
import os
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
WORLD_PATH = ROOT / "webots" / "worlds" / "self_balancing_robot.wbt"


def find_webots_executable() -> str:
    """Sistemdeki Webots calistirilabilir dosyasini bulur."""
    env_path = os.environ.get("WEBOTS_EXECUTABLE") or os.environ.get("WEBOTS_HOME")
    if env_path:
        p = Path(env_path)
        if p.is_file():
            return str(p)
        for sub in (
            p / "msys64" / "mingw64" / "bin" / "webots.exe",
            p / "webots.exe",
            p / "bin" / "webots",
        ):
            if sub.is_file():
                return str(sub)

    which_path = shutil.which("webots")
    if which_path and Path(which_path).is_file():
        return which_path

    candidates = (
        Path(r"C:\Program Files\Webots\msys64\mingw64\bin\webots.exe"),
        Path(r"C:\Program Files\Webots\webots.exe"),
        Path("/usr/local/bin/webots"),
        Path("/usr/bin/webots"),
        Path("/snap/bin/webots"),
        Path("/Applications/Webots.app/Contents/MacOS/webots"),
    )
    for candidate in candidates:
        if candidate.is_file():
            return str(candidate)

    raise FileNotFoundError(
        "Webots calistirilabilir dosyasi bulunamadi! WEBOTS_EXECUTABLE ortam degiskenini ayarlayin."
    )


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="self-balancing-robot",
        description="YTU CDTP Self-Balancing Robot Unified Launcher (sim / test / plots)",
    )
    parser.add_argument(
        "--mode",
        choices=("sim", "test", "plots"),
        default="sim",
        help="Calistirma kipi: sim (Webots dijital ikiz), test (pytest), plots (300 DPI figurler)",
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
    parser.add_argument(
        "--hardware-fidelity",
        action="store_true",
        help="Donanim faz gecikmesi, disli boslugu, enkoder nicemlemesi ve pil cokmesi modelini ac",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    env = os.environ.copy()
    env["PYTHONDONTWRITEBYTECODE"] = "1"

    if args.mode == "test":
        cmd = [sys.executable, "-B", "-m", "pytest", "tests/", "-q"]
        return subprocess.run(cmd, cwd=str(ROOT), env=env, check=False).returncode

    if args.mode == "plots":
        env.setdefault("MPLBACKEND", "Agg")
        cmd = [sys.executable, "-B", str(ROOT / "analysis" / "comparison" / "plot_tuned_system.py")]
        return subprocess.run(cmd, cwd=str(ROOT), env=env, check=False).returncode

    if not WORLD_PATH.is_file():
        print(f"[HATA] Webots dunya dosyasi bulunamadi: {WORLD_PATH}", file=sys.stderr)
        return 1

    try:
        webots_exe = find_webots_executable()
    except FileNotFoundError as exc:
        print(f"[HATA] {exc}", file=sys.stderr)
        return 1

    env["ROBOT_CONTROLLER"] = args.controller
    env["ROBOT_ENABLE_DOB"] = "1" if args.dob else "0"
    if args.hardware_fidelity:
        env["ROBOT_HARDWARE_FIDELITY"] = "1"
    hw_fid_on = env.get("ROBOT_HARDWARE_FIDELITY", "").strip().lower() in ("1", "true", "yes", "on")

    cmd = [webots_exe]
    if args.batch:
        cmd.append("--batch")
    if args.no_rendering:
        cmd.append("--no-rendering")
    cmd.append(str(WORLD_PATH))

    print(
        f"[LAUNCHER] Webots baslatiliyor (controller={args.controller.upper()}, "
        f"dob={'ON' if args.dob else 'OFF'}, hw_fidelity={'ON' if hw_fid_on else 'OFF'})..."
    )
    return subprocess.run(cmd, cwd=str(ROOT), env=env, check=False).returncode


if __name__ == "__main__":
    raise SystemExit(main())

