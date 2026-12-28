#!/usr/bin/env python3
"""
================================================================================
MODUL: CAPRAZ PLATFORM ESP32 PLATFORMIO DERLEME / YUKLEME YARDIMCISI
================================================================================
`esp32/robot`, `esp32/station` ve `component_test` PlatformIO projelerini Windows, Linux ve macOS
uzerinde tek komutla derler, yukler ve seri monitoru acar.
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
TARGETS: dict[str, Path] = {
    "robot": ROOT / "esp32" / "robot",
    "station": ROOT / "esp32" / "station",
    "component_test": ROOT / "component_test",
}


def find_platformio_cmd(project_root: Path = ROOT) -> list[str]:
    """Yerel venv, aktif Python veya sistem PATH uzerinden PlatformIO CLI komutunu bulur."""
    py_candidates: list[Path] = []
    for venv_name in ("venv", ".venv"):
        py_candidates.append(project_root / venv_name / "Scripts" / "python.exe")
        py_candidates.append(project_root / venv_name / "bin" / "python")
    py_candidates.append(Path(sys.executable))

    seen: set[Path] = set()
    for py in py_candidates:
        if not py.is_file() or py in seen:
            continue
        seen.add(py)
        probe = subprocess.run(
            [str(py), "-B", "-m", "platformio", "--version"],
            capture_output=True,
            text=True,
            check=False,
        )
        if probe.returncode == 0:
            return [str(py), "-B", "-m", "platformio"]

    for exe_name in ("pio", "platformio"):
        which_exe = shutil.which(exe_name)
        if which_exe:
            return [which_exe]

    raise FileNotFoundError(
        "PlatformIO CLI bulunamadi! Kurmak icin: pip install -e \".[firmware]\" "
        "(veya `pip install platformio`)."
    )


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="build_firmware",
        description="Cross-platform ESP32 PlatformIO builder/uploader for robot, station & component_test",
    )
    parser.add_argument(
        "--target",
        choices=("robot", "station", "component_test", "all"),
        default="robot",
        help="Hedef PlatformIO projesi (varsayilan: robot)",
    )
    parser.add_argument(
        "--action",
        choices=("build", "upload", "monitor", "upload-monitor", "devices"),
        default="build",
        help="Calistirilacak islem (varsayilan: build)",
    )
    parser.add_argument(
        "--port",
        default=None,
        help="Opsiyonel seri port (or. COM3 veya /dev/ttyUSB0)",
    )
    parser.add_argument(
        "--baud",
        type=int,
        default=115200,
        help="Seri monitor baud hizi (varsayilan: 115200)",
    )
    return parser


def _selected_targets(target: str) -> list[tuple[str, Path]]:
    if target == "all":
        return list(TARGETS.items())
    return [(target, TARGETS[target])]


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        pio_cmd = find_platformio_cmd()
    except FileNotFoundError as exc:
        print(f"[HATA] {exc}", file=sys.stderr)
        return 1

    env = os.environ.copy()
    env["PYTHONDONTWRITEBYTECODE"] = "1"

    if args.action == "devices":
        return subprocess.run([*pio_cmd, "device", "list"], cwd=str(ROOT), env=env, check=False).returncode

    if args.action in ("upload", "monitor", "upload-monitor") and args.target == "all":
        print("[HATA] upload/monitor islemleri icin tek bir hedef secin (--target robot, station veya component_test).", file=sys.stderr)
        return 2

    for name, proj_dir in _selected_targets(args.target):
        if not (proj_dir / "platformio.ini").is_file():
            print(f"[HATA] platformio.ini bulunamadi: {proj_dir}", file=sys.stderr)
            return 1

        if args.action in ("build", "upload", "upload-monitor"):
            run_cmd = [*pio_cmd, "run", "-d", str(proj_dir)]
            if args.action in ("upload", "upload-monitor"):
                run_cmd.extend(["-t", "upload"])
                if args.port:
                    run_cmd.extend(["--upload-port", args.port])
            print(f"[PIO] ({name}) calistiriliyor: {' '.join(run_cmd)}")
            rc = subprocess.run(run_cmd, cwd=str(ROOT), env=env, check=False).returncode
            if rc != 0:
                return rc

        if args.action in ("monitor", "upload-monitor"):
            mon_cmd = [*pio_cmd, "device", "monitor", "-d", str(proj_dir), "-b", str(args.baud)]
            if args.port:
                mon_cmd.extend(["-p", args.port])
            print(f"[PIO] ({name}) seri monitor aciliyor: {' '.join(mon_cmd)}")
            rc = subprocess.run(mon_cmd, cwd=str(ROOT), env=env, check=False).returncode
            if rc != 0:
                return rc

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
