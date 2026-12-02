"""Paylasilan Webots test yardimcilari, temiz ortam yalitimi ve kosucu araclari."""

from __future__ import annotations

import os
from pathlib import Path
import subprocess

from analysis.controllers.optuna_suite.scenarios import CLEARED_ENV_KEYS
from self_balancing_robot.webots_env import (
    find_webots_executable,
    has_webots,
    webots_subprocess_kwargs,
)

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_WORLD_PATH = ROOT / "webots" / "worlds" / "self_balancing_robot.wbt"

_EXTRA_CLEARED_KEYS: tuple[str, ...] = (
    "ROBOT_CONTROLLER",
    "ROBOT_ENABLE_DOB",
    "PID_LOG_PATH",
    "PID_EVALUATION_PATH",
    "WEBOTS_TEST_STEPS",
)


def build_clean_webots_env(extra: dict[str, str] | None = None) -> dict[str, str]:
    """Ortam sızıntısını önlemek için tüm kontrolcü/senaryo anahtarlarını temizler."""
    env = os.environ.copy()
    for key in (*CLEARED_ENV_KEYS, *_EXTRA_CLEARED_KEYS):
        env.pop(key, None)
    env["PYTHONUTF8"] = "1"
    if extra:
        env.update(extra)
    return env


def run_webots_world(
    port: int,
    env: dict[str, str],
    *,
    world_path: Path = DEFAULT_WORLD_PATH,
    timeout: int = 75,
    cwd: Path = ROOT,
) -> subprocess.CompletedProcess[str]:
    """Webots başsız (--batch) simülasyonunu standart argümanlarla çalıştırır."""
    webots_exe = find_webots_executable()
    return subprocess.run(
        [
            webots_exe,
            f"--port={port}",
            "--batch",
            "--no-rendering",
            "--minimize",
            "--mode=fast",
            "--stdout",
            "--stderr",
            str(world_path),
        ],
        cwd=str(cwd),
        env=env,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=timeout,
        **webots_subprocess_kwargs(),
    )


__all__ = [
    "DEFAULT_WORLD_PATH",
    "ROOT",
    "build_clean_webots_env",
    "find_webots_executable",
    "has_webots",
    "run_webots_world",
    "webots_subprocess_kwargs",
]
