"""TelemetryLogger ve birlesik robot_launcher / launcher.py birim testleri."""

from __future__ import annotations

import csv
from pathlib import Path
import types

import pytest

import robot_launcher
from self_balancing_robot import launcher
from self_balancing_robot.telemetry import TelemetryLogger


@pytest.mark.unit
def test_telemetry_logger_decimation_fallback_flush_close_and_open_error(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # 1. Mutlak yol, ozel command_unit, 50 Hz seyreltme (%2==0), pitch_est_deg=None yedegi ve flush
    csv_path = tmp_path / "sub" / "telem.csv"
    logger = TelemetryLogger(filename=str(csv_path), command_unit="pwm")
    assert Path(logger.filepath) == csv_path
    for step in (0, 1, 2, 49, 50):
        logger.log(
            sim_time=step * 0.01,
            step=step,
            pitch_deg=1.25,
            pitch_rate_dps=-3.5,
            vel_meas=0.10,
            vel_target=0.20,
            cmd_left=120.0,
            cmd_right=-80.0,
            pitch_est_deg=None if step == 2 else 1.15,
            pos_m=0.05,
        )
    logger.close()
    logger.close()  # idempotent

    with csv_path.open(encoding="utf-8") as fh:
        rows = list(csv.DictReader(fh))
    assert "cmd_left_pwm" in rows[0] and "cmd_right_pwm" in rows[0]
    assert [int(r["step"]) for r in rows] == [0, 2, 50]
    assert float(rows[1]["pitch_est_deg"]) == pytest.approx(1.25)

    # 2. Dosya acma hatasinda cokmeden devam etmeli
    monkeypatch.setattr("builtins.open", lambda *_a, **_kw: (_ for _ in ()).throw(OSError("disk full")))
    err_logger = TelemetryLogger(filename=str(tmp_path / "fail.csv"))
    assert err_logger.file is None
    err_logger.log(0.0, 2, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    err_logger.close()


@pytest.mark.unit
def test_launcher_cli_parser_dispatch_env_and_error_exit_codes(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    assert robot_launcher.main is launcher.main

    # 1. Arguman cozumleme ve --dob / --no-dob karsilikli dislama
    args = launcher.build_parser().parse_args(["--mode", "sim", "--controller", "lqi", "--dob", "--batch", "--no-rendering"])
    assert (args.mode, args.controller, args.dob, args.batch, args.no_rendering) == ("sim", "lqi", True, True, True)
    with pytest.raises(SystemExit):
        launcher.build_parser().parse_args(["--dob", "--no-dob"])

    # 2. setup-webots hata ve basari yolu
    proj = tmp_path / "repo"
    proj.mkdir()
    monkeypatch.setattr(launcher, "find_project_root", lambda *_a: proj)
    assert launcher.main(["--mode", "setup-webots"]) == 1  # kontrolcu dizini yok

    ctrl_dir = proj / "webots" / "controllers" / "webots_self_balancing_robot"
    ctrl_dir.mkdir(parents=True)
    monkeypatch.setattr(launcher, "configure_webots_runtime_ini", lambda root, python_executable=None: [ctrl_dir / "runtime.ini"])
    assert launcher.main(["--mode", "setup-webots", "--python", "py_custom"]) == 0

    # 3. test ve plots modlari subprocess.run ile dogru env ve komut uretmeli
    calls: list[tuple[list[str], dict[str, str]]] = []

    def _fake_run(cmd, cwd=None, env=None, check=False):
        calls.append((list(cmd), dict(env or {})))
        return types.SimpleNamespace(returncode=0)

    monkeypatch.setattr(launcher.subprocess, "run", _fake_run)
    monkeypatch.delenv("MPLBACKEND", raising=False)
    assert launcher.main(["--mode", "test"]) == 0
    assert calls[-1][0][-3:] == ["pytest", "tests/", "-q"]
    assert calls[-1][1]["PYTHONDONTWRITEBYTECODE"] == "1"

    assert launcher.main(["--mode", "plots"]) == 0
    assert calls[-1][0][-1].endswith("plot_tuned_system.py")
    assert calls[-1][1]["MPLBACKEND"] == "Agg"

    # 4. sim modunda world dosyasi veya webots eksikken exit 1
    assert launcher.main(["--mode", "sim"]) == 1  # self_balancing_robot.wbt yok

    wbt = proj / "webots" / "worlds" / "self_balancing_robot.wbt"
    wbt.parent.mkdir(parents=True)
    wbt.write_text("#VRML_SIM R2025a utf8\n", encoding="utf-8")

    monkeypatch.setattr(launcher, "find_webots_executable", lambda: (_ for _ in ()).throw(FileNotFoundError("missing")))
    assert launcher.main(["--mode", "sim"]) == 1

    monkeypatch.setattr(launcher, "find_webots_executable", lambda: "webots_bin")
    assert launcher.main(["--mode", "sim", "--controller", "lqi", "--dob", "--batch", "--no-rendering"]) == 0
    sim_cmd, sim_env = calls[-1]
    assert sim_cmd == ["webots_bin", "--batch", "--no-rendering", str(wbt)]
    assert sim_env["ROBOT_CONTROLLER"] == "lqi"
    assert sim_env["ROBOT_ENABLE_DOB"] == "1"
