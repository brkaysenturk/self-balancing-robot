"""
Webots `simulation_runner.py` puanlama, devam/önbellek güvenliği, uygunluk ve alan rastgeleleştirme testleri.
"""

import csv
import importlib.util
import json
from pathlib import Path
from unittest.mock import patch

import pytest

ROOT = Path(__file__).resolve().parents[2]
_SPEC = importlib.util.spec_from_file_location(
    "pid_search", ROOT / "analysis/controllers/pid/simulation_runner.py"
)
assert _SPEC is not None and _SPEC.loader is not None
search = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(search)


def _write_trace(
    folder: str | Path,
    steps: int = 100,
    remove: int | None = None,
    velocity: float = 0.0,
    target: float = 0.0,
    drop: int = 0,
) -> Path:
    trace_path = Path(folder) / "trace.csv"
    with trace_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow([
            "step", "time", "pitch", "velocity", "target",
            "left_volts", "right_volts", "box_dropped",
        ])
        for step in range(2, steps + 1):
            if step != remove:
                writer.writerow([step, step * 0.01, 0.0, velocity, target, 0.0, 0.0, drop])
    return trace_path


def test_resume_uses_complete_trace_without_launching_webots(tmp_path: Path):
    run = tmp_path / "candidate/seed_42_standing"
    run.mkdir(parents=True)
    _write_trace(run).rename(run / "evaluation.csv")
    (run / "params.json").write_text(
        json.dumps({k: 1.0 for k in search.KEYS}), encoding="utf-8"
    )

    runner = search.Runner.__new__(search.Runner)
    runner.output = tmp_path
    runner.world = tmp_path / "world.wbt"
    runner.world_source = "WorldInfo {\n}"

    with (
        patch.object(search, "SCENARIOS", {"standing": (100, "", "")}),
        patch.object(search.subprocess, "run") as launch,
    ):
        cost, metrics = runner.evaluate(
            {k: 1.0 for k in search.KEYS}, "candidate", [42], reuse_completed=True
        )
        launch.assert_not_called()
        assert cost == 0.0
        assert "42_standing" in metrics


def test_resume_rejects_different_parameters(tmp_path: Path):
    run = tmp_path / "candidate/seed_42_standing"
    run.mkdir(parents=True)
    (run / "params.json").write_text("{}", encoding="utf-8")

    runner = search.Runner.__new__(search.Runner)
    runner.output = tmp_path
    runner.world = tmp_path / "world.wbt"
    runner.world_source = "WorldInfo {}"

    with patch.object(search, "SCENARIOS", {"standing": (100, "", "")}):
        with pytest.raises(ValueError, match="parameters differ"):
            runner.evaluate(
                {k: 1.0 for k in search.KEYS}, "candidate", [42], reuse_completed=True
            )


def test_early_finish_rejected(tmp_path: Path):
    with pytest.raises(ValueError):
        search.score_trace(_write_trace(tmp_path, steps=90), 100)


def test_missing_internal_sample_rejected(tmp_path: Path):
    with pytest.raises(ValueError):
        search.score_trace(_write_trace(tmp_path, remove=50), 100)


def test_staying_upright_but_not_driving_has_cost(tmp_path: Path):
    cost, _ = search.score_trace(_write_trace(tmp_path, target=0.2), 100)
    assert cost > 10.0


def test_payload_loss_rejected(tmp_path: Path):
    with pytest.raises(ValueError):
        search.score_trace(_write_trace(tmp_path, drop=1), 100)


def test_missing_active_world_does_not_reuse_deleted_world(tmp_path: Path):
    worlds = tmp_path / "project/webots/worlds"
    worlds.mkdir(parents=True)
    (worlds / "cdtp_voltage_world.wbt").write_text("WorldInfo {}", encoding="utf-8")
    with pytest.raises(FileNotFoundError, match="Active PID world"):
        search.Runner(tmp_path, "unused", 1291, reuse=True)


def test_empty_telemetry_is_rejected(tmp_path: Path):
    path = tmp_path / "empty.csv"
    path.write_text("step,time\n", encoding="utf-8")
    with pytest.raises(ValueError):
        search.score_trace(path, 100)


def test_slip_and_failed_runs_are_ineligible():
    assert search.eligible({"run": {"failure": "payload"}}) is False
    assert search.eligible({"run": {"slip_over_005_fraction": 0.06}}) is False
    assert search.eligible({"run": {"slip_over_005_fraction": 0.01}}) is True


def test_domain_randomization_deterministic_perturbation():
    d1 = search.domain_params_for_seed(42)
    d2 = search.domain_params_for_seed(42)
    d3 = search.domain_params_for_seed(43)
    assert d1 == d2
    assert d1 != d3
    assert 10.5 <= float(d1["DOMAIN_V_BATTERY"]) <= 12.6
    assert 0.88 <= float(d1["DOMAIN_MASS_SCALE"]) <= 1.12
    assert -0.6 <= float(d1["DOMAIN_PITCH_OFFSET_DEG"]) <= 0.6
    assert d1["DOMAIN_ENCODER_PPR"] == "330.0"


def test_score_trace_valid_tilt_nan_and_robust_helper(tmp_path: Path):
    good = tmp_path / "good.csv"
    steps = 400
    with good.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow([
            "step", "time", "pitch", "velocity", "target",
            "left_volts", "right_volts", "box_dropped", "slip_speed",
        ])
        for step in range(2, steps + 1):
            writer.writerow([step, f"{step * 0.01:.2f}", 0.5, 0.01, 0.0, 1.2, 1.2, 0, 0.02])

    cost, metrics = search.score_trace(good, steps)
    assert cost > 0.0
    assert metrics["peak_pitch"] == pytest.approx(0.5)
    assert metrics["slip_over_005_fraction"] == pytest.approx(0.0)
    assert search.eligible({"run": metrics}) is True

    tilted = tmp_path / "tilted.csv"
    with tilted.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow([
            "step", "time", "pitch", "velocity", "target",
            "left_volts", "right_volts", "box_dropped",
        ])
        for step in range(2, 20):
            writer.writerow([step, f"{step * 0.01:.2f}", 16.0, 0.0, 0.0, 0.0, 0.0, 0])
    with pytest.raises(ValueError, match="excessive tilt"):
        search.score_trace(tilted, 19)

    assert search.robust({"a": {"cost": 10.0}, "b": {"cost": 20.0}}) == pytest.approx(15.0 + 0.25 * 20.0)
    with pytest.raises(ValueError):
        search.robust({})
