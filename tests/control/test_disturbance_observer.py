"""
Paylaşılan Açısal-Momentum Bozucu Gözlemleyicisi (DisturbanceObserver) birim testleri.
"""

import json
import math
from pathlib import Path

import pytest

from self_balancing_robot import (
    CONFIG,
    ControlConfig,
    DisturbanceObserver,
    LQIController,
    PIDController,
    RobotConfig,
)


def test_disabled_dob_returns_zero_and_preserves_baseline_controllers():
    cfg_off = RobotConfig(control=ControlConfig(enable_dob=False))
    pid = PIDController(cfg_off)
    lqi = LQIController(cfg_off)

    dob = DisturbanceObserver(cfg_off)
    assert dob.update(v_raw=0.15, pitch_angle=-0.02, pitch_rate=0.05, dt=0.01) == 0.0

    pid.update_odometry(-2.0, -2.0, 0.01)
    lqi.update_odometry(-2.0, -2.0, 0.01)
    v_l_pid, v_r_pid, _, _ = pid.compute(-0.02, 0.01, 0.0, 0.0, 0.0, 0.01)
    v_l_lqi, v_r_lqi, _, _ = lqi.compute(-0.02, 0.01, 0.0, 0.0, 0.0, 0.01)

    assert pid.dob.d_theta_hat == pytest.approx(0.0, abs=1e-9)
    assert lqi.dob.d_theta_hat == pytest.approx(0.0, abs=1e-9)
    assert v_l_pid < 0.0
    assert v_r_pid < 0.0
    assert v_l_lqi < 0.0
    assert v_r_lqi < 0.0


def test_enabled_dob_estimates_constant_tilt_offset_under_momentum_balance():
    cfg_on = RobotConfig(control=ControlConfig(enable_dob=True, dob_omega=2.0, dob_q_omega=4.0))
    dob = DisturbanceObserver(cfg_on)

    d_theta_true = math.radians(1.0)
    v_dot = d_theta_true / CONFIG.control.dob_c_v
    v_raw = 0.0
    dt = 0.01
    for _ in range(500):
        v_raw += v_dot * dt
        d_hat = dob.update(v_raw=v_raw, pitch_angle=0.0, pitch_rate=0.0, dt=dt)

    assert d_hat == pytest.approx(d_theta_true, abs=1e-3)


def test_dob_clamps_excessive_disturbance_and_bumpless_toggle():
    cfg_off = RobotConfig(control=ControlConfig(enable_dob=False, dob_max_angle_rad=0.04))
    dob = DisturbanceObserver(cfg_off)

    dob.set_enabled(True, v_raw=0.25, pitch_rate=-0.30)
    first = dob.update(v_raw=0.25, pitch_angle=0.0, pitch_rate=-0.30, dt=0.01)
    assert first == pytest.approx(0.0, abs=1e-4)

    v_raw = 0.25
    for _ in range(300):
        v_raw += 2.0 * 0.01
        out = dob.update(v_raw=v_raw, pitch_angle=0.0, pitch_rate=0.0, dt=0.01)
    assert abs(out) <= 0.04 + 1e-9

    clone = DisturbanceObserver(cfg_off)
    clone.sync_from(dob)
    assert clone.enabled is True
    assert clone.d_theta_hat == pytest.approx(out, abs=1e-9)
    clone.set_enabled(False)
    assert clone.update(v_raw=0.5, pitch_angle=-0.1, pitch_rate=0.0, dt=0.01) == 0.0


def test_dob_saturation_anti_windup_recovers_promptly():
    cfg_on = RobotConfig(
        control=ControlConfig(
            enable_dob=True,
            dob_omega=2.0,
            dob_q_omega=8.0,
            dob_max_slew_rad_s=0.10,
            dob_max_angle_rad=0.0365,
        )
    )
    dob = DisturbanceObserver(cfg_on)

    d_true = 0.08
    v_dot = d_true / cfg_on.control.dob_c_v
    v_raw = 0.0
    for _ in range(300):
        v_raw += v_dot * 0.01
        out = dob.update(v_raw=v_raw, pitch_angle=0.0, pitch_rate=0.0, dt=0.01)
    assert out == pytest.approx(0.0365, abs=1e-4)

    out_after = dob.update(v_raw=v_raw, pitch_angle=0.0, pitch_rate=0.0, dt=0.01)
    for _ in range(25):
        out_after = dob.update(v_raw=v_raw, pitch_angle=0.0, pitch_rate=0.0, dt=0.01)
    assert out_after < 0.030


def test_dob_params_file_valid_and_invalid(monkeypatch: pytest.MonkeyPatch, tmp_path: Path):
    for key in ("DOB_PARAMS_FILE", "PID_PARAMS_FILE", "LQI_GAINS_FILE", "PID_TRIM_GAIN"):
        monkeypatch.delenv(key, raising=False)

    valid_file = tmp_path / "dob_valid.json"
    valid_file.write_text(
        json.dumps(
            {
                "omega": 2.6,
                "q_omega": 5.5,
                "max_slew_rad_s": 0.045,
                "max_angle_rad": 0.055,
            }
        ),
        encoding="utf-8",
    )
    monkeypatch.setenv("DOB_PARAMS_FILE", str(valid_file))
    assert DisturbanceObserver().omega == pytest.approx(CONFIG.control.dob_omega)
    dob = DisturbanceObserver.from_env()
    assert dob.omega == pytest.approx(2.6)
    assert dob.q_omega == pytest.approx(5.5)
    assert dob.max_slew_rad_s == pytest.approx(0.045)
    assert dob.max_angle_rad == pytest.approx(0.055)

    for bad_payload in (
        {},
        {"unknown_param": 1.0},
        {"omega": True},
        {"omega": 0.0},
        {"q_omega": -1.5},
        {"max_slew_rad_s": float("nan")},
        {"max_angle_rad": float("inf")},
    ):
        bad_file = tmp_path / "dob_bad.json"
        bad_file.write_text(json.dumps(bad_payload), encoding="utf-8")
        monkeypatch.setenv("DOB_PARAMS_FILE", str(bad_file))
        with pytest.raises(ValueError):
            DisturbanceObserver.from_env()


def test_dob_reset_preserves_enabled_idempotence_and_slew_cap():
    cfg = RobotConfig(control=ControlConfig(enable_dob=True, dob_omega=4.0, dob_q_omega=16.0, dob_max_slew_rad_s=0.02))
    dob = DisturbanceObserver(cfg)
    dob.set_enabled(True, v_raw=0.5, pitch_rate=0.2)
    # Devre zaten aktifken tekrar set_enabled(True) sifirlama yapmamali (idempotent)
    d1 = dob.update(v_raw=2.0, pitch_angle=0.0, pitch_rate=0.0, dt=0.01)
    assert abs(d1) <= 0.02 * 0.01 + 1e-9
    dob.set_enabled(True, v_raw=0.0, pitch_rate=0.0)
    assert dob.d_theta_hat == pytest.approx(d1, abs=1e-9)

    # reset() enabled bayragini korumali ve d_theta_hat'i sifirlamali
    dob.reset()
    assert dob.enabled is True
    assert dob.d_theta_hat == 0.0
