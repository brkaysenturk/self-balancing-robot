"""
5-durumlu ayrık zamanlı LQI (DARE) tasarım ve kontrolcü birim testleri.
"""

from pathlib import Path

import pytest

from analysis.controllers.lqi.design_lqi import design_lqi
from self_balancing_robot import CONFIG, ControlConfig, LQIController, PIDController, RobotConfig


def test_dare_design_yields_schur_stable_positive_gains():
    design = design_lqi()
    assert design["spectral_radius"] < 1.0
    assert all(eig < 1.0 for eig in design["eigenvalues_abs"])
    for key in ("k_x", "k_v", "k_theta", "k_theta_dot", "k_i"):
        assert design[key] > 0.0


def test_forward_tilt_sign_convention_matches_webots():
    lqi = LQIController(CONFIG)
    v_left, v_right, _, _ = lqi.compute(
        pitch_angle=-0.05,
        filtered_rate=-0.10,
        target_velocity=0.0,
        desired_v=0.0,
        turn_command=0.0,
        dt=0.01,
    )
    assert v_left < 0.0
    assert v_right < 0.0


def test_integral_state_learns_offset_and_clamps_against_windup():
    lqi = LQIController(CONFIG)
    lqi.robot_pos = 0.08
    for _ in range(400):
        lqi.compute(
            pitch_angle=0.0,
            filtered_rate=0.0,
            target_velocity=0.0,
            desired_v=0.0,
            turn_command=0.0,
            dt=0.01,
        )
    z_max = (lqi.k_theta * CONFIG.control.max_pitch_trim) / max(lqi.k_i, 1e-6)
    assert lqi.z_integral > 0.0
    assert lqi.z_integral <= z_max + 1e-9


def test_balance_saturation_prevents_turn_windup_and_bumpless_sync():
    pid = PIDController(CONFIG)
    pid.robot_pos = 0.42
    pid.target_pos = 0.42
    pid.filtered_vel = 0.05
    pid.pitch_trim = 0.015
    pid.turn_integral = 0.85

    lqi = LQIController(CONFIG)
    lqi.sync_from(pid)
    assert lqi.robot_pos == pytest.approx(0.42)
    assert lqi.target_pos == pytest.approx(0.42)
    assert lqi.filtered_vel == pytest.approx(0.05)
    assert lqi.turn_integral == pytest.approx(0.85)
    assert lqi.k_i * lqi.z_integral == pytest.approx(lqi.k_theta * pid.pitch_trim, abs=1e-5)

    pid_eq = PIDController(CONFIG)
    pid_eq.pitch_trim = 0.018
    lqi_eq = LQIController(CONFIG)
    lqi_eq.sync_from(pid_eq)
    v_pid = pid_eq.compute(0.018, 0.0, 0.0, 0.0, 0.0, 0.01)[0]
    v_lqi = lqi_eq.compute(0.018, 0.0, 0.0, 0.0, 0.0, 0.01)[0]
    assert v_pid == pytest.approx(0.0, abs=1e-5)
    assert v_lqi == pytest.approx(0.0, abs=1e-5)

    pid_back = PIDController(CONFIG)
    pid_back.sync_from(lqi_eq)
    assert pid_back.pitch_trim == pytest.approx(0.018, abs=1e-5)
    v_back = pid_back.compute(0.018, 0.0, 0.0, 0.0, 0.0, 0.01)[0]
    assert v_back == pytest.approx(0.0, abs=1e-5)

    lqi.turn_integral = 0.0
    lqi.compute(
        pitch_angle=-0.35,
        filtered_rate=0.0,
        target_velocity=0.0,
        desired_v=0.0,
        turn_command=1.2,
        dt=0.01,
    )
    assert lqi.turn_integral == pytest.approx(0.0, abs=1e-6)


def test_lqi_driving_integral_and_dob_hold_coordination():
    lqi_no_dob = LQIController(RobotConfig(control=ControlConfig(enable_dob=False)))
    lqi_no_dob.filtered_vel = 0.17
    lqi_no_dob.compute(0.0, 0.0, 0.20, 0.20, 0.0, 0.01)
    assert lqi_no_dob.z_integral < 0.0

    lqi_hold_off = LQIController(RobotConfig(control=ControlConfig(enable_dob=False)))
    lqi_hold_on = LQIController(RobotConfig(control=ControlConfig(enable_dob=True)))
    lqi_hold_off.robot_pos = 0.05
    lqi_hold_on.robot_pos = 0.05
    lqi_hold_off.compute(0.0, 0.0, 0.0, 0.0, 0.0, 0.01)
    lqi_hold_on.compute(0.0, 0.0, 0.0, 0.0, 0.0, 0.01)
    assert lqi_hold_on.z_integral == pytest.approx(0.50 * lqi_hold_off.z_integral, abs=1e-6)


def test_lqi_validation_reset_driving_dob_freeze_anti_windup_and_gains_injection(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
):
    import json
    from self_balancing_robot.lqi_controller import LQIGains

    monkeypatch.delenv("LQI_GAINS_FILE", raising=False)

    # 1. Dogrudan LQIGains enjeksiyonu
    custom_gains = LQIGains(k_x=10.0, k_v=20.0, k_theta=30.0, k_theta_dot=1.5, k_i=2.5)
    lqi_inj = LQIController(CONFIG, gains=custom_gains)
    assert lqi_inj.k_x == 10.0 and lqi_inj.k_i == 2.5

    # 2. LQI_GAINS_FILE gecersiz yukleme durumlari
    ok_g = {"k_x": 10.0, "k_v": 20.0, "k_theta": 30.0, "k_theta_dot": 1.5, "k_i": 2.5}
    for bad in (
        {"k_x": 10.0},  # eksik anahtar
        {**ok_g, "k_x": True},
        {**ok_g, "k_v": float("nan")},
        {**ok_g, "k_i": 0.0},
    ):
        gf = tmp_path / "bad_lqi.json"
        gf.write_text(json.dumps(bad), encoding="utf-8")
        monkeypatch.setenv("LQI_GAINS_FILE", str(gf))
        assert LQIController(CONFIG).k_x == pytest.approx(CONFIG.control.lqi_k_x)
        with pytest.raises(ValueError):
            LQIController.from_env(CONFIG)
    monkeypatch.delenv("LQI_GAINS_FILE", raising=False)

    # 3. Suruste DOB acikken z_integral donmali; saturation'da ters v_err unwind etmeli; reset() temizlemeli
    lqi_drv_on = LQIController(RobotConfig(control=ControlConfig(enable_dob=True)))
    lqi_drv_on.filtered_vel = 0.10
    lqi_drv_on.compute(0.0, 0.0, 0.20, 0.20, 0.0, 0.01)
    assert lqi_drv_on.z_integral == 0.0

    lqi_unwind = LQIController(RobotConfig(control=ControlConfig(enable_dob=False)))
    lqi_unwind.last_ref_saturated = True
    lqi_unwind.z_integral = 0.15
    lqi_unwind.filtered_vel = 0.10  # v_err = -0.10 -> v_err * z_integral < 0
    lqi_unwind.compute(0.0, 0.0, 0.20, 0.20, 0.0, 0.01)
    assert lqi_unwind.z_integral < 0.15

    lqi_unwind.reset()
    assert lqi_unwind.z_integral == 0.0
    assert lqi_unwind.last_ref_saturated is False
    assert lqi_unwind.last_u_fwd == 0.0

    # 4. v_battery_meas <= 0 yedegi nominal gerilim PWM'iyle eslesmeli
    _, _, pwm_nom, _ = lqi_inj.compute(-0.10, 0.0, 0.0, 0.0, 0.0, 0.01, v_battery_meas=None)
    _, _, pwm_zero, _ = lqi_inj.compute(-0.10, 0.0, 0.0, 0.0, 0.0, 0.01, v_battery_meas=0.0)
    assert pwm_zero == pwm_nom
