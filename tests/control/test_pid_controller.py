"""Üretim kaskad PID denge, PI dönüş kontrolcüsü ve ters EMK ileri beslemesi birim testleri."""

import json
from pathlib import Path

import pytest

from self_balancing_robot import CONFIG, ControlConfig, RobotConfig
from self_balancing_robot.pid_controller import PIDController


def test_balance_saturation_prevents_turn_windup():
    controller = PIDController()
    for _ in range(500):
        left, right, _, _ = controller.compute(1.0, 0.0, 0.0, 0.0, 1.2, 0.01)
        assert left == right
    assert controller.turn_integral == 0.0


def test_feedback_reduces_voltage_when_turning_too_fast():
    slow = PIDController()
    fast = PIDController()
    slow.update_odometry(0.0, 0.0, 0.01)
    fast.update_odometry(-5.0, 5.0, 0.01)

    l1, r1, _, _ = slow.compute(0.0, 0.0, 0.0, 0.0, 1.2, 0.01)
    l2, r2, _, _ = fast.compute(0.0, 0.0, 0.0, 0.0, 1.2, 0.01)

    correction_fast = (r2 - l2) - 0.85 * fast.motor.ke_wheel * (fast.omega_right - fast.omega_left)
    assert correction_fast < r1 - l1

    fast.reset()
    assert fast.turn_omega == 0.0
    assert fast.turn_integral == 0.0


def test_feedforward_uses_each_wheel_speed_and_limits_final_voltage():
    controller = PIDController()
    controller.update_odometry(-1.0, 1.0, 0.01)
    left, right, pwm_left, pwm_right = controller.compute(0.0, 0.0, 0.0, 0.0, 0.0, 0.01)

    assert (left + right) / 2.0 == pytest.approx(0.0)
    expected_right = (
        -(controller.KP_TURN * controller.turn_omega + (controller.kp_yaw_hold + 0.25 * controller.KI_TURN * 0.01) * 0.01)
        + 0.85 * controller.motor.ke_wheel
    )
    assert right == pytest.approx(expected_right, abs=1e-6)
    assert pwm_left == controller.motor.voltage_to_pwm(left)
    assert pwm_right == controller.motor.voltage_to_pwm(right)

    controller.update_odometry(-100.0, 100.0, 0.01)
    left, right, pwm_left, pwm_right = controller.compute(0.0, 0.0, 0.0, 0.0, 0.0, 0.01)
    assert (left, right) == (-12.0, 12.0)
    assert (pwm_left, pwm_right) == (-1023, 1023)

    controller.reset()
    assert (controller.omega_left, controller.omega_right) == (0.0, 0.0)
    assert controller.compute(0.0, 0.0, 0.0, 0.0, 0.0, 0.01) == (0.0, 0.0, 0, 0)


def test_hold_hysteresis_and_pitch_trim_learning():
    controller = PIDController()
    for _ in range(50):
        controller.update_odometry(-2.0, -2.0, 0.01)
        controller.compute(0.0, 0.0, 0.0, 0.0, 0.0, 0.01)
    assert controller.is_holding_pos is True
    assert controller.pitch_trim > 0.0


def test_sliding_leash_reanchor_continuity():
    controller = PIDController()
    controller.robot_pos = controller.hold_max_pos_err + 0.04
    pos_err = controller._apply_sliding_reanchor(0.01)
    assert pos_err == pytest.approx(controller.hold_max_pos_err)
    assert controller.target_pos == pytest.approx(0.04)


def test_speed_gated_stiction_fades_out_when_rolling():
    controller = PIDController()
    stiction_static = controller._compute_stiction(2.0)
    assert stiction_static > 0.0
    controller.omega_left = -5.0
    controller.omega_right = -5.0
    stiction_rolling = controller._compute_stiction(2.0)
    assert stiction_rolling == 0.0


def test_straight_line_heading_hold_resists_drift():
    controller = PIDController()
    controller.update_odometry(-0.5, 0.5, 0.05)
    left, right, _, _ = controller.compute(0.0, 0.0, 0.0, 0.0, 0.0, 0.01)
    assert left - right > 0.0


def test_offset_relative_quasi_steady_learns_large_trim():
    controller = PIDController()
    controller.pitch_trim = 0.030
    controller.robot_pos = 0.05
    controller.compute(0.055, 0.0, 0.0, 0.0, 0.0, 0.01)
    assert controller.pitch_trim > 0.030


def test_turn_direction_reversal_resets_integral():
    controller = PIDController()
    for _ in range(25):
        controller.update_odometry(0.0, 0.0, 0.01)
        controller.compute(0.0, 0.0, 0.0, 0.0, -1.2, 0.01)
    assert controller.turn_integral < -0.05
    controller.compute(0.0, 0.0, 0.0, 0.0, 1.2, 0.01)
    assert controller.turn_integral > 0.0


def test_pid_trim_gain_override_and_validation(monkeypatch: pytest.MonkeyPatch, tmp_path: Path):
    for key in ("DOB_PARAMS_FILE", "PID_PARAMS_FILE", "LQI_GAINS_FILE", "PID_TRIM_GAIN"):
        monkeypatch.delenv(key, raising=False)

    pid_file = tmp_path / "pid_5.json"
    pid_file.write_text(
        json.dumps(
            {
                "KP_VOLT": float(CONFIG.control.kp_volt),
                "KD_VOLT": float(CONFIG.control.kd_volt),
                "KV_VEL": float(CONFIG.control.kv_vel),
                "KP_POS": float(CONFIG.control.kp_pos),
                "KP_VEL_DRIVE": float(CONFIG.control.kp_vel_drive),
            }
        ),
        encoding="utf-8",
    )
    monkeypatch.setenv("PID_PARAMS_FILE", str(pid_file))
    monkeypatch.setenv("PID_TRIM_GAIN", "0.24")
    # Saf constructor env degiskenlerinden etkilenmemeli; from_env() yuklemelidir
    assert PIDController().KI_VEL_TRIM == pytest.approx(CONFIG.control.ki_vel_trim)
    pid = PIDController.from_env()
    assert pid.KI_VEL_TRIM == pytest.approx(0.24)

    monkeypatch.setenv("PID_TRIM_GAIN", "0.0")
    pid_zero = PIDController.from_env()
    assert pid_zero.KI_VEL_TRIM == pytest.approx(0.0)

    for bad_trim in ("-0.01", "nan", "inf", "abc"):
        monkeypatch.setenv("PID_TRIM_GAIN", bad_trim)
        with pytest.raises(ValueError):
            PIDController.from_env()


def test_turn_params_file_env_override_and_validation(monkeypatch: pytest.MonkeyPatch, tmp_path: Path):
    monkeypatch.delenv("TURN_PARAMS_FILE", raising=False)

    t_ok = tmp_path / "turn_ok.json"
    t_ok.write_text(
        json.dumps(
            {
                "kp_turn": 0.95,
                "ki_turn": 4.5,
                "kp_yaw_hold": 2.1,
                "turn_friction_tanh_gain": 7.0,
                "turn_damping_ke_ratio": 0.0,
            }
        ),
        encoding="utf-8",
    )
    monkeypatch.setenv("TURN_PARAMS_FILE", str(t_ok))
    assert PIDController(CONFIG).KP_TURN == pytest.approx(CONFIG.control.kp_turn)
    pid = PIDController.from_env(CONFIG)
    assert pid.KP_TURN == pytest.approx(0.95)
    assert pid.KI_TURN == pytest.approx(4.5)
    assert pid.kp_yaw_hold == pytest.approx(2.1)
    assert pid.turn_friction_tanh_gain == pytest.approx(7.0)
    assert pid.turn_damping_ke_ratio == pytest.approx(0.0)

    for bad in ({}, {"unknown": 1.0}, {"kp_turn": 0.0}, {"turn_damping_ke_ratio": -0.1}, {"ki_turn": True}):
        t_bad = tmp_path / "turn_bad.json"
        t_bad.write_text(json.dumps(bad), encoding="utf-8")
        monkeypatch.setenv("TURN_PARAMS_FILE", str(t_bad))
        with pytest.raises(ValueError):
            PIDController.from_env(CONFIG)


def test_pid_params_validation_trim_odometry_reanchor_and_yaw_clamp(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
):
    for key in ("PID_PARAMS_FILE", "PID_TRIM_GAIN", "TURN_PARAMS_FILE", "DOB_PARAMS_FILE"):
        monkeypatch.delenv(key, raising=False)

    # 1. PID_PARAMS_FILE gecersiz yukleme durumlari
    base_pid = {
        "KP_VOLT": float(CONFIG.control.kp_volt),
        "KD_VOLT": float(CONFIG.control.kd_volt),
        "KV_VEL": float(CONFIG.control.kv_vel),
        "KP_POS": float(CONFIG.control.kp_pos),
        "KP_VEL_DRIVE": float(CONFIG.control.kp_vel_drive),
    }
    bad_payloads = [
        {"KP_VOLT": 1.0},  # eksik anahtar
        {**base_pid, "EXTRA": 1.0},  # fazla anahtar
        {**base_pid, "KP_VOLT": True},  # bool reddi
        {**base_pid, "KP_VOLT": float("nan")},
        {**base_pid, "KD_VOLT": -0.5},
    ]
    for bad in bad_payloads:
        p = tmp_path / "bad_pid.json"
        p.write_text(json.dumps(bad), encoding="utf-8")
        monkeypatch.setenv("PID_PARAMS_FILE", str(p))
        with pytest.raises(ValueError):
            PIDController.from_env(CONFIG)
    monkeypatch.delenv("PID_PARAMS_FILE", raising=False)

    # 2. Surus trimi DOB acik/kapali + doyum geri sarma (unwind) + hold DOB 0.25x
    pid_off = PIDController(RobotConfig(control=ControlConfig(enable_dob=False)))
    pid_on = PIDController(RobotConfig(control=ControlConfig(enable_dob=True)))
    pid_off.filtered_vel = 0.16
    pid_on.filtered_vel = 0.16
    pid_off.compute(0.0, 0.0, 0.20, 0.20, 0.0, 0.01)
    pid_on.compute(0.0, 0.0, 0.20, 0.20, 0.0, 0.01)
    assert pid_off.pitch_trim < 0.0
    assert pid_on.pitch_trim == pytest.approx(0.0)

    # Doyumda ters isaretli trim_err unwind etmeli
    pid_off.last_pitch_target = CONFIG.control.max_total_pitch_target
    pid_off.pitch_trim = 0.02
    pid_off.filtered_vel = 0.15  # trim_err = -0.05 -> trim_err * pitch_trim < 0
    pid_off.compute(0.0, 0.0, 0.20, 0.20, 0.0, 0.01)
    assert pid_off.pitch_trim < 0.02

    # Hold DOB 0.25x koordinasyonu
    h_off = PIDController(RobotConfig(control=ControlConfig(enable_dob=False)))
    h_on = PIDController(RobotConfig(control=ControlConfig(enable_dob=True)))
    h_off.robot_pos = 0.05
    h_on.robot_pos = 0.05
    h_off.compute(0.0, 0.0, 0.0, 0.0, 0.0, 0.01)
    h_on.compute(0.0, 0.0, 0.0, 0.0, 0.0, 0.01)
    assert h_on.pitch_trim == pytest.approx(0.25 * h_off.pitch_trim, abs=1e-7)

    # 3. v_battery_meas dusus / <= 0 yedegi ve pitch_rate != 0 odometri telafisi
    pid_batt = PIDController(CONFIG)
    _, _, pwm_nom, _ = pid_batt.compute(-0.10, 0.0, 0.0, 0.0, 0.0, 0.01, v_battery_meas=12.0)
    pid_low = PIDController(CONFIG)
    _, _, pwm_sag, _ = pid_low.compute(-0.10, 0.0, 0.0, 0.0, 0.0, 0.01, v_battery_meas=9.0)
    _, _, pwm_bad, _ = pid_batt.compute(-0.10, 0.0, 0.0, 0.0, 0.0, 0.01, v_battery_meas=-1.0)
    assert abs(pwm_sag) > abs(pwm_nom)
    assert pwm_bad == pwm_nom

    pid_odo = PIDController(CONFIG)
    vel_pr = pid_odo.update_odometry(0.0, 0.0, 0.01, pitch_rate=-1.0)
    assert pid_odo.raw_vel == pytest.approx(CONFIG.mechanics.wheel_radius * 1.0, abs=1e-6)
    assert vel_pr > 0.0

    # 4. Hiz-tetiklemeli kayan cipa (_apply_sliding_reanchor), negatif tasma ve yaw_hold_max_err kirpmasi
    pid_anch = PIDController(CONFIG)
    pid_anch.is_holding_pos = True
    pid_anch.robot_pos = 0.0
    pid_anch.target_pos = -0.30
    pid_anch.filtered_vel = CONFIG.control.hold_reanchor_vel + 0.05
    err_pos = pid_anch._apply_sliding_reanchor(0.03)
    assert err_pos == pytest.approx(CONFIG.control.hold_max_pos_err, abs=1e-6)
    pid_anch.robot_pos = -0.50
    pid_anch.filtered_vel = 0.0
    err_neg = pid_anch._apply_sliding_reanchor(0.01)
    assert err_neg == pytest.approx(-CONFIG.control.hold_max_pos_err, abs=1e-6)
    assert pid_anch.target_pos == pytest.approx(-0.50 + CONFIG.control.hold_max_pos_err, abs=1e-6)

    pid_yaw = PIDController(CONFIG)
    pid_yaw.yaw_diff = 1.0
    pid_yaw.target_yaw_diff = 0.0
    pid_yaw.compute(0.0, 0.0, 0.0, 0.0, 0.0, 0.01)
    assert pid_yaw.target_yaw_diff == pytest.approx(1.0 - CONFIG.control.yaw_hold_max_err, abs=1e-6)
