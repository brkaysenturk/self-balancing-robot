"""
Webots'tan bağımsız DC motor ve TB6612 sürücü elektriksel model birim testleri.
"""

import pytest

from self_balancing_robot.dc_motor_model import DCMotorModel


def test_voltage_increases_stall_torque():
    motor = DCMotorModel()
    low, _ = motor.compute_torque(6.0, 0.0)
    high, _ = motor.compute_torque(12.0, 0.0)
    assert high > low
    assert high > 0.32


def test_back_emf_and_short_brake():
    motor = DCMotorModel()
    _, stationary = motor.compute_torque(6.0, 0.0)
    _, moving = motor.compute_torque(6.0, 10.0)
    torque, current = motor.compute_torque(0.0, 10.0)
    assert moving < stationary
    assert torque < 0.0
    assert current < 0.0


def test_direction_symmetry():
    motor = DCMotorModel()
    positive = motor.compute_torque(6.0, 10.0)
    negative = motor.compute_torque(-6.0, -10.0)
    for a, b in zip(positive, negative, strict=True):
        assert a == pytest.approx(-b)


def test_pwm_resolution():
    motor = DCMotorModel()
    for requested in (-12.0, -1.23, 0.0, 3.14, 12.0):
        actual = motor.pwm_to_voltage(motor.voltage_to_pwm(requested))
        assert abs(actual - requested) <= 12.0 / 2046.0 + 1e-12


def test_current_regulation_is_opt_in():
    free = DCMotorModel()
    limited = DCMotorModel(max_current=1.0)
    assert free.compute_torque(12.0, 0.0)[1] > 1.0
    assert limited.compute_torque(12.0, 0.0)[1] == 1.0


def test_estimate_battery_current_accounts_for_logic_and_no_load():
    motor = DCMotorModel()
    idle_i = motor.estimate_battery_current(0.0, 0.0, 0.0, 0.0)
    drive_i = motor.estimate_battery_current(3.0, 0.5, 3.0, 0.5)
    assert idle_i > 0.15
    assert drive_i > idle_i


def test_motor_validation_stribeck_deadband_breakaway_and_pwm_clamping():
    # 1. Parametre dogrulama ValueError yollari
    with pytest.raises(ValueError, match="positive"):
        DCMotorModel(v_battery=0.0)
    with pytest.raises(ValueError, match="driver resistance or efficiency"):
        DCMotorModel(efficiency=1.2)
    with pytest.raises(ValueError, match="Current limit"):
        DCMotorModel(max_current=0.0)

    # 2. Stribeck/Karnopp deadband quartic bolgesi ve breakaway hiz harmani
    m = DCMotorModel()
    # deadband icinde kuartik olcekleme (lineer degil, V^5 mertebesinde dusuk)
    tau_half_db, _ = m.compute_torque(0.5 * m.deadband_volts, 0.0)
    tau_full_db, _ = m.compute_torque(m.deadband_volts, 0.0)
    assert 0.0 < tau_half_db < 0.1 * tau_full_db
    # 0 < omega < breakaway_omega bolgesinde statik+dinamik karisim
    tau_zero_w, _ = m.compute_torque(6.0, 0.0)
    tau_mid_w, _ = m.compute_torque(6.0, 0.5 * m.breakaway_omega)
    assert tau_zero_w != tau_mid_w

    # 3. Ozel/gecersiz v_battery_meas ile pwm_to_voltage / voltage_to_pwm ve tasma kirpmasi
    assert m.pwm_to_voltage(m.max_pwm * 3.0, v_battery_meas=10.0) == pytest.approx(10.0)
    assert m.pwm_to_voltage(-m.max_pwm, v_battery_meas=-2.0) == pytest.approx(-m.v_battery)
    assert m.voltage_to_pwm(50.0, v_battery_meas=10.0) == int(m.max_pwm)
    assert m.voltage_to_pwm(6.0, v_battery_meas=0.0) == m.voltage_to_pwm(6.0)
