"""Donanim faz gecikmesi, disli boslugu, enkoder nicemlemesi ve pil cokmesi testleri."""

import math

import pytest

from self_balancing_robot import CONFIG, DCMotorModel, HardwarePlantModel


def test_imu_fractional_delay_and_gyro_bias():
    plant = HardwarePlantModel(
        CONFIG,
        imu_delay_s=0.005,
        gyro_bias_init_rads=0.01,
    )
    g0, ay0, _ = plant.filter_imu(0.0, 0.0, 9.81, 0.01)
    assert g0 == pytest.approx(0.01, abs=1e-6)
    assert ay0 == pytest.approx(0.0, abs=1e-6)

    g1, ay1, _ = plant.filter_imu(1.0, 2.0, 9.81, 0.01)
    assert g1 == pytest.approx(0.51, abs=1e-6)
    assert ay1 == pytest.approx(1.0, abs=1e-6)

    g2, ay2, _ = plant.filter_imu(1.0, 2.0, 9.81, 0.01)
    assert g2 == pytest.approx(1.01, abs=1e-6)
    assert ay2 == pytest.approx(2.0, abs=1e-6)


def test_encoder_quantization_1320_ppr():
    plant = HardwarePlantModel(CONFIG, encoder_ppr=1320.0)
    tick_rad = (2.0 * math.pi) / 1320.0
    q = plant.quantize_encoder(1.4 * tick_rad)
    assert q == pytest.approx(tick_rad, abs=1e-9)

    bypass = HardwarePlantModel(CONFIG, encoder_ppr=0.0)
    assert bypass.quantize_encoder(1.4 * tick_rad) == pytest.approx(1.4 * tick_rad, abs=1e-9)


def test_actuator_lag_battery_sag_and_gearbox_backlash():
    motor = DCMotorModel()
    ideal = HardwarePlantModel(
        CONFIG,
        actuator_tau_s=0.0,
        gearbox_backlash_deg=0.0,
        battery_internal_r=0.0,
    )
    real = HardwarePlantModel(
        CONFIG,
        actuator_tau_s=0.003,
        gearbox_backlash_deg=1.5,
        battery_internal_r=0.20,
    )
    tl_id, _, _, _, vb_id = ideal.step_actuators(6.0, 6.0, 0.0, 0.0, 0.01, motor, 12.0)
    tl_re, _, _, _, vb_re = real.step_actuators(6.0, 6.0, 0.0, 0.0, 0.01, motor, 12.0)
    assert vb_id == pytest.approx(12.0, abs=1e-6)
    assert vb_re == 12.0
    assert tl_re < tl_id

    for _ in range(8):
        tl_re, _, _, _, vb_re = real.step_actuators(6.0, 6.0, 2.0, 2.0, 0.01, motor, 12.0)
    assert tl_re > 0.20
    assert vb_re < 12.0

    beta = 0.5 * math.radians(1.5)
    assert real._play_left == pytest.approx(beta, abs=1e-6)

    tl_id_rev, _, _, _, _ = ideal.step_actuators(-6.0, -6.0, 2.0, 2.0, 0.01, motor, 12.0)
    tl_rev, _, _, _, _ = real.step_actuators(-6.0, -6.0, 2.0, 2.0, 0.01, motor, 12.0)
    assert tl_rev > tl_id_rev

    gentle = HardwarePlantModel(
        CONFIG,
        actuator_tau_s=0.0,
        gearbox_backlash_deg=3.0,
        battery_internal_r=0.0,
    )
    tl_g0, _, _, _, _ = gentle.step_actuators(0.8, 0.8, 0.0, 0.0, 0.01, motor, 12.0)
    assert tl_g0 == 0.0
    assert gentle._play_left > 0.0
    assert gentle._play_left < 0.5 * math.radians(3.0)

    real.reset()
    assert real._last_i_batt == 0.0
    assert real._play_left == 0.0


def test_from_env_uses_realistic_config_defaults():
    default_plant = HardwarePlantModel.from_env(CONFIG, {})
    assert default_plant.imu_delay_s == pytest.approx(CONFIG.fusion.imu_delay_s, abs=1e-9)
    assert default_plant.actuator_tau_s == pytest.approx(CONFIG.motor.actuator_tau_s, abs=1e-9)
    assert default_plant.gearbox_backlash_deg == pytest.approx(CONFIG.motor.gearbox_backlash_deg, abs=1e-9)
    assert default_plant.encoder_ppr == pytest.approx(CONFIG.motor.encoder_ppr, abs=1e-9)
    assert default_plant.battery_internal_r == pytest.approx(CONFIG.motor.battery_internal_r, abs=1e-9)


def test_com_offset_and_motor_asymmetry():
    env = {
        "DOMAIN_COM_OFFSET_X_MM": "4.0",
        "DOMAIN_COM_OFFSET_Y_MM": "-3.5",
        "DOMAIN_COM_OFFSET_Z_MM": "8.0",
        "DOMAIN_MOTOR_ASYMMETRY": "0.06",
    }
    plant = HardwarePlantModel.from_env(CONFIG, env)
    assert plant.com_offset_x_m == pytest.approx(0.004, abs=1e-9)
    assert plant.com_offset_y_m == pytest.approx(-0.0035, abs=1e-9)
    assert plant.com_offset_z_m == pytest.approx(0.008, abs=1e-9)
    assert plant.motor_asymmetry == pytest.approx(0.06, abs=1e-9)

    shifted = plant.shifted_center_of_mass([0.0, 0.0, 0.055])
    assert shifted[0] == pytest.approx(0.004, abs=1e-9)
    assert shifted[1] == pytest.approx(-0.0035, abs=1e-9)
    assert shifted[2] == pytest.approx(0.063, abs=1e-9)

    motor = DCMotorModel()
    tl, tr, _, _, _ = plant.step_actuators(6.0, 6.0, 0.0, 0.0, 0.01, motor, 12.0)
    assert tl > tr
    assert tl / tr == pytest.approx(1.06 / 0.94, abs=1e-5)

    clamped_plant = HardwarePlantModel(CONFIG, motor_asymmetry=0.90)
    assert clamped_plant.motor_asymmetry == pytest.approx(0.30, abs=1e-9)


def test_hardware_plant_edge_delays_battery_floor_zero_torque_backlash_and_neg_asymmetry():
    motor = DCMotorModel()

    # 1. imu_delay_s == 0 / dt <= 0 dogrudan gecis
    no_delay = HardwarePlantModel(CONFIG, imu_delay_s=0.0, gyro_bias_init_rads=0.02)
    assert no_delay.filter_imu(0.10, 0.20, 9.81, 0.01) == pytest.approx((0.12, 0.20, 9.81))
    exact_int = HardwarePlantModel(CONFIG, imu_delay_s=0.02, gyro_bias_init_rads=0.0)
    exact_int.filter_imu(0.0, 0.0, 9.81, 0.01)
    assert exact_int.filter_imu(0.5, 0.5, 9.81, 0.01)[0] == pytest.approx(0.0)
    assert exact_int.filter_imu(1.0, 1.0, 9.81, 0.01)[0] == pytest.approx(0.0)
    assert exact_int.filter_imu(1.5, 1.5, 9.81, 0.01)[0] == pytest.approx(0.5)

    # 2. Pil cokme alt siniri (6.0 V floor)
    sag_plant = HardwarePlantModel(
        CONFIG, actuator_tau_s=0.0, gearbox_backlash_deg=0.0, battery_internal_r=5.0
    )
    sag_plant._last_i_batt = 3.0
    _, _, _, _, v_loaded = sag_plant.step_actuators(10.0, 10.0, 0.0, 0.0, 0.01, motor, 7.0)
    assert v_loaded == pytest.approx(6.0, abs=1e-9)

    # 3. Sifir torkta backlash play konumu korunmali
    tau_zero, play_held = HardwarePlantModel._apply_wheel_backlash(0.0, 1.0, play=0.005, beta=0.02, dt=0.01)
    assert tau_zero == 0.0 and play_held == pytest.approx(0.005)

    # 4. Negatif motor_asymmetry alt kirpmasi (-0.30)
    neg_asym = HardwarePlantModel(CONFIG, motor_asymmetry=-0.95)
    assert neg_asym.motor_asymmetry == pytest.approx(-0.30, abs=1e-9)
    tl, tr, _, _, _ = neg_asym.step_actuators(6.0, 6.0, 0.0, 0.0, 0.01, motor, 12.0)
    assert tl < tr
