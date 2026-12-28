"""
Simülasyon gürültü üretiminden bağımsız, deterministik tamamlayıcı filtre birim testleri.
"""

import json
import math
from pathlib import Path
import random

import pytest

from self_balancing_robot import CONFIG, SensorFusion


def test_tilt_and_reset():
    fusion = SensorFusion()
    theta = 0.1
    inputs = (0.0, 9.81 * math.sin(theta), 9.81 * math.cos(theta), 0.01)
    for _ in range(100):
        pitch, rate = fusion.update(*inputs)
        assert pitch == pytest.approx(theta)
        assert rate == 0.0
    fusion.reset()
    assert fusion.update(0.0, 0.0, 9.81, 0.01) == (0.0, 0.0)


def test_filter_does_not_consume_random_numbers():
    fusion = SensorFusion()
    state = random.getstate()
    fusion.update(0.2, 0.1, 9.81, 0.01)
    assert random.getstate() == state


def test_online_gyro_bias_estimation_and_linear_accel_compensation():
    fusion = SensorFusion()
    bias = 0.015
    for _ in range(400):
        pitch, _ = fusion.update(bias, 0.0, 9.81, 0.01)
    assert fusion.gyro_bias > 0.0
    assert abs(pitch) < 0.02

    # Yatay ivme (2.0 m/s^2) robot durgunken linear_accel_y ile telafi edilmelidir
    fusion.reset()
    fusion.update(0.0, 0.0, 9.81, 0.01)
    pitch_comp, _ = fusion.update(0.0, 2.0, 9.81, 0.01, linear_accel_y=2.0)
    assert pitch_comp == pytest.approx(0.0, abs=1e-6)


def test_lever_arm_tangential_compensation():
    """Sabit acisal ivme rampasi (5 rad/s^2) altinda kaldirac kolu telafisinin hatayi azalttigini dogrular."""
    alpha = 5.0
    dt = 0.01
    lever = CONFIG.fusion.imu_height_m
    fusion_comp = SensorFusion(imu_height_m=lever)
    fusion_uncomp = SensorFusion(imu_height_m=0.0)
    fusion_comp.update(0.0, 0.0, 9.81, dt)
    fusion_uncomp.update(0.0, 0.0, 9.81, dt)

    theta = 0.0
    pitch_comp = 0.0
    pitch_uncomp = 0.0
    for k in range(1, 31):
        t = k * dt
        omega = alpha * t
        theta = 0.5 * alpha * (t ** 2)
        ay = 9.81 * math.sin(theta) - lever * alpha
        az = 9.81 * math.cos(theta) - lever * (omega ** 2)
        pitch_comp, _ = fusion_comp.update(omega, ay, az, dt)
        pitch_uncomp, _ = fusion_uncomp.update(omega, ay, az, dt)

    err_comp = abs(pitch_comp - theta)
    err_uncomp = abs(pitch_uncomp - theta)
    assert fusion_comp.alpha_est > 4.0
    assert err_comp < 0.01
    assert err_comp < 0.25 * err_uncomp


def test_fusion_params_file_env_override_and_validation(monkeypatch: pytest.MonkeyPatch, tmp_path: Path):
    monkeypatch.delenv("FUSION_PARAMS_FILE", raising=False)

    f_ok = tmp_path / "fusion_ok.json"
    f_ok.write_text(
        json.dumps(
            {
                "kf_q_angle": 1.2e-5,
                "kf_q_bias": 3.0e-7,
                "kf_r_accel": 0.035,
                "rate_ema_alpha": 0.65,
            }
        ),
        encoding="utf-8",
    )
    monkeypatch.setenv("FUSION_PARAMS_FILE", str(f_ok))
    assert SensorFusion.from_config(CONFIG).kf_r_accel == pytest.approx(CONFIG.fusion.kf_r_accel)
    fus = SensorFusion.from_env(CONFIG)
    assert fus.kf_q_angle == pytest.approx(1.2e-5)
    assert fus.kf_q_bias == pytest.approx(3.0e-7)
    assert fus.kf_r_accel == pytest.approx(0.035)
    assert fus.rate_ema_alpha == pytest.approx(0.65)

    for bad in ({}, {"unknown": 0.5}, {"rate_ema_alpha": 1.5}, {"kf_r_accel": -0.1}, {"kf_q_angle": True}):
        f_bad = tmp_path / "fusion_bad.json"
        f_bad.write_text(json.dumps(bad), encoding="utf-8")
        monkeypatch.setenv("FUSION_PARAMS_FILE", str(f_bad))
        with pytest.raises(ValueError):
            SensorFusion.from_env(CONFIG)


def test_sensor_fusion_edge_guards_clamps_and_adaptive_r_eff():
    # 1. accel_z tekillik korumasi (|accel_z| <= min_accel_z_g -> 0.0 baslangic) ve dt <= 1e-4 korumasi
    sf = SensorFusion.from_config(CONFIG)
    p0, _ = sf.update(0.0, 5.0, 0.001, 0.01)
    assert p0 == 0.0

    sf.update(0.2, 0.0, 9.81, 1e-5)
    assert sf.alpha_est == 0.0

    # 2. gyro_bias +/-0.05 rad/s siniri ve kovaryans 1e-9 alt tabani
    sf_lim = SensorFusion.from_config(CONFIG)
    sf_lim.update(0.0, 0.0, 9.81, 0.01)
    sf_lim.gyro_bias = 0.0499
    sf_lim.p01 = -1e-2
    sf_lim.p10 = -1e-2
    sf_lim.p11 = 1e-12
    sf_lim.p00 = 1e-12
    sf_lim.update(-5.0, -5.0, 9.81, 0.01)
    assert -0.05 <= sf_lim.gyro_bias <= 0.05
    assert sf_lim.p00 >= 1e-9 and sf_lim.p11 >= 1e-9

    # 3. Adaptif r_eff darbe/ivme kapisi: yuksek linear_accel_y ivmesi Kalman inovasyon adimini kisitlar
    sf_quiet = SensorFusion.from_config(CONFIG)
    sf_shock = SensorFusion.from_config(CONFIG)
    sf_quiet.update(0.0, 0.0, 9.81, 0.01)
    sf_shock.update(0.0, 0.0, 9.81, 0.01)
    p_q, _ = sf_quiet.update(0.0, 0.8, 9.81, 0.01, linear_accel_y=0.0)
    p_s, _ = sf_shock.update(0.0, 0.8 + 2.0 * math.cos(0.0), 9.81, 0.01, linear_accel_y=2.0)
    assert abs(p_s) < abs(p_q)


def test_kalman_large_innovation_cap_recovers_pitch():
    """Buyuk inovasyon (0.5 rad) sonrasinda r_eff tavani sayesinde aci kestirimi ivmeolcere geri donmelidir."""
    sf = SensorFusion.from_config(CONFIG)
    sf.update(0.0, 0.0, 9.81, 0.01)
    # Tahmin sifirda kalirken gercek ivmeolcer acisi 0.5 rad olarak gozleniyor
    sf.pitch_est = 0.0
    p_prev = 0.0
    ay = 9.81 * math.sin(0.5)
    az = 9.81 * math.cos(0.5)
    for _ in range(150):
        p_cur, _ = sf.update(0.0, ay, az, 0.01)
        assert p_cur >= p_prev - 1e-9
        p_prev = p_cur
    # Sinirsiz r_eff olsaydi (~278x ceza) cok yavas suruklenirdi; 25x tavanla belirgin yakinsar
    assert sf.pitch_est > 0.25
