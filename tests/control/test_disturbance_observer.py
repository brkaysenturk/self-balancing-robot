"""
Paylaşılan Açısal-Momentum Bozucu Gözlemleyicisi (DisturbanceObserver) birim testleri.
"""

import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from self_balancing_robot import (
    CONFIG,
    ControlConfig,
    DisturbanceObserver,
    LQIController,
    PIDController,
    RobotConfig,
)


class DisturbanceObserverTests(unittest.TestCase):
    def test_disabled_dob_returns_zero_and_preserves_baseline_controllers(self):
        cfg_off = RobotConfig(control=ControlConfig(enable_dob=False))
        pid = PIDController(cfg_off)
        lqi = LQIController(cfg_off)

        dob = DisturbanceObserver(cfg_off)
        self.assertEqual(dob.update(v_raw=0.15, pitch_angle=-0.02, pitch_rate=0.05, dt=0.01), 0.0)

        pid.update_odometry(-2.0, -2.0, 0.01)
        lqi.update_odometry(-2.0, -2.0, 0.01)
        v_l_pid, v_r_pid, _, _ = pid.compute(-0.02, 0.01, 0.0, 0.0, 0.0, 0.01)
        v_l_lqi, v_r_lqi, _, _ = lqi.compute(-0.02, 0.01, 0.0, 0.0, 0.0, 0.01)

        self.assertAlmostEqual(pid.dob.d_theta_hat, 0.0, places=9)
        self.assertAlmostEqual(lqi.dob.d_theta_hat, 0.0, places=9)
        self.assertLess(v_l_pid, 0.0)
        self.assertLess(v_r_pid, 0.0)
        self.assertLess(v_l_lqi, 0.0)
        self.assertLess(v_r_lqi, 0.0)

    def test_enabled_dob_estimates_constant_tilt_offset_under_momentum_balance(self):
        # Gercek +1.0 deg (+0.01745 rad) ileri kayik egim varken IMU 0.0 okudugunda:
        # d_t(c_v * v) = +d_theta_true => v_dot = d_theta_true / c_v
        cfg_on = RobotConfig(control=ControlConfig(enable_dob=True, dob_omega=2.0, dob_q_omega=4.0))
        dob = DisturbanceObserver(cfg_on)

        d_theta_true = math.radians(1.0)
        v_dot = d_theta_true / CONFIG.control.dob_c_v
        v_raw = 0.0
        dt = 0.01
        for _ in range(500):  # 5.0 saniye (> 9 zaman sabiti)
            v_raw += v_dot * dt
            d_hat = dob.update(v_raw=v_raw, pitch_angle=0.0, pitch_rate=0.0, dt=dt)

        self.assertAlmostEqual(d_hat, d_theta_true, delta=1e-3)

    def test_dob_clamps_excessive_disturbance_and_bumpless_toggle(self):
        cfg_off = RobotConfig(control=ControlConfig(enable_dob=False, dob_max_angle_rad=0.04))
        dob = DisturbanceObserver(cfg_off)

        # Yuksek hizda acildiginda anlik sicrama 0 olmali
        dob.set_enabled(True, v_raw=0.25, pitch_rate=-0.30)
        first = dob.update(v_raw=0.25, pitch_angle=0.0, pitch_rate=-0.30, dt=0.01)
        self.assertAlmostEqual(first, 0.0, places=4)

        # Cok buyuk ivmelenmede ust sinir asilmamali
        v_raw = 0.25
        for _ in range(300):
            v_raw += 2.0 * 0.01
            out = dob.update(v_raw=v_raw, pitch_angle=0.0, pitch_rate=0.0, dt=0.01)
        self.assertLessEqual(abs(out), 0.04 + 1e-9)

        # sync_from durum devri ve kapatma sifirlamasi
        clone = DisturbanceObserver(cfg_off)
        clone.sync_from(dob)
        self.assertTrue(clone.enabled)
        self.assertAlmostEqual(clone.d_theta_hat, out, places=9)
        clone.set_enabled(False)
        self.assertEqual(clone.update(v_raw=0.5, pitch_angle=-0.1, pitch_rate=0.0, dt=0.01), 0.0)

    def test_dob_saturation_anti_windup_recovers_promptly(self):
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

        # 0.08 rad (> 0.0365 tavani) bozucu altinda 3 saniye suruldugunde anti-windup z_dob'u sarmalamamali
        d_true = 0.08
        v_dot = d_true / cfg_on.control.dob_c_v
        v_raw = 0.0
        for _ in range(300):
            v_raw += v_dot * 0.01
            out = dob.update(v_raw=v_raw, pitch_angle=0.0, pitch_rate=0.0, dt=0.01)
        self.assertAlmostEqual(out, 0.0365, places=4)

        # Bozucu ortadan kalktiginda (ivme = 0) kestirim takili kalmadan hemen dusmeye baslamali
        out_after = dob.update(v_raw=v_raw, pitch_angle=0.0, pitch_rate=0.0, dt=0.01)
        for _ in range(25):
            out_after = dob.update(v_raw=v_raw, pitch_angle=0.0, pitch_rate=0.0, dt=0.01)
        self.assertLess(out_after, 0.030)


if __name__ == "__main__":
    unittest.main()
