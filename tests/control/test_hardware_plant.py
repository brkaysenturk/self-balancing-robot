"""Donanim faz gecikmesi, disli boslugu, enkoder nicemlemesi ve pil cokmesi testleri."""

import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from self_balancing_robot import CONFIG, DCMotorModel, HardwarePlantModel


class HardwarePlantModelTests(unittest.TestCase):
    def test_imu_fractional_delay_and_gyro_bias(self):
        plant = HardwarePlantModel(
            CONFIG,
            imu_delay_s=0.005,
            gyro_bias_init_rads=0.01,
        )
        # Ilk ornek tamponu doldurur; step 2'de 5 ms (0.5 adim) gecikmeyle ara deger vermeli
        g0, ay0, _ = plant.filter_imu(0.0, 0.0, 9.81, 0.01)
        self.assertAlmostEqual(g0, 0.01, places=6)
        self.assertAlmostEqual(ay0, 0.0, places=6)

        g1, ay1, _ = plant.filter_imu(1.0, 2.0, 9.81, 0.01)
        self.assertAlmostEqual(g1, 0.51, places=6)
        self.assertAlmostEqual(ay1, 1.0, places=6)

        g2, ay2, _ = plant.filter_imu(1.0, 2.0, 9.81, 0.01)
        self.assertAlmostEqual(g2, 1.01, places=6)
        self.assertAlmostEqual(ay2, 2.0, places=6)

    def test_encoder_quantization_1320_ppr(self):
        plant = HardwarePlantModel(CONFIG, encoder_ppr=1320.0)
        tick_rad = (2.0 * math.pi) / 1320.0
        q = plant.quantize_encoder(1.4 * tick_rad)
        self.assertAlmostEqual(q, tick_rad, places=9)

        bypass = HardwarePlantModel(CONFIG, encoder_ppr=0.0)
        self.assertAlmostEqual(bypass.quantize_encoder(1.4 * tick_rad), 1.4 * tick_rad, places=9)

    def test_actuator_lag_battery_sag_and_gearbox_backlash(self):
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
        # Yuksek komutta ilk adimda 1.5 deg disli boslugu gecilirken tork gecikmeli/kisitli iletilir
        tl_id, _, _, _, vb_id = ideal.step_actuators(6.0, 6.0, 0.0, 0.0, 0.01, motor, 12.0)
        tl_re, _, _, _, vb_re = real.step_actuators(6.0, 6.0, 0.0, 0.0, 0.01, motor, 12.0)
        self.assertAlmostEqual(vb_id, 12.0, places=6)
        self.assertEqual(vb_re, 12.0)  # ilk adimda prev i_batt=0
        self.assertLess(tl_re, tl_id)

        # Bir sonraki adimda disli tam temas kurar ve yuk akimi pil gerilimini dusurur
        for _ in range(8):
            tl_re, _, _, _, vb_re = real.step_actuators(6.0, 6.0, 2.0, 2.0, 0.01, motor, 12.0)
        self.assertGreater(tl_re, 0.20)
        self.assertLess(vb_re, 12.0)

        # Tek yonlu suruste tekerlek donerken bile disli temasi ayrilmamali (+beta'da kalmali)
        beta = 0.5 * math.radians(1.5)
        self.assertAlmostEqual(real._play_left, beta, places=6)

        # Ters yone ani tork uygulandiginda tam temas oncesi backlash + lag nedeniyle tork kisitlanmali
        tl_id_rev, _, _, _, _ = ideal.step_actuators(-6.0, -6.0, 2.0, 2.0, 0.01, motor, 12.0)
        tl_rev, _, _, _, _ = real.step_actuators(-6.0, -6.0, 2.0, 2.0, 0.01, motor, 12.0)
        self.assertGreater(tl_rev, tl_id_rev)

        # Dusuk kalkis geriliminde (0.8 V) backlash boslugunun tam asimi birden fazla adim alir
        gentle = HardwarePlantModel(
            CONFIG,
            actuator_tau_s=0.0,
            gearbox_backlash_deg=3.0,
            battery_internal_r=0.0,
        )
        tl_g0, _, _, _, _ = gentle.step_actuators(0.8, 0.8, 0.0, 0.0, 0.01, motor, 12.0)
        self.assertEqual(tl_g0, 0.0)
        self.assertGreater(gentle._play_left, 0.0)
        self.assertLess(gentle._play_left, 0.5 * math.radians(3.0))

        real.reset()
        self.assertEqual(real._last_i_batt, 0.0)
        self.assertEqual(real._play_left, 0.0)

    def test_from_env_uses_realistic_config_defaults(self):
        default_plant = HardwarePlantModel.from_env(CONFIG, {})
        self.assertAlmostEqual(default_plant.imu_delay_s, CONFIG.fusion.imu_delay_s, places=9)
        self.assertAlmostEqual(default_plant.actuator_tau_s, CONFIG.motor.actuator_tau_s, places=9)
        self.assertAlmostEqual(default_plant.gearbox_backlash_deg, CONFIG.motor.gearbox_backlash_deg, places=9)
        self.assertAlmostEqual(default_plant.encoder_ppr, CONFIG.motor.encoder_ppr, places=9)
        self.assertAlmostEqual(default_plant.battery_internal_r, CONFIG.motor.battery_internal_r, places=9)

    def test_com_offset_and_motor_asymmetry(self):
        env = {
            "DOMAIN_COM_OFFSET_X_MM": "4.0",
            "DOMAIN_COM_OFFSET_Y_MM": "-3.5",
            "DOMAIN_COM_OFFSET_Z_MM": "8.0",
            "DOMAIN_MOTOR_ASYMMETRY": "0.06",
        }
        plant = HardwarePlantModel.from_env(CONFIG, env)
        self.assertAlmostEqual(plant.com_offset_x_m, 0.004, places=9)
        self.assertAlmostEqual(plant.com_offset_y_m, -0.0035, places=9)
        self.assertAlmostEqual(plant.com_offset_z_m, 0.008, places=9)
        self.assertAlmostEqual(plant.motor_asymmetry, 0.06, places=9)

        shifted = plant.shifted_center_of_mass([0.0, 0.0, 0.055])
        self.assertAlmostEqual(shifted[0], 0.004, places=9)
        self.assertAlmostEqual(shifted[1], -0.0035, places=9)
        self.assertAlmostEqual(shifted[2], 0.063, places=9)

        motor = DCMotorModel()
        tl, tr, _, _, _ = plant.step_actuators(6.0, 6.0, 0.0, 0.0, 0.01, motor, 12.0)
        self.assertGreater(tl, tr)
        self.assertAlmostEqual(tl / tr, 1.06 / 0.94, places=5)

        clamped_plant = HardwarePlantModel(CONFIG, motor_asymmetry=0.90)
        self.assertAlmostEqual(clamped_plant.motor_asymmetry, 0.30, places=9)


if __name__ == "__main__":
    unittest.main()
