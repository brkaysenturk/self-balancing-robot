"""
Simülasyon gürültü üretiminden bağımsız, deterministik tamamlayıcı filtre birim testleri.
"""

import math
from pathlib import Path
import random
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from self_balancing_robot.sensor_fusion import SensorFusion


class SensorFusionTests(unittest.TestCase):
    def test_tilt_and_reset(self):
        fusion = SensorFusion()
        theta = 0.1
        inputs = (0.0, 9.81 * math.sin(theta), 9.81 * math.cos(theta), 0.01)
        for _ in range(100):
            pitch, rate = fusion.update(*inputs)
            self.assertAlmostEqual(pitch, theta)
            self.assertEqual(rate, 0.0)
        fusion.reset()
        self.assertEqual(fusion.update(0.0, 0.0, 9.81, 0.01), (0.0, 0.0))

    def test_filter_does_not_consume_random_numbers(self):
        fusion = SensorFusion()
        state = random.getstate()
        fusion.update(0.2, 0.1, 9.81, 0.01)
        self.assertEqual(random.getstate(), state)

    def test_online_gyro_bias_estimation_and_linear_accel_compensation(self):
        fusion = SensorFusion()
        bias = 0.015
        for _ in range(400):
            pitch, rate = fusion.update(bias, 0.0, 9.81, 0.01)
        self.assertGreater(fusion.gyro_bias, 0.0)
        self.assertLess(abs(pitch), 0.02)

        # Yatay ivme (2.0 m/s^2) robot durgunken linear_accel_y ile telafi edilmelidir
        fusion.reset()
        fusion.update(0.0, 0.0, 9.81, 0.01)
        pitch_comp, _ = fusion.update(0.0, 2.0, 9.81, 0.01, linear_accel_y=2.0)
        self.assertAlmostEqual(pitch_comp, 0.0, places=6)

    def test_lever_arm_tangential_compensation(self):
        fusion = SensorFusion()
        fusion.update(0.0, 0.0, 9.81, 0.01)
        # Yuksek acisal ivme (10 rad/s^2 -> alpha_est = 3 rad/s^2 ilk adimda, L=0.083 m)
        # tegetsel ivmesi (-L * alpha) ivmeolcer Y eksenini eksi ceker; telafi egimi temiz tutar
        for _ in range(10):
            pitch, _ = fusion.update(0.1, -fusion.imu_height_m * 10.0, 9.81, 0.01)
        self.assertLess(abs(pitch), 0.05)


if __name__ == "__main__":
    unittest.main()
