"""Üretim kaskad PID denge, PI dönüş kontrolcüsü ve ters EMK ileri beslemesi birim testleri."""

from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from self_balancing_robot.pid_controller import PIDController


class PIDControllerTests(unittest.TestCase):
    def test_balance_saturation_prevents_turn_windup(self):
        controller = PIDController()
        for _ in range(500):
            left, right, _, _ = controller.compute(1.0, 0.0, 0.0, 0.0, 1.2, 0.01)
            self.assertEqual(left, right)
        self.assertEqual(controller.turn_integral, 0.0)

    def test_feedback_reduces_voltage_when_turning_too_fast(self):
        slow = PIDController()
        fast = PIDController()
        slow.update_odometry(0.0, 0.0, 0.01)
        fast.update_odometry(-5.0, 5.0, 0.01)

        l1, r1, _, _ = slow.compute(0.0, 0.0, 0.0, 0.0, 1.2, 0.01)
        l2, r2, _, _ = fast.compute(0.0, 0.0, 0.0, 0.0, 1.2, 0.01)

        # Tekerlek başına ters EMK ileri beslemesi çıkarıldıktan sonra geri besleme düzeltmesini karşılaştır
        correction_fast = (r2 - l2) - 0.85 * fast.motor.ke_wheel * (fast.omega_right - fast.omega_left)
        self.assertLess(correction_fast, r1 - l1)

        fast.reset()
        self.assertEqual(fast.turn_omega, 0.0)
        self.assertEqual(fast.turn_integral, 0.0)

    def test_feedforward_uses_each_wheel_speed_and_limits_final_voltage(self):
        controller = PIDController()
        # Simetrik hızlar doğrusal odometriyi ve denge komutunu sıfırda tutar
        controller.update_odometry(-1.0, 1.0, 0.01)
        left, right, pwm_left, pwm_right = controller.compute(0.0, 0.0, 0.0, 0.0, 0.0, 0.01)

        self.assertAlmostEqual((left + right) / 2.0, 0.0)
        # PI sönümleme + küçük yonelim tutma düzeltmesi + ters EMK ileri beslemesi
        expected_right = (
            -(controller.KP_TURN * controller.turn_omega + (controller.kp_yaw_hold + 0.25 * controller.KI_TURN * 0.01) * 0.01)
            + 0.85 * controller.motor.ke_wheel
        )
        self.assertAlmostEqual(right, expected_right, places=6)
        self.assertEqual(pwm_left, controller.motor.voltage_to_pwm(left))
        self.assertEqual(pwm_right, controller.motor.voltage_to_pwm(right))

        controller.update_odometry(-100.0, 100.0, 0.01)
        left, right, pwm_left, pwm_right = controller.compute(0.0, 0.0, 0.0, 0.0, 0.0, 0.01)
        self.assertEqual((left, right), (-12.0, 12.0))
        self.assertEqual((pwm_left, pwm_right), (-1023, 1023))

        controller.reset()
        self.assertEqual((controller.omega_left, controller.omega_right), (0.0, 0.0))
        self.assertEqual(controller.compute(0.0, 0.0, 0.0, 0.0, 0.0, 0.01), (0.0, 0.0, 0, 0))

    def test_hold_hysteresis_and_pitch_trim_learning(self):
        controller = PIDController()
        # Surus yokken yuksek hiz bozucusunda dahi konum tutmadan dusmemeli (histerezis)
        for _ in range(50):
            controller.update_odometry(-2.0, -2.0, 0.01)  # +0.085 m/s ileri suruklenme
            controller.compute(0.0, 0.0, 0.0, 0.0, 0.0, 0.01)
        self.assertTrue(controller.is_holding_pos)
        self.assertGreater(controller.pitch_trim, 0.0)

    def test_sliding_leash_reanchor_continuity(self):
        controller = PIDController()
        controller.robot_pos = controller.hold_max_pos_err + 0.04
        pos_err = controller._apply_sliding_reanchor(0.01)
        self.assertAlmostEqual(pos_err, controller.hold_max_pos_err)
        self.assertAlmostEqual(controller.target_pos, 0.04)

    def test_speed_gated_stiction_fades_out_when_rolling(self):
        controller = PIDController()
        stiction_static = controller._compute_stiction(2.0)
        self.assertGreater(stiction_static, 0.0)
        controller.omega_left = -5.0
        controller.omega_right = -5.0
        stiction_rolling = controller._compute_stiction(2.0)
        self.assertEqual(stiction_rolling, 0.0)

    def test_straight_line_heading_hold_resists_drift(self):
        controller = PIDController()
        controller.update_odometry(-0.5, 0.5, 0.05)  # +turn_omega -> +yaw_diff drift
        left, right, _, _ = controller.compute(0.0, 0.0, 0.0, 0.0, 0.0, 0.01)
        # Sag yonelim sapmasini kapatmak icin sola donduren diferansiyel gerilim uretilmeli
        self.assertGreater(left - right, 0.0)

    def test_offset_relative_quasi_steady_learns_large_trim(self):
        controller = PIDController()
        controller.pitch_trim = 0.030
        controller.robot_pos = 0.05
        # Ham aci 0.055 rad (>0.045), ancak trim ofsetine gore farki 0.025 < 0.045
        controller.compute(0.055, 0.0, 0.0, 0.0, 0.0, 0.01)
        self.assertGreater(controller.pitch_trim, 0.030)

    def test_turn_direction_reversal_resets_integral(self):
        controller = PIDController()
        for _ in range(25):
            controller.update_odometry(0.0, 0.0, 0.01)
            controller.compute(0.0, 0.0, 0.0, 0.0, -1.2, 0.01)
        self.assertLess(controller.turn_integral, -0.05)
        # Sifirdan gecmeden dogrudan ters yone (+1.2) donus komutu integral birikimini sifirlar
        controller.compute(0.0, 0.0, 0.0, 0.0, 1.2, 0.01)
        self.assertGreater(controller.turn_integral, 0.0)


if __name__ == "__main__":
    unittest.main()
