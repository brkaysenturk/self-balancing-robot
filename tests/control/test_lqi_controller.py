"""
5-durumlu ayrık zamanlı LQI (DARE) tasarım ve kontrolcü birim testleri.
"""

from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from analysis.controllers.lqi.design_lqi import design_lqi
from self_balancing_robot import CONFIG, ControlConfig, LQIController, PIDController, RobotConfig


class LQIControllerTests(unittest.TestCase):
    def test_dare_design_yields_schur_stable_positive_gains(self):
        design = design_lqi()
        self.assertLess(design["spectral_radius"], 1.0)
        self.assertTrue(all(eig < 1.0 for eig in design["eigenvalues_abs"]))
        for key in ("k_x", "k_v", "k_theta", "k_theta_dot", "k_i"):
            self.assertGreater(design[key], 0.0)

    def test_forward_tilt_sign_convention_matches_webots(self):
        lqi = LQIController(CONFIG)
        # Webots'ta pitch_angle < 0 govdenin one egilmesidir; yakalamak icin u_volts < 0 uretilmelidir
        v_left, v_right, _, _ = lqi.compute(
            pitch_angle=-0.05,
            filtered_rate=-0.10,
            target_velocity=0.0,
            desired_v=0.0,
            turn_command=0.0,
            dt=0.01,
        )
        self.assertLess(v_left, 0.0)
        self.assertLess(v_right, 0.0)

    def test_integral_state_learns_offset_and_clamps_against_windup(self):
        lqi = LQIController(CONFIG)
        # Sabit konum hatasi altinda 5. integral durumu z_integral artmali ve tavan sinirina dayanmalidir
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
        self.assertGreater(lqi.z_integral, 0.0)
        self.assertLessEqual(lqi.z_integral, z_max + 1e-9)

    def test_balance_saturation_prevents_turn_windup_and_bumpless_sync(self):
        pid = PIDController(CONFIG)
        pid.robot_pos = 0.42
        pid.target_pos = 0.42
        pid.filtered_vel = 0.05
        pid.pitch_trim = 0.015
        pid.turn_integral = 0.85

        lqi = LQIController(CONFIG)
        lqi.sync_from(pid)
        self.assertAlmostEqual(lqi.robot_pos, 0.42)
        self.assertAlmostEqual(lqi.target_pos, 0.42)
        self.assertAlmostEqual(lqi.filtered_vel, 0.05)
        self.assertAlmostEqual(lqi.turn_integral, 0.85)
        self.assertAlmostEqual(
            lqi.k_i * lqi.z_integral,
            lqi.k_theta * pid.pitch_trim,
            places=5,
        )

        # Denge noktasinda (pitch == pitch_trim, v=0) PID <-> LQI gecisinde sifir voltaj sicramasi
        pid_eq = PIDController(CONFIG)
        pid_eq.pitch_trim = 0.018
        lqi_eq = LQIController(CONFIG)
        lqi_eq.sync_from(pid_eq)
        v_pid = pid_eq.compute(0.018, 0.0, 0.0, 0.0, 0.0, 0.01)[0]
        v_lqi = lqi_eq.compute(0.018, 0.0, 0.0, 0.0, 0.0, 0.01)[0]
        self.assertAlmostEqual(v_pid, 0.0, places=5)
        self.assertAlmostEqual(v_lqi, 0.0, places=5)

        pid_back = PIDController(CONFIG)
        pid_back.sync_from(lqi_eq)
        self.assertAlmostEqual(pid_back.pitch_trim, 0.018, places=5)
        v_back = pid_back.compute(0.018, 0.0, 0.0, 0.0, 0.0, 0.01)[0]
        self.assertAlmostEqual(v_back, 0.0, places=5)

        # Buyuk egimle tam gerilim doyumunda donus integrali sarmalanmamali
        lqi.turn_integral = 0.0
        lqi.compute(
            pitch_angle=-0.35,
            filtered_rate=0.0,
            target_velocity=0.0,
            desired_v=0.0,
            turn_command=1.2,
            dt=0.01,
        )
        self.assertAlmostEqual(lqi.turn_integral, 0.0, places=6)

    def test_lqi_driving_integral_and_dob_hold_coordination(self):
        lqi_no_dob = LQIController(RobotConfig(control=ControlConfig(enable_dob=False)))
        lqi_no_dob.filtered_vel = 0.17  # 0.20 m/s hedefinin altinda kalici hiz hatasi
        lqi_no_dob.compute(0.0, 0.0, 0.20, 0.20, 0.0, 0.01)
        self.assertLess(lqi_no_dob.z_integral, 0.0)

        lqi_hold_off = LQIController(RobotConfig(control=ControlConfig(enable_dob=False)))
        lqi_hold_on = LQIController(RobotConfig(control=ControlConfig(enable_dob=True)))
        lqi_hold_off.robot_pos = 0.05
        lqi_hold_on.robot_pos = 0.05
        lqi_hold_off.compute(0.0, 0.0, 0.0, 0.0, 0.0, 0.01)
        lqi_hold_on.compute(0.0, 0.0, 0.0, 0.0, 0.0, 0.01)
        self.assertAlmostEqual(lqi_hold_on.z_integral, 0.50 * lqi_hold_off.z_integral, places=6)


if __name__ == "__main__":
    unittest.main()
