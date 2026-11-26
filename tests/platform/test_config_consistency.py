"""SSOT (Single Source of Truth) CONFIG, ESP32 C++, LQI JSON ve Webots dunyasi tutarlilik testleri."""

import json
import math
from pathlib import Path
import re
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from analysis.controllers.lqi.design_lqi import design_lqi
from self_balancing_robot import (
    CONFIG,
    ControlConfig,
    DCMotorModel,
    DisturbanceObserver,
    FusionConfig,
    HardwarePlantConfig,
    HardwarePlantModel,
    HomingConfig,
    IRHomingController,
    LQIController,
    MechanicsConfig,
    MotorConfig,
    PIDController,
    RobotConfig,
    SensorFusion,
)

ROOT = Path(__file__).resolve().parents[2]


def _parse_robot_config_h(path: Path) -> dict[str, float]:
    """`robot_config.h` aktif (#else dalindaki) #define sayisal sabitlerini ayiklar."""
    text = path.read_text(encoding="utf-8")
    # HARDWARE_BRINGUP_SAFE_GAINS == 0 dalini secmek icin #if HARDWARE_BRINGUP_SAFE_GAINS ... #else ... #endif blogunu temizle
    text = re.sub(
        r"#if\s+HARDWARE_BRINGUP_SAFE_GAINS.*?#else",
        "",
        text,
        flags=re.DOTALL,
    )
    defines: dict[str, float] = {}
    for m in re.finditer(r"^\s*#define\s+(\w+)\s+([^\s/]+)", text, re.MULTILINE):
        name, raw = m.group(1), m.group(2)
        if raw in ("true", "false"):
            defines[name] = 1.0 if raw == "true" else 0.0
            continue
        cleaned = raw.rstrip("fUL")
        try:
            defines[name] = float(cleaned)
        except ValueError:
            pass
    return defines


class ConfigConsistencyTests(unittest.TestCase):
    def test_ssot_config_instance_and_component_defaults(self):
        """Tum alt bilesenlerin CONFIG SSOT degerlerini eksiksiz okudugunu dogrular."""
        self.assertIsInstance(CONFIG, RobotConfig)
        self.assertIsInstance(CONFIG.mechanics, MechanicsConfig)
        self.assertIsInstance(CONFIG.control, ControlConfig)
        self.assertIsInstance(CONFIG.motor, MotorConfig)
        self.assertIsInstance(CONFIG.fusion, FusionConfig)
        self.assertIsInstance(CONFIG.homing, HomingConfig)
        self.assertIsInstance(CONFIG.hardware, HardwarePlantConfig)

        controller = PIDController()
        motor = DCMotorModel()
        fusion = SensorFusion()
        homing = IRHomingController()
        hw_plant = HardwarePlantModel()

        self.assertIs(controller.cfg, CONFIG)
        self.assertIs(homing.cfg, CONFIG)
        self.assertIs(hw_plant.cfg, CONFIG)
        self.assertIsInstance(controller.motor, DCMotorModel)

        # 1. Mekanik ve Geriye Donuk Kisayollar
        self.assertTrue(math.isclose(CONFIG.WHEEL_RADIUS, CONFIG.mechanics.wheel_radius, abs_tol=1e-9))
        self.assertTrue(math.isclose(CONFIG.TRACK_WIDTH, CONFIG.mechanics.track_width, abs_tol=1e-9))
        self.assertTrue(math.isclose(CONFIG.FALL_LIMIT_DEG, CONFIG.mechanics.fall_limit_deg, abs_tol=1e-9))
        self.assertTrue(math.isclose(CONFIG.DRIVE_SPEED, CONFIG.mechanics.drive_speed, abs_tol=1e-9))
        self.assertTrue(math.isclose(CONFIG.TURN_SPEED, CONFIG.mechanics.turn_speed, abs_tol=1e-9))
        self.assertTrue(math.isclose(CONFIG.GYRO_NOISE_STD, CONFIG.fusion.gyro_noise_std, abs_tol=1e-9))
        self.assertTrue(math.isclose(CONFIG.ACCEL_NOISE_STD, CONFIG.fusion.accel_noise_std, abs_tol=1e-9))

        # 2. Kaskad PID, LQI & PI Donus Kontrolcu SSOT (tum ControlConfig alanlari)
        lqi = LQIController()
        self.assertTrue(math.isclose(controller.KP_VOLT, CONFIG.control.kp_volt, abs_tol=1e-6))
        self.assertTrue(math.isclose(controller.KD_VOLT, CONFIG.control.kd_volt, abs_tol=1e-6))
        self.assertTrue(math.isclose(controller.KV_VEL, CONFIG.control.kv_vel, abs_tol=1e-6))
        self.assertTrue(math.isclose(controller.KP_POS, CONFIG.control.kp_pos, abs_tol=1e-6))
        self.assertTrue(math.isclose(controller.KP_VEL_DRIVE, CONFIG.control.kp_vel_drive, abs_tol=1e-6))
        self.assertTrue(math.isclose(controller.KI_VEL_TRIM, CONFIG.control.ki_vel_trim, abs_tol=1e-6))
        self.assertTrue(math.isclose(controller.MAX_PITCH_TRIM, CONFIG.control.max_pitch_trim, abs_tol=1e-6))
        self.assertTrue(math.isclose(controller.MAX_PITCH_TARGET, CONFIG.control.max_pitch_target, abs_tol=1e-6))
        self.assertTrue(math.isclose(controller.MAX_TOTAL_PITCH_TARGET, CONFIG.control.max_total_pitch_target, abs_tol=1e-6))
        self.assertTrue(math.isclose(controller.hold_cmd_threshold, CONFIG.control.hold_cmd_threshold, abs_tol=1e-6))
        self.assertTrue(math.isclose(controller.hold_vel_threshold, CONFIG.control.hold_vel_threshold, abs_tol=1e-6))
        self.assertTrue(math.isclose(controller.hold_max_pos_err, CONFIG.control.hold_max_pos_err, abs_tol=1e-6))
        self.assertTrue(math.isclose(controller.hold_reanchor_vel, CONFIG.control.hold_reanchor_vel, abs_tol=1e-6))
        self.assertTrue(math.isclose(controller.odometry_vel_alpha, CONFIG.control.odometry_vel_alpha, abs_tol=1e-6))
        self.assertTrue(math.isclose(controller.stiction_tanh_gain, CONFIG.control.stiction_tanh_gain, abs_tol=1e-6))
        self.assertTrue(math.isclose(controller.KP_TURN, CONFIG.control.kp_turn, abs_tol=1e-6))
        self.assertTrue(math.isclose(controller.KI_TURN, CONFIG.control.ki_turn, abs_tol=1e-6))
        self.assertTrue(math.isclose(controller.kp_yaw_hold, CONFIG.control.kp_yaw_hold, abs_tol=1e-6))
        self.assertTrue(math.isclose(controller.yaw_hold_max_err, CONFIG.control.yaw_hold_max_err, abs_tol=1e-6))
        self.assertTrue(math.isclose(controller.MAX_TURN_VOLTS, CONFIG.control.max_turn_volts, abs_tol=1e-6))
        self.assertTrue(math.isclose(controller.turn_integral_limit, CONFIG.control.turn_integral_limit, abs_tol=1e-6))
        self.assertTrue(math.isclose(controller.turn_friction_tanh_gain, CONFIG.control.turn_friction_tanh_gain, abs_tol=1e-6))
        self.assertTrue(math.isclose(controller.turn_damping_ke_ratio, CONFIG.control.turn_damping_ke_ratio, abs_tol=1e-6))
        self.assertTrue(math.isclose(controller.back_emf_ff_ratio, CONFIG.control.back_emf_ff_ratio, abs_tol=1e-6))
        self.assertTrue(math.isclose(lqi.k_x, CONFIG.control.lqi_k_x, abs_tol=1e-6))
        self.assertTrue(math.isclose(lqi.k_v, CONFIG.control.lqi_k_v, abs_tol=1e-6))
        self.assertTrue(math.isclose(lqi.k_theta, CONFIG.control.lqi_k_theta, abs_tol=1e-6))
        self.assertTrue(math.isclose(lqi.k_theta_dot, CONFIG.control.lqi_k_theta_dot, abs_tol=1e-6))
        self.assertTrue(math.isclose(lqi.k_i, CONFIG.control.lqi_k_i, abs_tol=1e-6))
        self.assertTrue(math.isclose(motor.max_pwm, 1023.0, abs_tol=1e-6))

        # 3. DC Motor & TB6612 Surucu SSOT
        self.assertTrue(math.isclose(motor.v_battery, CONFIG.motor.v_battery, abs_tol=1e-6))
        self.assertTrue(math.isclose(motor.r_armature, CONFIG.motor.r_armature, abs_tol=1e-6))
        self.assertTrue(math.isclose(motor.driver_resistance, CONFIG.motor.driver_resistance, abs_tol=1e-6))
        self.assertTrue(math.isclose(motor.gear_ratio, CONFIG.motor.gear_ratio, abs_tol=1e-6))
        self.assertTrue(math.isclose(motor.kt_motor, CONFIG.motor.kt_motor, abs_tol=1e-6))
        self.assertTrue(math.isclose(motor.ke_motor, CONFIG.motor.ke_motor, abs_tol=1e-6))
        self.assertTrue(math.isclose(motor.efficiency, CONFIG.motor.efficiency, abs_tol=1e-6))
        self.assertTrue(math.isclose(motor.coulomb_friction, CONFIG.motor.coulomb_friction, abs_tol=1e-6))
        self.assertTrue(math.isclose(motor.viscous_friction, CONFIG.motor.viscous_friction, abs_tol=1e-6))
        self.assertTrue(math.isclose(motor.deadband_volts, CONFIG.motor.deadband_volts, abs_tol=1e-6))
        self.assertTrue(math.isclose(motor.breakaway_omega, CONFIG.motor.breakaway_omega, abs_tol=1e-6))
        self.assertTrue(math.isclose(motor.coulomb_tanh_gain, CONFIG.motor.coulomb_tanh_gain, abs_tol=1e-6))
        self.assertTrue(math.isclose(motor.zoh_friction_slope, CONFIG.motor.zoh_friction_slope, abs_tol=1e-6))
        self.assertTrue(math.isclose(motor.i_no_load, CONFIG.motor.i_no_load, abs_tol=1e-6))
        self.assertTrue(math.isclose(motor.max_torque, CONFIG.motor.max_torque, abs_tol=1e-6))

        # 4. Kalman Sensor Fuzyonu (SensorFusion) & HardwarePlantModel SSOT
        self.assertTrue(math.isclose(fusion.rate_ema_alpha, CONFIG.fusion.rate_ema_alpha, abs_tol=1e-6))
        self.assertTrue(math.isclose(fusion.min_accel_z_g, CONFIG.fusion.min_accel_z_g, abs_tol=1e-6))
        self.assertTrue(math.isclose(fusion.kf_q_angle, CONFIG.fusion.kf_q_angle, abs_tol=1e-9))
        self.assertTrue(math.isclose(fusion.kf_q_bias, CONFIG.fusion.kf_q_bias, abs_tol=1e-9))
        self.assertTrue(math.isclose(fusion.kf_r_accel, CONFIG.fusion.kf_r_accel, abs_tol=1e-6))
        self.assertTrue(math.isclose(fusion.imu_height_m, CONFIG.fusion.imu_height_m, abs_tol=1e-6))

        self.assertEqual(hw_plant.enabled, CONFIG.hardware.enabled)
        self.assertTrue(math.isclose(hw_plant.imu_delay_s, CONFIG.hardware.imu_delay_s, abs_tol=1e-9))
        self.assertTrue(math.isclose(hw_plant.actuator_tau_s, CONFIG.hardware.actuator_tau_s, abs_tol=1e-9))
        self.assertTrue(math.isclose(hw_plant.gearbox_backlash_deg, CONFIG.hardware.gearbox_backlash_deg, abs_tol=1e-9))
        self.assertTrue(math.isclose(hw_plant.encoder_ppr, CONFIG.hardware.encoder_ppr, abs_tol=1e-9))
        self.assertTrue(math.isclose(hw_plant.battery_internal_r, CONFIG.hardware.battery_internal_r, abs_tol=1e-9))
        self.assertTrue(math.isclose(hw_plant.gyro_bias_init_rads, CONFIG.hardware.gyro_bias_init_rads, abs_tol=1e-9))
        self.assertTrue(math.isclose(hw_plant.com_offset_x_m, CONFIG.hardware.com_offset_x_m, abs_tol=1e-9))
        self.assertTrue(math.isclose(hw_plant.com_offset_y_m, CONFIG.hardware.com_offset_y_m, abs_tol=1e-9))
        self.assertTrue(math.isclose(hw_plant.com_offset_z_m, CONFIG.hardware.com_offset_z_m, abs_tol=1e-9))
        self.assertTrue(math.isclose(hw_plant.motor_asymmetry, CONFIG.hardware.motor_asymmetry, abs_tol=1e-9))

        # 4b. Ortak Bozucu Gozlemleyici (DisturbanceObserver) SSOT
        dob = DisturbanceObserver()
        self.assertEqual(dob.enabled, CONFIG.control.enable_dob)
        self.assertTrue(math.isclose(dob.omega, CONFIG.control.dob_omega, abs_tol=1e-6))
        self.assertTrue(math.isclose(dob.q_omega, CONFIG.control.dob_q_omega, abs_tol=1e-6))
        self.assertTrue(math.isclose(dob.max_slew_rad_s, CONFIG.control.dob_max_slew_rad_s, abs_tol=1e-6))
        self.assertTrue(math.isclose(dob.max_angle_rad, CONFIG.control.dob_max_angle_rad, abs_tol=1e-6))
        self.assertTrue(math.isclose(dob.c_v, CONFIG.control.dob_c_v, abs_tol=1e-6))
        self.assertTrue(math.isclose(dob.c_w, CONFIG.control.dob_c_w, abs_tol=1e-6))

        # 5. Ozel RobotConfig ile motor parametrelerinin PIDController'a aktarimi
        custom_cfg = RobotConfig(motor=MotorConfig(v_battery=11.1))
        custom_controller = PIDController(cfg=custom_cfg)
        self.assertTrue(math.isclose(custom_controller.motor.v_battery, 11.1, abs_tol=1e-6))

    def test_python_esp32_robot_config_h_parity(self):
        """Python SSOT CONFIG ile ESP32 C++ `robot_config.h` sabitleri birebir eslesmelidir."""
        defines = _parse_robot_config_h(ROOT / "esp32" / "robot" / "include" / "robot_config.h")
        pairs = (
            ("WHEEL_RADIUS_M", CONFIG.mechanics.wheel_radius),
            ("TRACK_WIDTH_M", CONFIG.mechanics.track_width),
            ("FALL_LIMIT_DEG", CONFIG.mechanics.fall_limit_deg),
            ("DRIVE_SPEED_MPS", CONFIG.mechanics.drive_speed),
            ("TURN_SPEED_RADPS", CONFIG.mechanics.turn_speed),
            ("KP_VOLT", CONFIG.control.kp_volt),
            ("KD_VOLT", CONFIG.control.kd_volt),
            ("KV_VEL", CONFIG.control.kv_vel),
            ("KP_POS", CONFIG.control.kp_pos),
            ("KP_VEL_DRIVE", CONFIG.control.kp_vel_drive),
            ("KI_VEL_TRIM", CONFIG.control.ki_vel_trim),
            ("LQI_K_X", CONFIG.control.lqi_k_x),
            ("LQI_K_V", CONFIG.control.lqi_k_v),
            ("LQI_K_THETA", CONFIG.control.lqi_k_theta),
            ("LQI_K_THETA_DOT", CONFIG.control.lqi_k_theta_dot),
            ("LQI_K_I", CONFIG.control.lqi_k_i),
            ("ENABLE_DOB_DEFAULT", float(CONFIG.control.enable_dob)),
            ("DOB_OMEGA", CONFIG.control.dob_omega),
            ("DOB_Q_OMEGA", CONFIG.control.dob_q_omega),
            ("DOB_MAX_SLEW_RAD_S", CONFIG.control.dob_max_slew_rad_s),
            ("DOB_MAX_ANGLE_RAD", CONFIG.control.dob_max_angle_rad),
            ("DOB_C_V", CONFIG.control.dob_c_v),
            ("DOB_C_W", CONFIG.control.dob_c_w),
            ("MAX_PITCH_TARGET_RAD", CONFIG.control.max_pitch_target),
            ("MAX_PITCH_TRIM_RAD", CONFIG.control.max_pitch_trim),
            ("MAX_TOTAL_PITCH_TARGET_RAD", CONFIG.control.max_total_pitch_target),
            ("HOLD_CMD_THRESHOLD_MPS", CONFIG.control.hold_cmd_threshold),
            ("HOLD_VEL_THRESHOLD_MPS", CONFIG.control.hold_vel_threshold),
            ("HOLD_MAX_POS_ERR_M", CONFIG.control.hold_max_pos_err),
            ("HOLD_REANCHOR_VEL_MPS", CONFIG.control.hold_reanchor_vel),
            ("ODOMETRY_VEL_ALPHA", CONFIG.control.odometry_vel_alpha),
            ("STICTION_TANH_GAIN", CONFIG.control.stiction_tanh_gain),
            ("BREAKAWAY_OMEGA_RADPS", CONFIG.motor.breakaway_omega),
            ("BACK_EMF_FF_RATIO", CONFIG.control.back_emf_ff_ratio),
            ("KP_TURN", CONFIG.control.kp_turn),
            ("KI_TURN", CONFIG.control.ki_turn),
            ("KP_YAW_HOLD", CONFIG.control.kp_yaw_hold),
            ("YAW_HOLD_MAX_ERR_RAD", CONFIG.control.yaw_hold_max_err),
            ("MAX_TURN_VOLTS", CONFIG.control.max_turn_volts),
            ("TURN_INTEGRAL_LIMIT", CONFIG.control.turn_integral_limit),
            ("TURN_FRICTION_TANH_GAIN", CONFIG.control.turn_friction_tanh_gain),
            ("TURN_DAMPING_KE_RATIO", CONFIG.control.turn_damping_ke_ratio),
            ("CMD_VEL_ALPHA", CONFIG.control.cmd_vel_alpha),
            ("CMD_TURN_ALPHA", CONFIG.control.cmd_turn_alpha),
            ("V_BATTERY_NOMINAL", CONFIG.motor.v_battery),
            ("R_ARMATURE", CONFIG.motor.r_armature),
            ("DRIVER_RESISTANCE", CONFIG.motor.driver_resistance),
            ("GEAR_RATIO", CONFIG.motor.gear_ratio),
            ("KT_MOTOR", CONFIG.motor.kt_motor),
            ("KE_MOTOR", CONFIG.motor.ke_motor),
            ("GEAR_EFFICIENCY", CONFIG.motor.efficiency),
            ("COULOMB_FRICTION_NM", CONFIG.motor.coulomb_friction),
            ("VISCOUS_FRICTION_NMS", CONFIG.motor.viscous_friction),
            ("DEADBAND_VOLTS", CONFIG.motor.deadband_volts),
            ("MAX_PWM_VALUE", CONFIG.motor.max_pwm),
            ("RATE_EMA_ALPHA", CONFIG.fusion.rate_ema_alpha),
            ("MIN_ACCEL_Z_G", CONFIG.fusion.min_accel_z_g),
            ("KF_Q_ANGLE", CONFIG.fusion.kf_q_angle),
            ("KF_Q_BIAS", CONFIG.fusion.kf_q_bias),
            ("KF_R_ACCEL", CONFIG.fusion.kf_r_accel),
            ("IMU_HEIGHT_M", CONFIG.fusion.imu_height_m),
            ("PITCH_TRIM_STATIC_DEG", 0.0),
            ("HOMING_CRUISE_SPEED_MPS", CONFIG.homing.cruise_speed_mps),
            ("HOMING_CREEP_SPEED_MPS", CONFIG.homing.creep_speed_mps),
            ("HOMING_SEARCH_TURN_RATE", CONFIG.homing.search_turn_rate),
            ("HOMING_KP_IR_TURN", CONFIG.homing.kp_ir_turn),
            ("HOMING_KP_BEARING_TURN", CONFIG.homing.kp_bearing_turn),
            ("HOMING_MAX_TURN_RATE", CONFIG.homing.max_homing_turn_rate),
            ("ENCODER_PPR_1X", CONFIG.hardware.encoder_ppr / 4.0),
        )
        for c_name, py_val in pairs:
            self.assertIn(c_name, defines, f"Missing C++ macro: {c_name}")
            self.assertTrue(
                math.isclose(defines[c_name], float(py_val), rel_tol=1e-5, abs_tol=1e-7),
                f"Parity mismatch for {c_name}: C++={defines[c_name]} vs Python={py_val}",
            )

    def test_lqi_gains_json_and_design_parity(self):
        """`lqi_gains.json` ve `design_lqi()` ciktilari CONFIG.control.lqi_* ile uyusmalidir."""
        gains_json = json.loads((ROOT / "analysis" / "controllers" / "lqi" / "lqi_gains.json").read_text(encoding="utf-8"))
        designed = design_lqi()
        for key, cfg_val in (
            ("k_x", CONFIG.control.lqi_k_x),
            ("k_v", CONFIG.control.lqi_k_v),
            ("k_theta", CONFIG.control.lqi_k_theta),
            ("k_theta_dot", CONFIG.control.lqi_k_theta_dot),
            ("k_i", CONFIG.control.lqi_k_i),
        ):
            self.assertAlmostEqual(float(gains_json[key]), cfg_val, places=4)
            self.assertAlmostEqual(float(designed[key]), cfg_val, places=4)

    def test_webots_world_ssot_parity(self):
        """Webots dunyasi zaman adimi, motor tavan torku, IMU ve TSOP yerlesimi CONFIG ile eslesmelidir."""
        world = (ROOT / "webots" / "worlds" / "self_balancing_robot.wbt").read_text(encoding="utf-8")
        self.assertIn("basicTimeStep 10", world)
        self.assertEqual(
            len(re.findall(rf"maxTorque\s+{CONFIG.motor.max_torque:.1f}", world)),
            2,
        )
        imu_h = f"{CONFIG.fusion.imu_height_m:.3f}"
        for dev in ("imu", "gyro", "accel"):
            self.assertRegex(world, rf'name\s+"{dev}"\s+translation\s+0\s+0\s+{imu_h}')
        half_span = 0.5 * CONFIG.homing.receiver_spacing_m
        fwd_off = CONFIG.homing.receiver_forward_offset_m
        self.assertRegex(world, rf'name\s+"tsop_left"\s+translation\s+-{half_span:.4f}\s+{fwd_off:.3f}')
        self.assertRegex(world, rf'name\s+"tsop_right"\s+translation\s+{half_span:.4f}\s+{fwd_off:.3f}')

    def test_every_config_field_is_read(self):
        """SSOT: her CONFIG alt veri sinifi alani uretim kodunda en az bir kez okunmalidir."""
        sources = []
        for pattern in ("self_balancing_robot/**/*.py", "webots/controllers/**/*.py", "analysis/**/*.py"):
            for path in ROOT.glob(pattern):
                if path.name == "config.py":
                    continue
                sources.append(path.read_text(encoding="utf-8", errors="ignore"))
        blob = "\n".join(sources)

        cfg_text = (ROOT / "self_balancing_robot" / "config.py").read_text(encoding="utf-8")
        unused = []
        section = None
        for line in cfg_text.splitlines():
            match = re.match(r"class (\w+)Config", line)
            if match:
                section_name = match.group(1)
                section = None if section_name == "Robot" else section_name.lower()
                continue
            field = re.match(r"\s+(\w+):\s", line)
            if field and section:
                name = field.group(1)
                if not re.search(r"\." + re.escape(name) + r"\b", blob):
                    unused.append(f"{section}.{name}")
        self.assertEqual(unused, [], f"Unused CONFIG fields: {unused}")


if __name__ == "__main__":
    unittest.main()
