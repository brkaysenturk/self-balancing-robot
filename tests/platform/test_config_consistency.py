"""SSOT (Single Source of Truth) CONFIG, ESP32 C++, LQI JSON ve Webots dunyasi tutarlilik testleri."""

import ast
import json
import math
from pathlib import Path
import re

from self_balancing_robot import (
    CONFIG,
    ControlConfig,
    DCMotorModel,
    DisturbanceObserver,
    FusionConfig,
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
    """`robot_config.h` icindeki aktif #define sayisal sabitlerini ayiklar."""
    text = path.read_text(encoding="utf-8")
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


def test_ssot_config_instance_and_component_defaults():
    """Tum alt bilesenlerin CONFIG SSOT degerlerini eksiksiz okudugunu dogrular."""
    assert isinstance(CONFIG, RobotConfig)
    assert isinstance(CONFIG.mechanics, MechanicsConfig)
    assert isinstance(CONFIG.control, ControlConfig)
    assert isinstance(CONFIG.motor, MotorConfig)
    assert isinstance(CONFIG.fusion, FusionConfig)
    assert isinstance(CONFIG.homing, HomingConfig)

    controller = PIDController()
    motor = DCMotorModel()
    fusion = SensorFusion()
    homing = IRHomingController()
    hw_plant = HardwarePlantModel()

    assert controller.cfg is CONFIG
    assert homing.cfg is CONFIG
    assert hw_plant.cfg is CONFIG
    assert isinstance(controller.motor, DCMotorModel)

    # 1. Mekanik ve Geriye Donuk Kisayollar
    assert math.isclose(CONFIG.WHEEL_RADIUS, CONFIG.mechanics.wheel_radius, abs_tol=1e-9)
    assert math.isclose(CONFIG.TRACK_WIDTH, CONFIG.mechanics.track_width, abs_tol=1e-9)
    assert math.isclose(CONFIG.FALL_LIMIT_DEG, CONFIG.mechanics.fall_limit_deg, abs_tol=1e-9)
    assert math.isclose(CONFIG.DRIVE_SPEED, CONFIG.mechanics.drive_speed, abs_tol=1e-9)
    assert math.isclose(CONFIG.TURN_SPEED, CONFIG.mechanics.turn_speed, abs_tol=1e-9)
    assert math.isclose(CONFIG.GYRO_NOISE_STD, CONFIG.fusion.gyro_noise_std, abs_tol=1e-9)
    assert math.isclose(CONFIG.ACCEL_NOISE_STD, CONFIG.fusion.accel_noise_std, abs_tol=1e-9)

    # 2. Kaskad PID, LQI & PI Donus Kontrolcu SSOT (tum ControlConfig alanlari)
    lqi = LQIController()
    assert math.isclose(controller.KP_VOLT, CONFIG.control.kp_volt, abs_tol=1e-6)
    assert math.isclose(controller.KD_VOLT, CONFIG.control.kd_volt, abs_tol=1e-6)
    assert math.isclose(controller.KV_VEL, CONFIG.control.kv_vel, abs_tol=1e-6)
    assert math.isclose(controller.KP_POS, CONFIG.control.kp_pos, abs_tol=1e-6)
    assert math.isclose(controller.KP_VEL_DRIVE, CONFIG.control.kp_vel_drive, abs_tol=1e-6)
    assert math.isclose(controller.KI_VEL_TRIM, CONFIG.control.ki_vel_trim, abs_tol=1e-6)
    assert math.isclose(controller.MAX_PITCH_TRIM, CONFIG.control.max_pitch_trim, abs_tol=1e-6)
    assert math.isclose(controller.MAX_PITCH_TARGET, CONFIG.control.max_pitch_target, abs_tol=1e-6)
    assert math.isclose(controller.MAX_TOTAL_PITCH_TARGET, CONFIG.control.max_total_pitch_target, abs_tol=1e-6)
    assert math.isclose(controller.hold_cmd_threshold, CONFIG.control.hold_cmd_threshold, abs_tol=1e-6)
    assert math.isclose(controller.hold_vel_threshold, CONFIG.control.hold_vel_threshold, abs_tol=1e-6)
    assert math.isclose(controller.hold_max_pos_err, CONFIG.control.hold_max_pos_err, abs_tol=1e-6)
    assert math.isclose(controller.hold_reanchor_vel, CONFIG.control.hold_reanchor_vel, abs_tol=1e-6)
    assert math.isclose(controller.odometry_vel_alpha, CONFIG.control.odometry_vel_alpha, abs_tol=1e-6)
    assert math.isclose(controller.stiction_tanh_gain, CONFIG.control.stiction_tanh_gain, abs_tol=1e-6)
    assert math.isclose(controller.KP_TURN, CONFIG.control.kp_turn, abs_tol=1e-6)
    assert math.isclose(controller.KI_TURN, CONFIG.control.ki_turn, abs_tol=1e-6)
    assert math.isclose(controller.kp_yaw_hold, CONFIG.control.kp_yaw_hold, abs_tol=1e-6)
    assert math.isclose(controller.yaw_hold_max_err, CONFIG.control.yaw_hold_max_err, abs_tol=1e-6)
    assert math.isclose(controller.MAX_TURN_VOLTS, CONFIG.control.max_turn_volts, abs_tol=1e-6)
    assert math.isclose(controller.turn_integral_limit, CONFIG.control.turn_integral_limit, abs_tol=1e-6)
    assert math.isclose(controller.turn_friction_tanh_gain, CONFIG.control.turn_friction_tanh_gain, abs_tol=1e-6)
    assert math.isclose(controller.turn_damping_ke_ratio, CONFIG.control.turn_damping_ke_ratio, abs_tol=1e-6)
    assert math.isclose(controller.back_emf_ff_ratio, CONFIG.control.back_emf_ff_ratio, abs_tol=1e-6)
    assert math.isclose(lqi.k_x, CONFIG.control.lqi_k_x, abs_tol=1e-6)
    assert math.isclose(lqi.k_v, CONFIG.control.lqi_k_v, abs_tol=1e-6)
    assert math.isclose(lqi.k_theta, CONFIG.control.lqi_k_theta, abs_tol=1e-6)
    assert math.isclose(lqi.k_theta_dot, CONFIG.control.lqi_k_theta_dot, abs_tol=1e-6)
    assert math.isclose(lqi.k_i, CONFIG.control.lqi_k_i, abs_tol=1e-6)
    assert math.isclose(motor.max_pwm, 1023.0, abs_tol=1e-6)

    # 3. DC Motor & TB6612 Surucu SSOT
    assert math.isclose(motor.v_battery, CONFIG.motor.v_battery, abs_tol=1e-6)
    assert math.isclose(motor.r_armature, CONFIG.motor.r_armature, abs_tol=1e-6)
    assert math.isclose(motor.driver_resistance, CONFIG.motor.driver_resistance, abs_tol=1e-6)
    assert math.isclose(motor.gear_ratio, CONFIG.motor.gear_ratio, abs_tol=1e-6)
    assert math.isclose(motor.kt_motor, CONFIG.motor.kt_motor, abs_tol=1e-6)
    assert math.isclose(motor.ke_motor, CONFIG.motor.ke_motor, abs_tol=1e-6)
    assert math.isclose(motor.efficiency, CONFIG.motor.efficiency, abs_tol=1e-6)
    assert math.isclose(motor.coulomb_friction, CONFIG.motor.coulomb_friction, abs_tol=1e-6)
    assert math.isclose(motor.viscous_friction, CONFIG.motor.viscous_friction, abs_tol=1e-6)
    assert math.isclose(motor.deadband_volts, CONFIG.motor.deadband_volts, abs_tol=1e-6)
    assert math.isclose(motor.breakaway_omega, CONFIG.motor.breakaway_omega, abs_tol=1e-6)
    assert math.isclose(motor.coulomb_tanh_gain, CONFIG.motor.coulomb_tanh_gain, abs_tol=1e-6)
    assert math.isclose(motor.zoh_friction_slope, CONFIG.motor.zoh_friction_slope, abs_tol=1e-6)
    assert math.isclose(motor.i_no_load, CONFIG.motor.i_no_load, abs_tol=1e-6)
    assert math.isclose(motor.max_torque, CONFIG.motor.max_torque, abs_tol=1e-6)

    # 4. Kalman Sensor Fuzyonu (SensorFusion) & HardwarePlantModel SSOT
    assert math.isclose(fusion.rate_ema_alpha, CONFIG.fusion.rate_ema_alpha, abs_tol=1e-6)
    assert math.isclose(fusion.min_accel_z_g, CONFIG.fusion.min_accel_z_g, abs_tol=1e-6)
    assert math.isclose(fusion.kf_q_angle, CONFIG.fusion.kf_q_angle, abs_tol=1e-9)
    assert math.isclose(fusion.kf_q_bias, CONFIG.fusion.kf_q_bias, abs_tol=1e-9)
    assert math.isclose(fusion.kf_r_accel, CONFIG.fusion.kf_r_accel, abs_tol=1e-6)
    assert math.isclose(fusion.imu_height_m, CONFIG.fusion.imu_height_m, abs_tol=1e-6)

    assert math.isclose(hw_plant.imu_delay_s, CONFIG.fusion.imu_delay_s, abs_tol=1e-9)
    assert math.isclose(hw_plant.actuator_tau_s, CONFIG.motor.actuator_tau_s, abs_tol=1e-9)
    assert math.isclose(hw_plant.gearbox_backlash_deg, CONFIG.motor.gearbox_backlash_deg, abs_tol=1e-9)
    assert math.isclose(hw_plant.encoder_ppr, CONFIG.motor.encoder_ppr, abs_tol=1e-9)
    assert math.isclose(hw_plant.battery_internal_r, CONFIG.motor.battery_internal_r, abs_tol=1e-9)
    assert math.isclose(hw_plant.gyro_bias_init_rads, CONFIG.fusion.gyro_bias_init_rads, abs_tol=1e-9)
    assert math.isclose(hw_plant.com_offset_x_m, CONFIG.mechanics.com_offset_x_m, abs_tol=1e-9)
    assert math.isclose(hw_plant.com_offset_y_m, CONFIG.mechanics.com_offset_y_m, abs_tol=1e-9)
    assert math.isclose(hw_plant.com_offset_z_m, CONFIG.mechanics.com_offset_z_m, abs_tol=1e-9)
    assert math.isclose(hw_plant.motor_asymmetry, CONFIG.motor.motor_asymmetry, abs_tol=1e-9)

    # 4b. Ortak Bozucu Gozlemleyici (DisturbanceObserver) SSOT
    dob = DisturbanceObserver()
    assert dob.enabled == CONFIG.control.enable_dob
    assert math.isclose(dob.omega, CONFIG.control.dob_omega, abs_tol=1e-6)
    assert math.isclose(dob.q_omega, CONFIG.control.dob_q_omega, abs_tol=1e-6)
    assert math.isclose(dob.max_slew_rad_s, CONFIG.control.dob_max_slew_rad_s, abs_tol=1e-6)
    assert math.isclose(dob.max_angle_rad, CONFIG.control.dob_max_angle_rad, abs_tol=1e-6)
    assert math.isclose(dob.c_v, CONFIG.control.dob_c_v, abs_tol=1e-6)
    assert math.isclose(dob.c_w, CONFIG.control.dob_c_w, abs_tol=1e-6)

    # 5. Ozel RobotConfig ile motor parametrelerinin PIDController'a aktarimi
    custom_cfg = RobotConfig(motor=MotorConfig(v_battery=11.1))
    custom_controller = PIDController(cfg=custom_cfg)
    assert math.isclose(custom_controller.motor.v_battery, 11.1, abs_tol=1e-6)


def test_python_esp32_robot_config_h_parity():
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
        ("TURN_OMEGA_ALPHA", CONFIG.control.turn_omega_alpha),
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
        ("HOMING_DOCK_ALIGN_TOL_RAD", CONFIG.homing.dock_align_tolerance_rad),
        ("ENCODER_PPR_1X", CONFIG.motor.encoder_ppr / 4.0),
    )
    for c_name, py_val in pairs:
        assert c_name in defines, f"Missing C++ macro: {c_name}"
        assert math.isclose(defines[c_name], float(py_val), rel_tol=1e-5, abs_tol=1e-7), (
            f"Parity mismatch for {c_name}: C++={defines[c_name]} vs Python={py_val}"
        )


def test_lqi_gains_json_matches_config():
    """`lqi_gains.json` (direct_gains) aktif CONFIG.control.lqi_* ile eslesmelidir."""
    gains_json = json.loads((ROOT / "analysis" / "controllers" / "lqi" / "lqi_gains.json").read_text(encoding="utf-8"))
    assert gains_json.get("mode") == "direct_gains"
    for key, cfg_val in (
        ("k_x", CONFIG.control.lqi_k_x),
        ("k_v", CONFIG.control.lqi_k_v),
        ("k_theta", CONFIG.control.lqi_k_theta),
        ("k_theta_dot", CONFIG.control.lqi_k_theta_dot),
        ("k_i", CONFIG.control.lqi_k_i),
    ):
        assert math.isclose(float(gains_json[key]), cfg_val, abs_tol=1e-4)


def test_webots_world_ssot_parity():
    """Webots dunyasi zaman adimi, motor tavan torku, IMU ve TSOP yerlesimi CONFIG ile eslesmelidir."""
    world = (ROOT / "webots" / "worlds" / "self_balancing_robot.wbt").read_text(encoding="utf-8")
    assert "basicTimeStep 10" in world
    assert len(re.findall(rf"maxTorque\s+{CONFIG.motor.max_torque:.1f}", world)) == 2
    imu_h = f"{CONFIG.fusion.imu_height_m:.3f}"
    for dev in ("imu", "gyro", "accel"):
        assert re.search(rf'name\s+"{dev}"\s+translation\s+0\s+0\s+{imu_h}', world) is not None
    half_span = 0.5 * CONFIG.homing.receiver_spacing_m
    fwd_off = CONFIG.homing.receiver_forward_offset_m
    assert re.search(rf'name\s+"tsop_left"\s+translation\s+-{half_span:.4f}\s+{fwd_off:.3f}', world) is not None
    assert re.search(rf'name\s+"tsop_right"\s+translation\s+{half_span:.4f}\s+{fwd_off:.3f}', world) is not None


def test_every_config_field_is_read():
    """SSOT: her CONFIG alt veri sinifi alani uretim kodunda AST duzeyinde en az bir kez okunmalidir."""
    cfg_text = (ROOT / "self_balancing_robot" / "config.py").read_text(encoding="utf-8")
    sections: dict[str, list[str]] = {}
    section = None
    for line in cfg_text.splitlines():
        match = re.match(r"class (\w+)Config", line)
        if match:
            section_name = match.group(1)
            section = None if section_name == "Robot" else section_name.lower()
            if section:
                sections.setdefault(section, [])
            continue
        field = re.match(r"\s+(\w+):\s", line)
        if field and section:
            sections[section].append(field.group(1))

    valid_sections = set(sections.keys())
    used_pairs: set[tuple[str, str]] = set()
    for pattern in ("self_balancing_robot/**/*.py", "webots/controllers/**/*.py", "analysis/**/*.py"):
        for path in ROOT.glob(pattern):
            if path.name == "config.py":
                continue
            tree = ast.parse(path.read_text(encoding="utf-8", errors="ignore"))
            aliases: dict[str, str] = {}
            for node in ast.walk(tree):
                if isinstance(node, ast.Assign) and isinstance(node.value, ast.Attribute):
                    if node.value.attr in valid_sections:
                        for target in node.targets:
                            if isinstance(target, ast.Name):
                                aliases[target.id] = node.value.attr
                if isinstance(node, ast.Attribute) and isinstance(node.ctx, ast.Load):
                    if isinstance(node.value, ast.Attribute):
                        used_pairs.add((node.value.attr, node.attr))
                    elif isinstance(node.value, ast.Name) and node.value.id in aliases:
                        used_pairs.add((aliases[node.value.id], node.attr))

    unused = []
    for sec, fields in sections.items():
        for name in fields:
            if (sec, name) not in used_pairs:
                unused.append(f"{sec}.{name}")
    assert unused == [], f"Unused CONFIG fields: {unused}"


def test_matlab_ssot_params_json_matches_config(tmp_path):
    import importlib.util
    import json

    spec = importlib.util.spec_from_file_location(
        "export_ssot_params", ROOT / "analysis" / "matlab" / "export_ssot_params.py"
    )
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)

    exported_path = mod.export_ssot_params(tmp_path / "ssot_params.json")
    expected = json.loads(exported_path.read_text(encoding="utf-8"))
    on_disk = json.loads((ROOT / "analysis" / "matlab" / "ssot_params.json").read_text(encoding="utf-8"))
    assert on_disk == expected
