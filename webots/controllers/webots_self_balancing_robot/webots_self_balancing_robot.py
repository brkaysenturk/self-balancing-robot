"""
================================================================================
MODUL: WEBOTS IKI TEKERLEKLI DENGE ROBOTU ANA DONGUSU (WEBOTS MAIN)
================================================================================
Bu modul, Self-Balancing Robot uretim mimarisini (PIDController, DCMotorModel,
SensorFusion ve TelemetryLogger) Webots simulasyon ortaminda kosturan ince
donanim adaptoru ve ana calistiricisidir.

CALISMA ZAMANI SOZLESMESI:
- Tesis Dogrulugu: Gerilim (Voltaj/PWM) Komutu -> JGB37 DC Motor Modeli + HardwarePlantModel -> Tekerlek Torku.
- Kontrolcu: Kaskad PID / 5-Durumlu LQI (+ Opsiyonel DOB) ve enkoder geri beslemeli PI donus.
- Sensor Fuzyonu: 2-Durumlu [pitch, gyro_bias] Kalman filtresi; gurultu yalniz adaptorde eklenir.
- Yuk Emniyeti: Katman 4 uzerindeki dinamik Aspirin ilac kutusu yerel govde ekseninde izlenir.
================================================================================
"""

import csv
from datetime import datetime
import math
import os
from pathlib import Path
import random
import sys

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
if hasattr(sys.stderr, "reconfigure"):
    sys.stderr.reconfigure(encoding="utf-8", errors="replace")

from controller import Keyboard, Supervisor

# Proje kokunu, kontrolcu dizinini ve Windows/POSIX venv site-packages yollarini sys.path'e ekle
controller_dir = Path(__file__).resolve().parent
project_root = controller_dir.parents[2]
extra_paths: list[Path] = [project_root, controller_dir]
for venv_name in ("venv", ".venv"):
    venv_dir = project_root / venv_name
    extra_paths.append(venv_dir / "Lib" / "site-packages")
    venv_lib = venv_dir / "lib"
    if venv_lib.is_dir():
        extra_paths.extend(sorted(venv_lib.glob("python*/site-packages")))

for p in extra_paths:
    p_str = str(p)
    if p_str not in sys.path and p.exists():
        sys.path.insert(0, p_str)

from self_balancing_robot import (
    CONFIG,
    DCMotorModel,
    HardwarePlantModel,
    IRHomingController,
    LQIController,
    PIDController,
    SensorFusion,
    TelemetryLogger,
)
from event_log_hud import (
    EVENT_COLOR_CMD,
    EVENT_COLOR_INFO,
    EVENT_COLOR_MODE,
    EVENT_COLOR_SYS,
    EVENT_COLOR_WARN,
    EventLogPanel,
)


def parse_simulated_key(step: int, seq_str: str) -> int:
    """Ortam değişkeninden gelen adım tabanlı test sürüş komutlarını çözümler."""
    if not seq_str:
        return 0
    sim_key = 0
    for item in seq_str.split(","):
        if ":" in item:
            step_str, k_str = item.split(":", 1)
            if step >= int(step_str):
                k = k_str.strip().upper()
                if k in ("W", "UP"):
                    sim_key = ord("W")
                elif k in ("S", "DOWN"):
                    sim_key = ord("S")
                elif k in ("A", "LEFT"):
                    sim_key = ord("A")
                elif k in ("D", "RIGHT"):
                    sim_key = ord("D")
                elif k in ("H", "HOME", "DOCK"):
                    sim_key = ord("H")
                elif k in ("M", "MODE"):
                    sim_key = ord("M")
                elif k in ("O", "DOB"):
                    sim_key = ord("O")
                elif k in ("SPACE", "STOP"):
                    sim_key = ord(" ")
    return sim_key


def main() -> None:
    random.seed(int(os.environ.get("PID_RANDOM_SEED", "42")))
    robot = Supervisor()
    timestep = int(robot.getBasicTimeStep())
    if timestep <= 0:
        timestep = 10
    dt = timestep / 1000.0

    print("=" * 65)
    print("YTU CDTP - DC Motor & TB6612 Gerilim/PWM (Tork) Kontrolcüsü")
    print(f"Simulasyon Zaman Adimi: {timestep} ms ({1000 // timestep} Hz)")
    print("Motor Modeli: JGB37-520 12V (Back-EMF + Armatur Direnci + Reduktor)")
    print("=" * 65)

    cfg = CONFIG
    fusion = SensorFusion.from_config(cfg)
    rate_alpha_env = os.environ.get("FUSION_RATE_EMA_ALPHA", "").strip()
    if rate_alpha_env:
        fusion.rate_ema_alpha = float(rate_alpha_env)
    pid_controller = PIDController(cfg)
    lqi_controller = LQIController(cfg)
    active_mode = os.environ.get("ROBOT_CONTROLLER", "pid").strip().lower()
    if active_mode not in ("pid", "lqi"):
        active_mode = "pid"
    dob_env = os.environ.get("ROBOT_ENABLE_DOB", "").strip().lower()
    if dob_env in ("1", "true", "yes", "on"):
        dob_enabled = True
    elif dob_env in ("0", "false", "no", "off"):
        dob_enabled = False
    else:
        dob_enabled = bool(cfg.control.enable_dob)
    pid_controller.dob.set_enabled(dob_enabled)
    lqi_controller.dob.set_enabled(dob_enabled)
    controller = lqi_controller if active_mode == "lqi" else pid_controller
    homing = IRHomingController(cfg)
    motor_model = controller.motor
    hw_plant = HardwarePlantModel.from_env(cfg)

    domain_v_batt = float(os.environ.get("DOMAIN_V_BATTERY", str(cfg.motor.v_battery)))
    domain_mass_scale = float(os.environ.get("DOMAIN_MASS_SCALE", "1.0"))
    domain_pitch_offset_rad = math.radians(float(os.environ.get("DOMAIN_PITCH_OFFSET_DEG", "0.0")))
    physical_motor = (
        DCMotorModel(v_battery=domain_v_batt)
        if abs(domain_v_batt - cfg.motor.v_battery) > 1e-6
        else motor_model
    )
    v_batt_meas_step = domain_v_batt

    log_path = os.environ.get("PID_LOG_PATH")
    if not log_path:
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        log_path = str(project_root / "logs" / "telemetry" / "pid_balance" / f"pid_{timestamp}.csv")
    telemetry = TelemetryLogger(filename=log_path, command_unit="volts")

    evaluation_file = None
    evaluation_writer = None
    eval_path = os.environ.get("PID_EVALUATION_PATH")
    if eval_path:
        evaluation_file = open(eval_path, "w", newline="", encoding="utf-8", buffering=1)
        evaluation_writer = csv.writer(evaluation_file)
        evaluation_writer.writerow([
            "step", "time", "pitch", "velocity", "target",
            "left_volts", "right_volts", "box_dropped", "rate",
            "omega", "torque", "accel_y", "accel_z",
            "slip_speed", "yaw_rate", "yaw_target", "position",
            "position_x", "yaw", "cmd_target",
            "turn_omega", "box_dx", "box_dy", "box_dz", "homing_docked",
        ])

    keyboard = robot.getKeyboard()
    keyboard.enable(timestep)

    imu = robot.getDevice("imu")
    imu.enable(timestep)
    gyro = robot.getDevice("gyro")
    gyro.enable(timestep)
    accel = robot.getDevice("accel")
    accel.enable(timestep)

    left_motor = robot.getDevice("left_motor")
    right_motor = robot.getDevice("right_motor")
    left_motor.setAvailableTorque(motor_model.max_torque)
    right_motor.setAvailableTorque(motor_model.max_torque)
    left_motor.setTorque(0.0)
    right_motor.setTorque(0.0)

    left_encoder = robot.getDevice("left_encoder")
    right_encoder = robot.getDevice("right_encoder")
    left_encoder.enable(timestep)
    right_encoder.enable(timestep)

    tcrt5000 = robot.getDevice("tcrt5000")
    if tcrt5000:
        tcrt5000.enable(timestep)
    tsop_left = robot.getDevice("tsop_left")
    if tsop_left:
        tsop_left.enable(timestep)
    tsop_right = robot.getDevice("tsop_right")
    if tsop_right:
        tsop_right.enable(timestep)
    event_display = robot.getDevice("event_log_display")

    robot_node = robot.getSelf()
    physics_field = robot_node.getField("physics")
    physics_node = physics_field.getSFNode() if physics_field else None
    mass_field = physics_node.getField("mass") if physics_node else None
    com_field = physics_node.getField("centerOfMass") if physics_node else None
    if abs(domain_mass_scale - 1.0) > 1e-6 and mass_field:
        mass_field.setSFFloat(mass_field.getSFFloat() * domain_mass_scale)
    if (
        com_field is not None
        and com_field.getCount() > 0
        and (
            abs(hw_plant.com_offset_x_m) > 1e-9
            or abs(hw_plant.com_offset_y_m) > 1e-9
            or abs(hw_plant.com_offset_z_m) > 1e-9
        )
    ):
        base_com = list(com_field.getMFVec3f(0))
        com_field.setMFVec3f(0, hw_plant.shifted_center_of_mass(base_com))
    wheel_nodes = [robot.getFromDef("pid_left_wheel"), robot.getFromDef("pid_right_wheel")]
    init_trans = robot_node.getField("translation").getSFVec3f()
    init_rot = robot_node.getField("rotation").getSFRotation()

    aspirin_node = robot.getFromDef("aspirin_box")
    init_aspirin_trans = aspirin_node.getField("translation").getSFVec3f() if aspirin_node else None
    init_aspirin_rot = aspirin_node.getField("rotation").getSFRotation() if aspirin_node else None

    dock_node = robot.getFromDef("ir_dock_station")
    status_led_mat = robot.getFromDef("STATUS_LED_MAT")
    led_base_field = status_led_mat.getField("baseColor") if status_led_mat else None
    led_emissive_field = status_led_mat.getField("emissiveColor") if status_led_mat else None
    last_led_state = "OFF"

    def set_status_led(state: str) -> None:
        nonlocal last_led_state
        if state == last_led_state or not led_base_field or not led_emissive_field:
            return
        last_led_state = state
        if state == "DOCKED":
            led_base_field.setSFColor([0.1, 1.0, 0.2])
            led_emissive_field.setSFColor([0.1, 0.95, 0.2])
        elif state == "HOMING":
            led_base_field.setSFColor([1.0, 0.75, 0.0])
            led_emissive_field.setSFColor([0.95, 0.60, 0.0])
        else:
            led_base_field.setSFColor([0.22, 0.25, 0.28])
            led_emissive_field.setSFColor([0.0, 0.0, 0.0])

    event_panel = EventLogPanel(max_lines=5)
    sim_time = 0.0

    def controller_hud_text() -> str:
        ctrl_name = "LQI Controller" if active_mode == "lqi" else "PID Controller"
        dob_state = "DOB Active" if controller.dob.enabled else "DOB Deactive"
        return f"{ctrl_name} ({dob_state})"

    def render_hud() -> None:
        color = 0x2ECC71 if active_mode == "lqi" else 0x4FC3F7
        try:
            robot.setLabel(0, controller_hud_text(), 0.015, 0.015, 0.072, color, 0.0, "Arial")
            if event_display is not None:
                event_panel.render_display(event_display)
            else:
                event_panel.render_labels_fallback(robot)
            robot.setLabel(
                6,
                "[W/S] Drive   [A/D] Turn   [Space] Stop   [H] IR Dock   [M] PID/LQI   [O] Toggle DOB   [P] Push   [R] Reset",
                0.015,
                0.958,
                0.042,
                0x9E9E9E,
                0.0,
                "Arial",
            )
        except Exception:
            pass

    def push_event(msg: str, color: int = EVENT_COLOR_CMD) -> None:
        if event_panel.push(msg, color):
            render_hud()

    def toggle_controller_mode() -> None:
        nonlocal active_mode, controller
        if active_mode == "pid":
            lqi_controller.sync_from(pid_controller)
            active_mode = "lqi"
            controller = lqi_controller
        else:
            pid_controller.sync_from(lqi_controller)
            active_mode = "pid"
            controller = pid_controller
        hud_str = controller_hud_text()
        print(f"[MOD] Switched to {hud_str}")
        push_event(f"[MODE] {hud_str.upper()}", EVENT_COLOR_MODE)

    def toggle_dob_mode() -> None:
        new_state = not controller.dob.enabled
        pid_controller.dob.set_enabled(new_state, controller.raw_vel, filtered_rate if not first_step else 0.0)
        lqi_controller.dob.sync_from(pid_controller.dob)
        if active_mode == "lqi":
            lqi_controller.dob.set_enabled(new_state, controller.raw_vel, filtered_rate if not first_step else 0.0)
            pid_controller.dob.sync_from(lqi_controller.dob)
        msg = "DOB enabled" if new_state else "DOB disabled"
        print(f"[DOB] {msg} -> {controller_hud_text()}")
        push_event(
            "[DOB] DISTURBANCE OBSERVER ACTIVE" if new_state else "[DOB] DISTURBANCE OBSERVER OFF",
            EVENT_COLOR_INFO,
        )

    push_event("[SYS] DIGITAL TWIN READY - BALANCING", EVENT_COLOR_SYS)
    push_event(f"[MODE] {controller_hud_text().upper()}", EVENT_COLOR_MODE)
    init_spawn_pose = os.environ.get("TEST_INIT_POSE", "")
    init_pitch_deg = float(os.environ.get("TEST_INIT_PITCH_DEG", "0.0"))
    passive_test = os.environ.get("ROBOT_PASSIVE_TEST", "0").strip().lower() in (
        "1",
        "true",
        "yes",
    )
    if init_spawn_pose:
        parts = [float(x) for x in init_spawn_pose.split(",")]
        if len(parts) >= 3:
            spawn_trans = [parts[0], parts[1], init_trans[2]]
            spawn_rot = [0.0, 0.0, 1.0, parts[2]]
            robot_node.getField("translation").setSFVec3f(spawn_trans)
            robot_node.getField("rotation").setSFRotation(spawn_rot)
            robot_node.resetPhysics()
            if aspirin_node and init_aspirin_trans:
                aspirin_node.getField("translation").setSFVec3f(
                    [parts[0], parts[1], init_aspirin_trans[2]]
                )
                aspirin_node.getField("rotation").setSFRotation(spawn_rot)
                aspirin_node.resetPhysics()
    elif abs(init_pitch_deg) > 1e-6:
        p_rad = math.radians(init_pitch_deg)
        spawn_rot = [1.0, 0.0, 0.0, p_rad]
        robot_node.getField("rotation").setSFRotation(spawn_rot)
        robot_node.resetPhysics()
        if aspirin_node and init_aspirin_trans:
            dz = init_aspirin_trans[2] - init_trans[2]
            aspirin_node.getField("translation").setSFVec3f(
                [init_trans[0], init_trans[1] - dz * math.sin(p_rad), init_trans[2] + dz * math.cos(p_rad)]
            )
            aspirin_node.getField("rotation").setSFRotation(spawn_rot)
            aspirin_node.resetPhysics()

    last_raw_left_pos = 0.0
    last_raw_right_pos = 0.0
    last_left_pos = 0.0
    last_right_pos = 0.0
    prev_raw_vel = 0.0
    linear_accel_est = 0.0
    first_step = True
    step_count = 0

    target_velocity = 0.0
    turn_command = 0.0
    push_remaining_steps = 0
    push_force_y = 0.0
    push_sign = 1.0
    box_dropped = False
    last_mode_switch_time = -1.0
    m_was_pressed = False
    last_dob_switch_time = -1.0
    o_was_pressed = False
    last_drive_event = ""
    last_homing_state = ""
    was_docked = False
    was_holding = True
    estop_logged = False

    max_test_steps = int(os.environ.get("WEBOTS_TEST_STEPS", "0"))

    print("Klavye Kontrolleri:")
    print(f"  [W / YUKARI OK]  : Ileri Git (+{cfg.DRIVE_SPEED:.2f} m/s)")
    print(f"  [S / ASAGI OK]   : Geri Git (-{cfg.DRIVE_SPEED:.2f} m/s)")
    print("  [A / SOL OK]     : Sola Don")
    print("  [D / SAG OK]     : Saga Don")
    print("  [H]              : Otonom 38 kHz IR Istasyon Yanasma Modu (Homing)")
    print("  [M]              : Kontrolcu Degistir (PID <-> LQI)")
    print("  [O]              : Bozucu Gozlemleyici Ac/Kapat (DOB Active/Deactive)")
    print("  [P]              : Robota Dis Durtme Uygula (4.0 N)")
    print("  [BOSLUK (SPACE)] : Dur / Oldugun Yerde Dengeyi Koru")
    print("  [R]              : Robotu Sifirla")
    print(f"Baslangic Modu: {controller_hud_text()}")
    print("-" * 65)

    try:
        while robot.step(timestep) != -1:
            step_count += 1
            sim_time += dt

            gyro_vals = gyro.getValues()
            accel_vals = accel.getValues()
            raw_ay = accel_vals[1]
            raw_az = accel_vals[2]
            if abs(domain_pitch_offset_rad) > 1e-9:
                c_off = math.cos(domain_pitch_offset_rad)
                s_off = math.sin(domain_pitch_offset_rad)
                raw_ay, raw_az = (
                    raw_ay * c_off + raw_az * s_off,
                    -raw_ay * s_off + raw_az * c_off,
                )
            # Yapay sensör gürültüsü yalnız simülasyon adaptöründe üretilir; filtre saf örnek alır.
            gyro_x = gyro_vals[0] + random.gauss(0.0, cfg.fusion.gyro_noise_std)
            accel_y = raw_ay + random.gauss(0.0, cfg.fusion.accel_noise_std)
            accel_z = raw_az + random.gauss(0.0, cfg.fusion.accel_noise_std)
            gyro_x, accel_y, accel_z = hw_plant.filter_imu(gyro_x, accel_y, accel_z, dt)
            raw_left_pos = left_encoder.getValue()
            raw_right_pos = right_encoder.getValue()
            left_pos = hw_plant.quantize_encoder(raw_left_pos)
            right_pos = hw_plant.quantize_encoder(raw_right_pos)

            if first_step:
                last_raw_left_pos = raw_left_pos
                last_raw_right_pos = raw_right_pos
                last_left_pos = left_pos
                last_right_pos = right_pos
                prev_raw_vel = 0.0
                linear_accel_est = 0.0
                fusion.update(gyro_x, accel_y, accel_z, dt)
                first_step = False
                continue

            # Fiziksel tekerlek hızları (Back-EMF/backlash) ve nicemlenmiş enkoder hızları (odometri)
            phys_omega_left = (raw_left_pos - last_raw_left_pos) / dt
            phys_omega_right = (raw_right_pos - last_raw_right_pos) / dt
            last_raw_left_pos = raw_left_pos
            last_raw_right_pos = raw_right_pos
            omega_left = (left_pos - last_left_pos) / dt
            omega_right = (right_pos - last_right_pos) / dt
            last_left_pos = left_pos
            last_right_pos = right_pos

            # Tekerlek odometrisinden filtrelenmiş doğrusal ivme kestirimi
            raw_wheel_vel = -0.5 * (omega_left + omega_right) * cfg.mechanics.wheel_radius
            raw_linear_accel = (raw_wheel_vel - prev_raw_vel) / dt
            prev_raw_vel = raw_wheel_vel
            linear_accel_est = 0.80 * linear_accel_est + 0.20 * raw_linear_accel

            # Gerçek ve kestirim eğim açıları
            imu_rpy = imu.getRollPitchYaw()
            true_pitch_rad = imu_rpy[0]
            true_pitch_deg = math.degrees(true_pitch_rad)

            pitch_angle, filtered_rate = fusion.update(
                gyro_x, accel_y, accel_z, dt, linear_accel_y=linear_accel_est
            )
            pitch_deg = math.degrees(pitch_angle)
            pitch_rate_dps = math.degrees(filtered_rate)

            # Odometri güncellemesi (bağıl tekerlek hızına gövde açısal hız telafisi dahil)
            filtered_vel = controller.update_odometry(
                omega_left, omega_right, dt, pitch_rate=filtered_rate
            )

            # İlaç kutusu yerel eksen (body-frame) denetimi
            dx_loc = 0.0
            dy_loc = 0.0
            dz_loc = 0.0
            if aspirin_node:
                box_pos = aspirin_node.getPosition()
                rob_pos = robot_node.getPosition()
                dw = [box_pos[0] - rob_pos[0], box_pos[1] - rob_pos[1], box_pos[2] - rob_pos[2]]
                rot = robot_node.getOrientation()
                dx_loc = rot[0] * dw[0] + rot[3] * dw[1] + rot[6] * dw[2]
                dy_loc = rot[1] * dw[0] + rot[4] * dw[1] + rot[7] * dw[2]
                dz_loc = rot[2] * dw[0] + rot[5] * dw[1] + rot[8] * dw[2]
                if (
                    abs(dx_loc) > cfg.mechanics.payload_max_dx_m
                    or abs(dy_loc) > cfg.mechanics.payload_max_dy_m
                    or dz_loc < cfg.mechanics.payload_min_dz_m
                    or dz_loc > cfg.mechanics.payload_max_dz_m
                ):
                    if not box_dropped:
                        box_dropped = True
                        push_event("[WARN] MEDICINE BOX DROPPED", EVENT_COLOR_WARN)
                        print(
                            f"[HATA] Ilac kutusu hazneden dustu! "
                            f"Yerel sapma: dx={dx_loc:+.3f}m, dy={dy_loc:+.3f}m, dz={dz_loc:+.3f}m"
                        )

            # Klavye ve test komutlarını oku
            key = keyboard.getKey()
            desired_v = 0.0
            desired_turn = 0.0
            reset_requested = False

            sim_key = parse_simulated_key(step_count, os.environ.get("TEST_DRIVE_COMMANDS", ""))
            if sim_key != 0:
                key = sim_key

            test_push_seq = os.environ.get("TEST_PUSH_COMMANDS", "")
            if test_push_seq:
                for item in test_push_seq.split(","):
                    if ":" in item:
                        s_str, f_str = item.split(":", 1)
                        if step_count == int(s_str):
                            push_remaining_steps = 8
                            push_force_y = float(f_str)
                            push_event(f"[DIST] EXTERNAL PUSH ({push_force_y:+.1f} N)", EVENT_COLOR_INFO)
                            print(
                                f"[DURTME] Adim {step_count}: "
                                f"Robota {push_force_y:+.1f} N test kuvveti uygulaniyor!"
                            )

            m_pressed_this_step = False
            o_pressed_this_step = False
            space_pressed_this_step = False
            while key > 0:
                if key in (Keyboard.UP, ord("W"), ord("w")):
                    homing.stop()
                    desired_v += cfg.mechanics.drive_speed
                elif key in (Keyboard.DOWN, ord("S"), ord("s")):
                    homing.stop()
                    desired_v -= cfg.mechanics.drive_speed
                elif key in (Keyboard.LEFT, ord("A"), ord("a")):
                    homing.stop()
                    desired_turn -= cfg.mechanics.turn_speed
                elif key in (Keyboard.RIGHT, ord("D"), ord("d")):
                    homing.stop()
                    desired_turn += cfg.mechanics.turn_speed
                elif key in (ord("H"), ord("h")):
                    if not homing.active:
                        homing.start()
                        last_homing_state = "SCAN"
                        was_docked = False
                        push_event("[IR] HOMING STARTED (SCAN)", EVENT_COLOR_INFO)
                        print("[IR HOMING] 38 kHz IR alici-verici yanasma modu AKTIF!")
                elif key in (ord("M"), ord("m")):
                    m_pressed_this_step = True
                elif key in (ord("O"), ord("o")):
                    o_pressed_this_step = True
                elif key in (ord("P"), ord("p")):
                    push_remaining_steps = 8
                    push_force_y = 4.0 * push_sign
                    push_sign = -push_sign
                    push_event(f"[DIST] EXTERNAL PUSH ({push_force_y:+.1f} N)", EVENT_COLOR_INFO)
                    print(f"[DURTME] Robot ust govdesine {push_force_y:+.1f} N anlik kuvvet uygulandi!")
                elif key == ord(" "):
                    space_pressed_this_step = True
                    homing.stop()
                    desired_v = 0.0
                    desired_turn = 0.0
                elif key in (ord("R"), ord("r")):
                    reset_requested = True
                key = keyboard.getKey()

            if m_pressed_this_step and not m_was_pressed and (sim_time - last_mode_switch_time >= 0.35):
                toggle_controller_mode()
                last_mode_switch_time = sim_time
            m_was_pressed = m_pressed_this_step

            if o_pressed_this_step and not o_was_pressed and (sim_time - last_dob_switch_time >= 0.35):
                toggle_dob_mode()
                last_dob_switch_time = sim_time
            o_was_pressed = o_pressed_this_step

            if not homing.active:
                if desired_v > 0.01:
                    drive_evt = "[CMD] DRIVE FORWARD"
                elif desired_v < -0.01:
                    drive_evt = "[CMD] DRIVE REVERSE"
                elif desired_turn < -0.01:
                    drive_evt = "[CMD] TURN LEFT"
                elif desired_turn > 0.01:
                    drive_evt = "[CMD] TURN RIGHT"
                elif space_pressed_this_step:
                    drive_evt = "[CMD] STOP / POSITION HOLD"
                else:
                    drive_evt = ""
                if drive_evt and drive_evt != last_drive_event:
                    push_event(drive_evt, EVENT_COLOR_CMD)
                last_drive_event = drive_evt
                if not drive_evt and not was_holding and controller.is_holding_pos:
                    push_event("[STATE] BALANCING (POSITION HOLD)", EVENT_COLOR_CMD)
                was_holding = controller.is_holding_pos

            # Otonom 38 kHz IR Alıcı-Verici İstasyona Yanaşma (Modül C - Yalnızca Sensör Verisi)
            if homing.active and dock_node is not None:
                homing.update_odometry(gyro_vals[2], dt)
                tcrt_val = tcrt5000.getValue() if tcrt5000 else None
                ir_reading = homing.observe_webots_receivers(
                    tsop_left,
                    tsop_right,
                    tcrt5000_raw=tcrt_val,
                )
                desired_v, desired_turn, is_docked = homing.compute_commands(ir_reading)
                set_status_led("DOCKED" if is_docked else "HOMING")
                if is_docked and not was_docked:
                    push_event("[DOCK] DOCKED AT CHARGING STATION", EVENT_COLOR_SYS)
                    was_docked = True
                elif not is_docked and homing.state != last_homing_state:
                    last_homing_state = homing.state
                    push_event(f"[IR] HOMING STATE: {homing.state}", EVENT_COLOR_INFO)
                if step_count % 20 == 0:
                    if is_docked:
                        print(
                            f"[IR DOCKED] Mesafe: {ir_reading.distance_m * 100:5.1f} cm | "
                            f"Aci: {math.degrees(ir_reading.bearing_rad):+5.1f} deg | "
                            f"TCRT5000: {'AKTIF' if ir_reading.tcrt5000_triggered else '---'} | "
                            "LED: PARLAK YESIL (Istasyona Kenetlendi)"
                        )
                    elif ir_reading.ir_sum < 1e-3:
                        print(
                            f"[IR TARAMA (SCAN)] Robot oldugu yerde donerek 38 kHz IR isigini ariyor "
                            f"({desired_turn:+.2f} rad/s)..."
                        )
                    else:
                        print(
                            f"[IR HOMING] Durum: {homing.state} | "
                            f"Mesafe(est): {ir_reading.distance_m * 100:5.1f} cm | "
                            f"IR(L/R): {ir_reading.ir_left:.2f}/{ir_reading.ir_right:.2f} | "
                            f"LED(L/R): {int(ir_reading.sees_left_led)}/{int(ir_reading.sees_right_led)} | "
                            f"Komut(v/w): {desired_v:+.2f} m/s, {desired_turn:+.2f} rad/s"
                        )
            else:
                set_status_led("OFF")

            if reset_requested:
                print("[SIFIRLAMA] Robot baslangic durumuna getiriliyor...")
                robot_node.getField("translation").setSFVec3f(init_trans)
                robot_node.getField("rotation").setSFRotation(init_rot)
                robot_node.resetPhysics()
                if aspirin_node and init_aspirin_trans:
                    aspirin_node.getField("translation").setSFVec3f(init_aspirin_trans)
                    aspirin_node.getField("rotation").setSFRotation(init_aspirin_rot)
                    aspirin_node.resetPhysics()
                left_motor.setTorque(0.0)
                right_motor.setTorque(0.0)
                fusion.reset()
                pid_controller.reset()
                lqi_controller.reset()
                homing.stop()
                hw_plant.reset()
                v_batt_meas_step = domain_v_batt
                last_raw_left_pos = raw_left_pos
                last_raw_right_pos = raw_right_pos
                last_left_pos = left_pos
                last_right_pos = right_pos
                target_velocity = 0.0
                turn_command = 0.0
                prev_raw_vel = 0.0
                linear_accel_est = 0.0
                box_dropped = False
                last_drive_event = ""
                last_homing_state = ""
                was_docked = False
                was_holding = True
                estop_logged = False
                push_event("[SYS] SIMULATION RESET - BALANCING", EVENT_COLOR_SYS)
                continue

            # Devrilme emniyet kesicisi (gerçek ve kestirim açıların ikisi de denetlenir)
            if max(abs(true_pitch_deg), abs(pitch_deg)) > cfg.mechanics.fall_limit_deg:
                left_motor.setTorque(0.0)
                right_motor.setTorque(0.0)
                if not estop_logged:
                    estop_logged = True
                    push_event("[E-STOP] TILT LIMIT EXCEEDED", EVENT_COLOR_WARN)
                print(f"[EMNIYET] Robot devrildi! Egim: {true_pitch_deg:.1f} deg. Tork sifirlandi.")
                if max_test_steps > 0:
                    robot.simulationQuit(1)
                    break
                continue

            if homing.active and homing.docked:
                target_velocity = 0.0
                turn_command = 0.0
            else:
                vel_alpha = cfg.control.cmd_vel_alpha
                turn_alpha = (
                    min(cfg.control.cmd_turn_alpha, 0.05)
                    if (homing.active and homing.state not in ("SCAN", "ALIGN") and abs(desired_v) > 1e-4)
                    else cfg.control.cmd_turn_alpha
                )
                target_velocity = (1.0 - vel_alpha) * target_velocity + vel_alpha * desired_v
                turn_command = (1.0 - turn_alpha) * turn_command + turn_alpha * desired_turn

            if passive_test:
                v_left = 0.0
                v_right = 0.0
                tau_left = 0.0
                tau_right = 0.0
                i_left = 0.0
            else:
                # Kontrolcü Gerilim / PWM Hesaplaması
                _, _, pwm_left, pwm_right = controller.compute(
                    pitch_angle,
                    filtered_rate,
                    target_velocity,
                    desired_v,
                    turn_command,
                    dt,
                    v_battery_meas=v_batt_meas_step,
                )

                # Sürücüye gönderilen nicemlenmiş 10-bit PWM karşılığı fiziksel motor gerilimi
                v_left = motor_model.pwm_to_voltage(pwm_left, v_battery_meas=v_batt_meas_step)
                v_right = motor_model.pwm_to_voltage(pwm_right, v_battery_meas=v_batt_meas_step)

                # DC Motor + Donanim Gecikmesi / Backlash / Pil Cokmesi Modeli
                tau_left, tau_right, i_left, _, v_batt_meas_step = hw_plant.step_actuators(
                    v_left,
                    v_right,
                    phys_omega_left,
                    phys_omega_right,
                    dt,
                    physical_motor,
                    domain_v_batt,
                )

            # Harici bozucu dürtme kuvveti
            if push_remaining_steps > 0:
                push_remaining_steps -= 1
                try:
                    robot_node.addForceWithOffset([0.0, push_force_y, 0.0], [0.0, 0.0, 0.08], True)
                except Exception:
                    try:
                        robot_node.addForce([0.0, push_force_y, 0.0], True)
                    except Exception:
                        pass

            # Tekerleklere fiziksel tork uygula
            left_motor.setTorque(tau_left)
            right_motor.setTorque(tau_right)

            # Telemetri kaydı
            telemetry.log(
                sim_time,
                step_count,
                true_pitch_deg,
                pitch_rate_dps,
                filtered_vel,
                target_velocity,
                v_left,
                v_right,
                pitch_est_deg=pitch_deg,
                pos_m=controller.robot_pos,
            )

            if evaluation_writer is not None:
                orientation = robot_node.getOrientation()
                velocity = robot_node.getVelocity()
                forward_velocity = sum(orientation[i * 3 + 1] * velocity[i] for i in range(3))
                wheel_slips = []
                for node in wheel_nodes:
                    if node:
                        wv = node.getVelocity()
                        slip = (
                            (wv[0] - wv[4] * cfg.mechanics.wheel_radius) * orientation[1]
                            + (wv[1] + wv[3] * cfg.mechanics.wheel_radius) * orientation[4]
                        )
                        wheel_slips.append(slip)
                slip_speed = max((abs(x) for x in wheel_slips), default=float("nan"))
                yaw_target = (
                    -2.0 * cfg.mechanics.wheel_radius / cfg.mechanics.track_width * turn_command
                )
                rob_pos_eval = robot_node.getPosition()
                evaluation_writer.writerow([
                    step_count,
                    sim_time,
                    true_pitch_deg,
                    forward_velocity,
                    target_velocity,
                    v_left,
                    v_right,
                    int(box_dropped),
                    gyro_vals[0],
                    (omega_left + omega_right) / 2.0,
                    tau_left + tau_right,
                    accel_vals[1],
                    accel_vals[2],
                    slip_speed,
                    velocity[5],
                    yaw_target,
                    rob_pos_eval[1],
                    rob_pos_eval[0],
                    imu_rpy[2],
                    desired_v,
                    controller.turn_omega,
                    dx_loc,
                    dy_loc,
                    dz_loc,
                    int(homing.active and homing.docked),
                ])

            # Konsol bilgilendirmesi (200 ms periyotla)
            if step_count % 20 == 0:
                print(
                    f"[{active_mode.upper()}][t={sim_time:5.2f}s] Egim: {true_pitch_deg:+6.2f} deg | "
                    f"Pos: {controller.robot_pos:+6.3f} m | Hiz: {filtered_vel:+5.2f} m/s | "
                    f"Volt: {v_left:+5.1f}V (PWM: {pwm_left:+4d}) | "
                    f"Tork: {tau_left:+5.2f} Nm (Akim: {i_left:+4.2f}A)"
                )

            if max_test_steps > 0 and step_count >= max_test_steps:
                print(
                    f"[TEST TAMAMLANDI] {step_count} adim ({sim_time:.2f} s). "
                    f"Son Egim: {true_pitch_deg:+.2f} deg."
                )
                robot.simulationQuit(0)
                break
    finally:
        telemetry.close()
        if evaluation_file is not None:
            evaluation_file.close()


if __name__ == "__main__":
    main()
