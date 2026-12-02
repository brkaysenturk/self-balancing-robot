"""Optuna optimizasyonu icin kalici Webots `<extern>` benzetim oturumu."""

from __future__ import annotations

import math
import os
from pathlib import Path
import random
import shutil
import subprocess
import tempfile
from typing import Any

import numpy as np

from analysis.controllers.optuna_suite.runtime_builders import (
    build_motor_model,
    build_runtime_controller,
    parse_simulated_key,
)
from analysis.controllers.optuna_suite.scenarios import (
    CLEARED_ENV_KEYS,
    ROOT,
    scenarios_for_target,
    scoring_profile_for_target,
)
from analysis.controllers.optuna_suite.scoring import (
    score_arrays,
    score_run_bundle,
    should_early_stop,
)
from analysis.controllers.pid.simulation_runner import (
    domain_params_for_seed,
    get_webots_executable,
)
from analysis.controllers.webots_optuna_runtime import (
    cleanup_webots,
    create_extern_world,
    launch_webots_extern,
    setup_webots_python_env,
)
from self_balancing_robot import (
    DCMotorModel,
    HardwarePlantModel,
    IRHomingController,
    LQIController,
    PIDController,
    RobotConfig,
    SensorFusion,
)
from webots.controllers.webots_self_balancing_robot.webots_ir_adapter import (
    observe_webots_receivers,
)


class PersistentWebotsRobotSession:
    """
    Tek bir kalici Webots `<extern>` sureci uzerinde tum senaryolari ve Optuna
    denemelerini fizik/durum sifirlamasi ile hizli bicimde yurutur.
    """

    def __init__(
        self,
        seeds: tuple[int, ...] = (42,),
        fast: bool = False,
        include_homing: bool = False,
        port: int = 1420,
        executable: str | None = None,
        target: str = "pid",
    ) -> None:
        self.seeds = tuple(seeds) if seeds else (42,)
        self.fast = bool(fast)
        self.include_homing = bool(include_homing)
        self.port = int(port)
        self.executable = executable or get_webots_executable()
        self.target = target
        self.use_homing_world = bool(self.include_homing or self.target == "homing")
        self._closed = False

        self._saved_env: dict[str, str | None] = {
            k: os.environ.get(k) for k in (*CLEARED_ENV_KEYS, "WEBOTS_CONTROLLER_URL")
        }
        for key in CLEARED_ENV_KEYS:
            os.environ.pop(key, None)

        self._temp_ctx = tempfile.TemporaryDirectory(prefix=f"optuna_extern_{self.port}_")
        self.project = Path(self._temp_ctx.name) / "project"
        self.project.mkdir(parents=True, exist_ok=True)
        for folder in ("self_balancing_robot", "webots"):
            shutil.copytree(
                ROOT / folder,
                self.project / folder,
                ignore=shutil.ignore_patterns("__pycache__", "*.wbproj", ".*.jpg", ".*.png"),
            )

        orig_world = self.project / "webots" / "worlds" / "self_balancing_robot.wbt"
        if not orig_world.is_file():
            raise FileNotFoundError(f"Active Webots world missing: {orig_world}")

        self.world_path = self.project / "webots" / "worlds" / f"optuna_extern_{self.port}.wbt"
        create_extern_world(
            orig_world=orig_world,
            worlds_dir=orig_world.parent,
            out_path=self.world_path,
            extern_controller="webots_self_balancing_robot",
            none_controllers=() if self.use_homing_world else ("ir_beacon",),
            random_seed=self.seeds[0],
        )

        setup_webots_python_env(self.project, executable=self.executable)
        self.proc: subprocess.Popen[str] | None = None
        self.robot: Any = None
        self.proc, url = launch_webots_extern(
            executable=self.executable,
            world_path=self.world_path,
            port=self.port,
            robot_name="robot",
            timeout_s=75.0,
        )
        os.environ["WEBOTS_CONTROLLER_URL"] = url

        from controller import Supervisor  # noqa: E402

        self.robot = Supervisor()
        self.timestep = int(self.robot.getBasicTimeStep()) or 10
        self.dt = self.timestep / 1000.0
        self._init_devices()
        self.scenarios = scenarios_for_target(
            self.target,
            fast=self.fast,
            include_homing=self.include_homing,
        )

    def _init_devices(self) -> None:
        self.imu = self.robot.getDevice("imu")
        self.imu.enable(self.timestep)
        self.gyro = self.robot.getDevice("gyro")
        self.gyro.enable(self.timestep)
        self.accel = self.robot.getDevice("accel")
        self.accel.enable(self.timestep)

        self.left_motor = self.robot.getDevice("left_motor")
        self.right_motor = self.robot.getDevice("right_motor")
        self.left_encoder = self.robot.getDevice("left_encoder")
        self.right_encoder = self.robot.getDevice("right_encoder")
        self.left_encoder.enable(self.timestep)
        self.right_encoder.enable(self.timestep)

        self.tcrt5000 = self.robot.getDevice("tcrt5000")
        if self.tcrt5000:
            self.tcrt5000.enable(self.timestep)
        self.tsop_left = self.robot.getDevice("tsop_left")
        if self.tsop_left:
            self.tsop_left.enable(self.timestep)
        self.tsop_right = self.robot.getDevice("tsop_right")
        if self.tsop_right:
            self.tsop_right.enable(self.timestep)

        self.robot_node = self.robot.getSelf()
        physics_field = self.robot_node.getField("physics")
        physics_node = physics_field.getSFNode() if physics_field else None
        self.mass_field = physics_node.getField("mass") if physics_node else None
        self.base_body_mass = self.mass_field.getSFFloat() if self.mass_field else 0.83
        self.com_field = physics_node.getField("centerOfMass") if physics_node else None
        self.base_com = (
            list(self.com_field.getMFVec3f(0))
            if (self.com_field is not None and self.com_field.getCount() > 0)
            else [0.0, 0.0, 0.055]
        )

        self.wheel_nodes = [
            self.robot.getFromDef("pid_left_wheel"),
            self.robot.getFromDef("pid_right_wheel"),
        ]
        self.init_trans = list(self.robot_node.getField("translation").getSFVec3f())
        self.init_rot = list(self.robot_node.getField("rotation").getSFRotation())

        self.aspirin_node = self.robot.getFromDef("aspirin_box")
        self.init_aspirin_trans = (
            list(self.aspirin_node.getField("translation").getSFVec3f())
            if self.aspirin_node
            else None
        )
        self.init_aspirin_rot = (
            list(self.aspirin_node.getField("rotation").getSFRotation())
            if self.aspirin_node
            else None
        )
        self.dock_node = self.robot.getFromDef("ir_dock_station")

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        cleanup_webots(self.robot, self.proc)
        self.robot = None
        self.proc = None
        for key, prev_val in self._saved_env.items():
            if prev_val is None:
                os.environ.pop(key, None)
            else:
                os.environ[key] = prev_val
        try:
            self._temp_ctx.cleanup()
        except OSError:
            shutil.rmtree(self._temp_ctx.name, ignore_errors=True)

    def __enter__(self) -> "PersistentWebotsRobotSession":
        return self

    def __exit__(self, *_: object) -> None:
        self.close()

    def _reset_world_for_scenario(
        self,
        *,
        seed: int,
        hw_plant: HardwarePlantModel,
        physical_motor: DCMotorModel,
        domain_mass_scale: float,
        scen_env: dict[str, str],
    ) -> None:
        """WorldInfo seed, sensor kuyruklari, kutle/CoM ve baslangic pozunu tam sifirlar."""
        try:
            root_children = self.robot.getRoot().getField("children")
            world_info = root_children.getMFNode(0) if root_children else None
            seed_field = world_info.getField("randomSeed") if world_info else None
            if seed_field is not None:
                seed_field.setSFInt32(int(seed))
        except Exception:
            pass

        self.left_motor.setTorque(0.0)
        self.right_motor.setTorque(0.0)
        self.robot.simulationReset()
        self.robot.step(self.timestep)

        for rx_dev in (self.tsop_left, self.tsop_right):
            if rx_dev is not None:
                while rx_dev.getQueueLength() > 0:
                    rx_dev.nextPacket()

        self.left_motor.setAvailableTorque(physical_motor.max_torque)
        self.right_motor.setAvailableTorque(physical_motor.max_torque)
        self.left_motor.setTorque(0.0)
        self.right_motor.setTorque(0.0)
        if self.mass_field is not None:
            self.mass_field.setSFFloat(self.base_body_mass * domain_mass_scale)
        if self.com_field is not None and self.com_field.getCount() > 0:
            self.com_field.setMFVec3f(0, hw_plant.shifted_center_of_mass(self.base_com))

        spawn_trans = list(self.init_trans)
        spawn_rot = list(self.init_rot)
        box_trans = list(self.init_aspirin_trans) if self.init_aspirin_trans else None
        box_rot = list(self.init_aspirin_rot) if self.init_aspirin_rot else None
        init_spawn_pose = scen_env.get("TEST_INIT_POSE", "")
        init_pitch_deg = float(scen_env.get("TEST_INIT_PITCH_DEG", "0.0"))
        if init_spawn_pose:
            parts = [float(x) for x in init_spawn_pose.split(",")]
            if len(parts) >= 3:
                spawn_trans = [parts[0], parts[1], self.init_trans[2]]
                spawn_rot = [0.0, 0.0, 1.0, parts[2]]
                if box_trans is not None and self.init_aspirin_trans is not None:
                    box_trans = [parts[0], parts[1], self.init_aspirin_trans[2]]
                    box_rot = list(spawn_rot)
        elif abs(init_pitch_deg) > 1e-6:
            p_rad = math.radians(init_pitch_deg)
            spawn_rot = [1.0, 0.0, 0.0, p_rad]
            if box_trans is not None and self.init_aspirin_trans is not None:
                dz = self.init_aspirin_trans[2] - self.init_trans[2]
                box_trans = [
                    self.init_trans[0],
                    self.init_trans[1] - dz * math.sin(p_rad),
                    self.init_trans[2] + dz * math.cos(p_rad),
                ]
                box_rot = list(spawn_rot)

        self.robot_node.getField("translation").setSFVec3f(spawn_trans)
        self.robot_node.getField("rotation").setSFRotation(spawn_rot)
        if self.aspirin_node is not None and box_trans is not None and box_rot is not None:
            self.aspirin_node.getField("translation").setSFVec3f(box_trans)
            self.aspirin_node.getField("rotation").setSFRotation(box_rot)

        self.robot.simulationResetPhysics()
        self.robot_node.resetPhysics()
        if self.aspirin_node is not None:
            self.aspirin_node.resetPhysics()

    def _is_payload_dropped(self, cfg: RobotConfig) -> bool:
        if self.aspirin_node is None:
            return False
        box_pos = self.aspirin_node.getPosition()
        rob_pos = self.robot_node.getPosition()
        dw = [box_pos[0] - rob_pos[0], box_pos[1] - rob_pos[1], box_pos[2] - rob_pos[2]]
        rot = self.robot_node.getOrientation()
        dx_loc = rot[0] * dw[0] + rot[3] * dw[1] + rot[6] * dw[2]
        dy_loc = rot[1] * dw[0] + rot[4] * dw[1] + rot[7] * dw[2]
        dz_loc = rot[2] * dw[0] + rot[5] * dw[1] + rot[8] * dw[2]
        return (
            abs(dx_loc) > cfg.mechanics.payload_max_dx_m
            or abs(dy_loc) > cfg.mechanics.payload_max_dy_m
            or dz_loc < cfg.mechanics.payload_min_dz_m
            or dz_loc > cfg.mechanics.payload_max_dz_m
        )

    def _run_scenario(
        self,
        *,
        cfg: RobotConfig,
        controller: LQIController | PIDController,
        seed: int,
        scen_name: str,
        steps: int,
        weight: float,
        scen_env: dict[str, str],
    ) -> dict[str, Any]:
        rng = random.Random(int(seed))
        fusion = SensorFusion.from_config(cfg)
        controller.reset()
        homing = IRHomingController(cfg)
        motor_model = controller.motor
        effective_env = {**os.environ, **scen_env}
        hw_plant = HardwarePlantModel.from_env(cfg, effective_env)

        domain_v_batt = float(scen_env.get("DOMAIN_V_BATTERY", str(cfg.motor.v_battery)))
        domain_mass_scale = float(scen_env.get("DOMAIN_MASS_SCALE", "1.0"))
        domain_pitch_offset_deg = float(scen_env.get("DOMAIN_PITCH_OFFSET_DEG", "0.0"))
        domain_pitch_offset_rad = math.radians(domain_pitch_offset_deg)
        physical_motor = (
            build_motor_model(cfg, v_battery=domain_v_batt)
            if abs(domain_v_batt - cfg.motor.v_battery) > 1e-6
            else motor_model
        )
        v_batt_meas_step = domain_v_batt

        self._reset_world_for_scenario(
            seed=seed,
            hw_plant=hw_plant,
            physical_motor=physical_motor,
            domain_mass_scale=domain_mass_scale,
            scen_env=scen_env,
        )

        n_expected = max(0, steps - 1)
        step_arr = np.empty(n_expected, dtype=float)
        time_arr = np.empty(n_expected, dtype=float)
        pitch_arr = np.empty(n_expected, dtype=float)
        est_err_arr = np.empty(n_expected, dtype=float)
        vel_arr = np.empty(n_expected, dtype=float)
        target_arr = np.empty(n_expected, dtype=float)
        left_v_arr = np.empty(n_expected, dtype=float)
        right_v_arr = np.empty(n_expected, dtype=float)
        box_arr = np.empty(n_expected, dtype=float)
        omega_arr = np.empty(n_expected, dtype=float)
        yaw_rate_arr = np.empty(n_expected, dtype=float)
        slip_arr = np.empty(n_expected, dtype=float)
        turn_omega_arr = np.empty(n_expected, dtype=float)
        turn_target_arr = np.empty(n_expected, dtype=float)
        yaw_deg_arr = np.empty(n_expected, dtype=float)

        push_schedule: dict[int, float] = {}
        test_push_seq = scen_env.get("TEST_PUSH_COMMANDS", "")
        if test_push_seq:
            for item in test_push_seq.split(","):
                if ":" in item:
                    s_str, f_str = item.split(":", 1)
                    push_schedule[int(s_str)] = float(f_str)
        test_drive_seq = scen_env.get("TEST_DRIVE_COMMANDS", "")

        last_raw_left_pos = 0.0
        last_raw_right_pos = 0.0
        last_left_pos = 0.0
        last_right_pos = 0.0
        prev_raw_vel = 0.0
        linear_accel_est = 0.0
        first_step = True
        step_count = 0
        sim_time = 0.0
        rec_idx = 0

        target_velocity = 0.0
        turn_command = 0.0
        push_remaining_steps = 0
        push_force_y = 0.0
        is_homing_scen = scen_name == "homing" or scen_name.startswith("homing_")
        homing_docked_seen = False
        homing_dock_time_s: float | None = None
        homing_max_front_y = -float("inf")
        homing_max_funnel_x = 0.0
        homing_final_yaw_deg = 0.0

        dt = self.dt
        c_off = math.cos(domain_pitch_offset_rad)
        s_off = math.sin(domain_pitch_offset_rad)
        has_pitch_offset = abs(domain_pitch_offset_rad) > 1e-9

        while self.robot.step(self.timestep) != -1:
            step_count += 1
            sim_time += dt

            gyro_vals = self.gyro.getValues()
            accel_vals = self.accel.getValues()
            raw_ay = accel_vals[1]
            raw_az = accel_vals[2]
            if has_pitch_offset:
                raw_ay, raw_az = (
                    raw_ay * c_off + raw_az * s_off,
                    -raw_ay * s_off + raw_az * c_off,
                )

            gyro_x = gyro_vals[0] + rng.gauss(0.0, cfg.fusion.gyro_noise_std)
            accel_y = raw_ay + rng.gauss(0.0, cfg.fusion.accel_noise_std)
            accel_z = raw_az + rng.gauss(0.0, cfg.fusion.accel_noise_std)
            gyro_x, accel_y, accel_z = hw_plant.filter_imu(gyro_x, accel_y, accel_z, dt)

            raw_left_pos = self.left_encoder.getValue()
            raw_right_pos = self.right_encoder.getValue()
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

            phys_omega_left = (raw_left_pos - last_raw_left_pos) / dt
            phys_omega_right = (raw_right_pos - last_raw_right_pos) / dt
            last_raw_left_pos = raw_left_pos
            last_raw_right_pos = raw_right_pos
            omega_left = (left_pos - last_left_pos) / dt
            omega_right = (right_pos - last_right_pos) / dt
            last_left_pos = left_pos
            last_right_pos = right_pos

            raw_wheel_vel = -0.5 * (omega_left + omega_right) * cfg.mechanics.wheel_radius
            raw_linear_accel = (raw_wheel_vel - prev_raw_vel) / dt
            prev_raw_vel = raw_wheel_vel
            linear_accel_est = 0.80 * linear_accel_est + 0.20 * raw_linear_accel

            imu_rpy = self.imu.getRollPitchYaw()
            true_pitch_deg = math.degrees(imu_rpy[0])

            pitch_angle, filtered_rate = fusion.update(
                gyro_x, accel_y, accel_z, dt, linear_accel_y=linear_accel_est
            )
            pitch_deg = math.degrees(pitch_angle)
            controller.update_odometry(omega_left, omega_right, dt, pitch_rate=filtered_rate)

            if self._is_payload_dropped(cfg):
                self.left_motor.setTorque(0.0)
                self.right_motor.setTorque(0.0)
                return {
                    "scenario": scen_name,
                    "weight": float(weight),
                    "failure": "box_dropped_stdout",
                }

            desired_v = 0.0
            desired_turn = 0.0
            sim_key = parse_simulated_key(step_count, test_drive_seq)
            if step_count in push_schedule:
                push_remaining_steps = 8
                push_force_y = push_schedule[step_count]

            if sim_key > 0:
                if sim_key == ord("W"):
                    homing.stop()
                    desired_v += cfg.mechanics.drive_speed
                elif sim_key == ord("S"):
                    homing.stop()
                    desired_v -= cfg.mechanics.drive_speed
                elif sim_key == ord("A"):
                    homing.stop()
                    desired_turn -= cfg.mechanics.turn_speed
                elif sim_key == ord("D"):
                    homing.stop()
                    desired_turn += cfg.mechanics.turn_speed
                elif sim_key == ord("H"):
                    if not homing.active:
                        homing.start()
                elif sim_key == ord(" "):
                    homing.stop()
                    desired_v = 0.0
                    desired_turn = 0.0

            if homing.active and self.dock_node is not None:
                homing.update_odometry(gyro_vals[2], dt)
                tcrt_val = self.tcrt5000.getValue() if self.tcrt5000 else None
                ir_reading = observe_webots_receivers(
                    homing,
                    self.tsop_left,
                    self.tsop_right,
                    tcrt5000_raw=tcrt_val,
                )
                desired_v, desired_turn, is_docked = homing.compute_commands(ir_reading)
                if is_docked:
                    if homing_dock_time_s is None:
                        homing_dock_time_s = sim_time
                    homing_docked_seen = True

            if max(abs(true_pitch_deg), abs(pitch_deg)) > cfg.mechanics.fall_limit_deg:
                self.left_motor.setTorque(0.0)
                self.right_motor.setTorque(0.0)
                return {
                    "scenario": scen_name,
                    "weight": float(weight),
                    "failure": "robot_tipped",
                }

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

            _, _, pwm_left, pwm_right = controller.compute(
                pitch_angle,
                filtered_rate,
                target_velocity,
                desired_v,
                turn_command,
                dt,
                v_battery_meas=v_batt_meas_step,
            )

            v_left = motor_model.pwm_to_voltage(pwm_left, v_battery_meas=v_batt_meas_step)
            v_right = motor_model.pwm_to_voltage(pwm_right, v_battery_meas=v_batt_meas_step)
            tau_left, tau_right, _, _, v_batt_meas_step = hw_plant.step_actuators(
                v_left,
                v_right,
                phys_omega_left,
                phys_omega_right,
                dt,
                physical_motor,
                domain_v_batt,
            )

            if push_remaining_steps > 0:
                push_remaining_steps -= 1
                try:
                    self.robot_node.addForceWithOffset(
                        [0.0, push_force_y, 0.0], [0.0, 0.0, 0.08], True
                    )
                except Exception:
                    try:
                        self.robot_node.addForce([0.0, push_force_y, 0.0], True)
                    except Exception:
                        pass

            self.left_motor.setTorque(tau_left)
            self.right_motor.setTorque(tau_right)

            orientation = self.robot_node.getOrientation()
            velocity = self.robot_node.getVelocity()
            rob_pos_step = self.robot_node.getPosition()
            if is_homing_scen:
                front_y = float(rob_pos_step[1]) + cfg.homing.receiver_forward_offset_m * math.cos(
                    float(imu_rpy[2])
                )
                if front_y > homing_max_front_y:
                    homing_max_front_y = front_y
                if front_y >= 1.380:
                    homing_max_funnel_x = max(homing_max_funnel_x, abs(float(rob_pos_step[0])))
                homing_final_yaw_deg = abs(math.degrees(float(imu_rpy[2])))
            forward_velocity = sum(orientation[i * 3 + 1] * velocity[i] for i in range(3))
            wheel_slips = []
            for node in self.wheel_nodes:
                if node:
                    wv = node.getVelocity()
                    slip = (
                        (wv[0] - wv[4] * cfg.mechanics.wheel_radius) * orientation[1]
                        + (wv[1] + wv[3] * cfg.mechanics.wheel_radius) * orientation[4]
                    )
                    wheel_slips.append(slip)
            slip_speed = max((abs(x) for x in wheel_slips), default=float("nan"))

            if rec_idx < n_expected:
                step_arr[rec_idx] = float(step_count)
                time_arr[rec_idx] = sim_time
                pitch_arr[rec_idx] = true_pitch_deg
                est_err_arr[rec_idx] = pitch_deg - (true_pitch_deg + domain_pitch_offset_deg)
                vel_arr[rec_idx] = forward_velocity
                target_arr[rec_idx] = target_velocity
                left_v_arr[rec_idx] = v_left
                right_v_arr[rec_idx] = v_right
                box_arr[rec_idx] = 0.0
                omega_arr[rec_idx] = 0.5 * (omega_left + omega_right)
                yaw_rate_arr[rec_idx] = velocity[5]
                slip_arr[rec_idx] = slip_speed
                turn_omega_arr[rec_idx] = controller.turn_omega
                turn_target_arr[rec_idx] = turn_command
                yaw_deg_arr[rec_idx] = math.degrees(float(imu_rpy[2]))
                rec_idx += 1

            if step_count >= steps:
                break

        self.left_motor.setTorque(0.0)
        self.right_motor.setTorque(0.0)

        return score_arrays(
            step=step_arr[:rec_idx],
            time_arr=time_arr[:rec_idx],
            pitch=pitch_arr[:rec_idx],
            velocity=vel_arr[:rec_idx],
            target=target_arr[:rec_idx],
            left_volts=left_v_arr[:rec_idx],
            right_volts=right_v_arr[:rec_idx],
            box_dropped=box_arr[:rec_idx],
            omega=omega_arr[:rec_idx],
            yaw_rate=yaw_rate_arr[:rec_idx],
            slip_speed=slip_arr[:rec_idx],
            est_pitch_err=est_err_arr[:rec_idx],
            turn_omega=turn_omega_arr[:rec_idx],
            turn_target=turn_target_arr[:rec_idx],
            yaw_deg=yaw_deg_arr[:rec_idx],
            steps=steps,
            scenario_name=scen_name,
            weight=weight,
            homing_docked_flag=homing_docked_seen,
            homing_dock_time_s=homing_dock_time_s,
            homing_max_front_y=homing_max_front_y if is_homing_scen else None,
            homing_max_funnel_x=homing_max_funnel_x if is_homing_scen else None,
            homing_final_yaw_deg=homing_final_yaw_deg if is_homing_scen else None,
            v_battery=domain_v_batt,
        )

    def __call__(
        self,
        trial_number: int,
        target: str,
        base_controller: str | None,
        params: dict[str, float],
    ) -> tuple[bool, float, dict[str, Any]]:
        if (target == "homing" or self.include_homing) and not self.use_homing_world:
            raise RuntimeError(
                "PersistentWebotsRobotSession was started without 'ir_beacon'; "
                "initialize with target='homing' or include_homing=True."
            )
        scenarios = scenarios_for_target(
            target,
            fast=self.fast,
            include_homing=self.include_homing,
        )
        self.target = target
        self.scenarios = scenarios

        try:
            cfg, ctrl_mode, dob_enabled, controller, meta = build_runtime_controller(
                target=target,
                base_controller=base_controller,
                params=params,
            )
        except (ValueError, RuntimeError) as exc:
            return False, 1e7, {"eligible": False, "failed_reasons": [str(exc)], "cost": 1e7}

        controllers_to_run: list[tuple[str, LQIController | PIDController]]
        if target == "fusion" and ctrl_mode == "both":
            pid_ctrl = PIDController(cfg)
            pid_ctrl.dob.set_enabled(dob_enabled)
            lqi_ctrl = LQIController(cfg)
            lqi_ctrl.dob.set_enabled(dob_enabled)
            controllers_to_run = [("pid", pid_ctrl), ("lqi", lqi_ctrl)]
        else:
            controllers_to_run = [("", controller)]

        bundle: dict[str, dict[str, Any]] = {}
        early_stop = False
        for seed_idx, seed in enumerate(self.seeds):
            if early_stop:
                break
            domain_extra = (
                domain_params_for_seed(seed) if (len(self.seeds) > 1 and seed_idx > 0) else {}
            )
            domain_extra.pop("DOMAIN_ENCODER_PPR", None)
            for ctrl_tag, active_ctrl in controllers_to_run:
                if early_stop:
                    break
                for scen_name, (steps, weight, scen_env) in scenarios.items():
                    run_key = (
                        f"seed_{seed}_{ctrl_tag}_{scen_name}"
                        if ctrl_tag
                        else f"seed_{seed}_{scen_name}"
                    )
                    merged_env = dict(domain_extra)
                    merged_env.update(scen_env)
                    bundle[run_key] = self._run_scenario(
                        cfg=cfg,
                        controller=active_ctrl,
                        seed=seed,
                        scen_name=scen_name,
                        steps=steps,
                        weight=weight,
                        scen_env=merged_env,
                    )
                    if should_early_stop(bundle[run_key], scen_name, trial_number):
                        early_stop = True
                        break

        eligible, total_cost, summary = score_run_bundle(
            bundle,
            total_expected=len(self.seeds) * len(scenarios) * len(controllers_to_run),
            scoring_profile=scoring_profile_for_target(target),
        )
        summary["controller_meta"] = meta
        return eligible, total_cost, summary
