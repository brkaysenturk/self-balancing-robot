#!/usr/bin/env python3
"""
================================================================================
MODUL: HIZLI DOGRUSAL-OLMAYAN PYTHON FIZIK IKIZI (STAGE-1 OPTUNA EVALUATOR)
================================================================================
Stage-1 (Hizli Python Optuna On-Taramasi) icin saf Python / NumPy tabanli
dogrusal-olmayan iki tekerlekli ters sarkac, 2B kinematik, sentetik IMU/TCRT/IR
alici ve donanim-sadakatli motor/eyleyici simülatörüdür.

Ayni uretim kontrolculerini (`PIDController`, `LQIController`, `DisturbanceObserver`,
`SensorFusion`, `IRHomingController`, `DCMotorModel`, `HardwarePlantModel`) ve
Webots asamasiyla birebir ayni senaryo/maliyet puanlayicisini (`score_arrays`,
`score_run_bundle`) kullanir.
================================================================================
"""

from __future__ import annotations

import math
import os
from pathlib import Path
import random
import sys
from typing import Any

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
PID_OPT_DIR = ROOT / "analysis" / "controllers" / "pid"
LQI_OPT_DIR = ROOT / "analysis" / "controllers" / "lqi"
CTRL_OPT_DIR = ROOT / "analysis" / "controllers"
for _p in (str(ROOT), str(PID_OPT_DIR), str(LQI_OPT_DIR), str(CTRL_OPT_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from analysis.controllers.optuna_suite import (  # noqa: E402
    build_motor_model,
    build_runtime_controller,
    parse_simulated_key,
    scenarios_for_target,
    score_arrays,
    score_run_bundle,
    scoring_profile_for_target,
    should_early_stop,
)
from design_lqi import PlantParameters  # noqa: E402
from self_balancing_robot import (  # noqa: E402
    CONFIG,
    HardwarePlantModel,
    IRHomingController,
    LQIController,
    PIDController,
    RobotConfig,
    SensorFusion,
)
from simulation_runner import domain_params_for_seed  # noqa: E402


def _synthesize_tcrt5000(front_x: float, front_y: float) -> float | None:
    """
    `webots/worlds/self_balancing_robot.wbt` istasyon tampon yuzeyine (Y=1.453 m)
    gore `ir_homing.py` ile uyumlu TCRT5000 ADC degeri uretir.
    """
    if abs(front_x) > 0.075:
        return None
    d_bumper = 1.453 - front_y
    if d_bumper > 0.045:
        return 0.0
    if d_bumper <= 0.0:
        return 4095.0
    if d_bumper <= 0.003:
        return 4095.0 - (d_bumper / 0.003) * 195.0
    if d_bumper <= 0.012:
        return 3900.0 - ((d_bumper - 0.003) / 0.009) * 900.0
    if d_bumper <= 0.025:
        return 3000.0 - ((d_bumper - 0.012) / 0.013) * 1200.0
    if d_bumper <= 0.035:
        return 1800.0 - ((d_bumper - 0.025) / 0.010) * 1650.0
    return 150.0 * max(0.0, (0.045 - d_bumper) / 0.010)


class _SyntheticWebotsReceiver:
    """Webots `Receiver` API uyumlu Stage-1 sentetik 38 kHz IR alici kuyrugu."""

    def __init__(self, packets: list[tuple[bytes, float, tuple[float, float, float]]]) -> None:
        self._pkts = packets
        self._idx = 0

    def getQueueLength(self) -> int:
        return len(self._pkts) - self._idx

    def getBytes(self) -> bytes:
        return self._pkts[self._idx][0]

    def getSignalStrength(self) -> float:
        return self._pkts[self._idx][1]

    def getEmitterDirection(self) -> tuple[float, float, float]:
        return self._pkts[self._idx][2]

    def nextPacket(self) -> None:
        self._idx += 1


# Webots `webots/worlds/self_balancing_robot.wbt` ile birebir cift-LED verici geometrisi
_IR_EMITTER_SPECS: tuple[tuple[bytes, tuple[float, float, float], tuple[float, float, float]], ...] = (
    (b"L", (-0.012, 1.462, 0.168), (-0.3635, -0.8996, -0.2419)),
    (b"R", (0.012, 1.462, 0.168), (0.3635, -0.8996, -0.2419)),
)
_IR_EMITTER_COS_HALF = math.cos(1.36 * 0.5)
_IR_EMITTER_RANGE_M = 1.2
_IR_RECV_COS_HALF = math.cos(2.10 * 0.5)
_IR_RECV_CANT_RAD = math.radians(15.0)


def _build_synthetic_webots_ir_receivers(
    pos_x: float,
    pos_y: float,
    yaw_rad: float,
    pitch_rad: float,
    cfg: RobotConfig,
) -> tuple[_SyntheticWebotsReceiver, _SyntheticWebotsReceiver]:
    """Webots `ir_emitter_left/right` -> `tsop_left/right` 3B optik paket ureticisi."""
    c_yaw, s_yaw = math.cos(yaw_rad), math.sin(yaw_rad)
    c_pit, s_pit = math.cos(pitch_rad), math.sin(pitch_rad)
    right_ax = (c_yaw, s_yaw, 0.0)
    fwd_h = (-s_yaw, c_yaw, 0.0)
    fwd_ax = (fwd_h[0] * c_pit, fwd_h[1] * c_pit, -s_pit)
    up_ax = (fwd_h[0] * s_pit, fwd_h[1] * s_pit, c_pit)

    half_space = 0.5 * cfg.homing.receiver_spacing_m
    fwd_off = cfg.homing.receiver_forward_offset_m
    recv_z_local = 0.088
    axle_z = cfg.mechanics.wheel_radius

    eyes: list[_SyntheticWebotsReceiver] = []
    for side_sign in (-1.0, 1.0):
        rx_lat = side_sign * half_space
        rpos = (
            pos_x + right_ax[0] * rx_lat + fwd_ax[0] * fwd_off + up_ax[0] * recv_z_local,
            pos_y + right_ax[1] * rx_lat + fwd_ax[1] * fwd_off + up_ax[1] * recv_z_local,
            axle_z + right_ax[2] * rx_lat + fwd_ax[2] * fwd_off + up_ax[2] * recv_z_local,
        )
        # Sol goz +15 deg sola, sag goz +15 deg saga bakar (local +X)
        look_ang = side_sign * _IR_RECV_CANT_RAD
        c_lk, s_lk = math.cos(look_ang), math.sin(look_ang)
        rx_x = (
            fwd_ax[0] * c_lk + right_ax[0] * s_lk,
            fwd_ax[1] * c_lk + right_ax[1] * s_lk,
            fwd_ax[2] * c_lk + right_ax[2] * s_lk,
        )
        rx_y = (
            right_ax[0] * (-c_lk) + fwd_ax[0] * s_lk,
            right_ax[1] * (-c_lk) + fwd_ax[1] * s_lk,
            right_ax[2] * (-c_lk) + fwd_ax[2] * s_lk,
        )
        rx_z = up_ax

        pkts: list[tuple[bytes, float, tuple[float, float, float]]] = []
        for payload, epos, edir in _IR_EMITTER_SPECS:
            vx = rpos[0] - epos[0]
            vy = rpos[1] - epos[1]
            vz = rpos[2] - epos[2]
            d_sq = vx * vx + vy * vy + vz * vz
            if d_sq <= 1e-8:
                continue
            d = math.sqrt(d_sq)
            if d > _IR_EMITTER_RANGE_M:
                continue
            cos_emit = (vx * edir[0] + vy * edir[1] + vz * edir[2]) / d
            if cos_emit < _IR_EMITTER_COS_HALF:
                continue
            dir_x = (-vx * rx_x[0] - vy * rx_x[1] - vz * rx_x[2]) / d
            if dir_x < _IR_RECV_COS_HALF:
                continue
            dir_y = (-vx * rx_y[0] - vy * rx_y[1] - vz * rx_y[2]) / d
            dir_z = (-vx * rx_z[0] - vy * rx_z[1] - vz * rx_z[2]) / d
            pkts.append((payload, 1.0 / d_sq, (dir_x, dir_y, dir_z)))
        eyes.append(_SyntheticWebotsReceiver(pkts))
    return eyes[0], eyes[1]


class FastPythonPlantEvaluator:
    """
    Dogrusal-olmayan RK4 govde-tekerlek dinamigi ve sentetik sensor modeliyle
    Stage-1 Optuna denemelerini Webots baslatmadan hizla degerlendirir.
    """

    def __init__(
        self,
        *,
        target: str = "pid",
        seeds: tuple[int, ...] = (42,),
        fast: bool = False,
        include_homing: bool = False,
        n_substeps: int = 5,
    ) -> None:
        self.target = target
        self.seeds = tuple(seeds) if seeds else (42,)
        self.fast = bool(fast)
        self.include_homing = bool(include_homing)
        self.n_substeps = max(1, int(n_substeps))
        self.dt = 0.01
        self.plant = PlantParameters()
        self.scenarios = scenarios_for_target(
            target,
            fast=self.fast,
            include_homing=self.include_homing,
        )
        self.scoring_profile = scoring_profile_for_target(target)

    def _rk4_step(
        self,
        state: list[float],
        *,
        tau_left: float,
        tau_right: float,
        f_push_y: float,
        m_body: float,
        com_l: float,
        com_y_off: float,
        dt: float,
    ) -> tuple[list[float], float, float]:
        """8-durumlu [x_s, v, theta_fwd, theta_dot_fwd, pos_x, pos_y, yaw, yaw_rate] RK4 adimi."""
        p = self.plant
        m_wheel = p.m_wheel
        r_w = p.wheel_radius
        i_wheel = 0.5 * m_wheel * (r_w * r_w)
        i_body = p.i_body
        g = p.gravity
        b_joint = 0.001
        track = CONFIG.mechanics.track_width
        half_track_r = track / (2.0 * r_w)
        i_yaw = 0.0042
        b_yaw = 2.0 * b_joint * (half_track_r * half_track_r)
        z_push = 0.08

        m11 = m_body + 2.0 * m_wheel + 2.0 * i_wheel / (r_w * r_w)
        m22 = i_body + m_body * (com_l * com_l)
        tau_fwd = -(tau_left + tau_right)
        tau_yaw = (tau_left - tau_right) * half_track_r

        def deriv(s: list[float]) -> tuple[list[float], float, float]:
            _, v, theta, theta_dot, _, _, yaw, yaw_rate = s
            c_th = math.cos(theta)
            s_th = math.sin(theta)
            tau_damp = -2.0 * b_joint * (v / r_w - theta_dot)
            tau_net_fwd = tau_fwd + tau_damp

            m12 = m_body * com_l * c_th
            det = max(m11 * m22 - m12 * m12, 1e-9)

            q1 = (
                tau_net_fwd / r_w
                + m_body * com_l * s_th * (theta_dot * theta_dot)
                + f_push_y
            )
            q2 = (
                -tau_net_fwd
                + m_body * g * (com_l * s_th + com_y_off * c_th)
                + f_push_y * z_push * c_th
            )

            x_ddot = (m22 * q1 - m12 * q2) / det
            theta_ddot = (m11 * q2 - m12 * q1) / det
            yaw_ddot = (tau_yaw - b_yaw * yaw_rate) / i_yaw

            dx = -v * math.sin(yaw)
            dy = v * math.cos(yaw)
            return (
                [v, x_ddot, theta_dot, theta_ddot, dx, dy, yaw_rate, yaw_ddot],
                x_ddot,
                theta_ddot,
            )

        sub_dt = dt / self.n_substeps
        cur = list(state)
        last_x_ddot = 0.0
        last_theta_ddot = 0.0
        for _ in range(self.n_substeps):
            k1, xd1, td1 = deriv(cur)
            s2 = [cur[i] + 0.5 * sub_dt * k1[i] for i in range(8)]
            k2, _, _ = deriv(s2)
            s3 = [cur[i] + 0.5 * sub_dt * k2[i] for i in range(8)]
            k3, _, _ = deriv(s3)
            s4 = [cur[i] + sub_dt * k3[i] for i in range(8)]
            k4, xd4, td4 = deriv(s4)
            cur = [
                cur[i] + (sub_dt / 6.0) * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i])
                for i in range(8)
            ]
            last_x_ddot = 0.5 * (xd1 + xd4)
            last_theta_ddot = 0.5 * (td1 + td4)

        return cur, last_x_ddot, last_theta_ddot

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

        m_body = self.plant.m_body * domain_mass_scale
        com_l = max(0.02, self.plant.com_height + hw_plant.com_offset_z_m)
        com_y_off = hw_plant.com_offset_y_m

        pos_x0, pos_y0, yaw0 = 0.0, 0.0, 0.0
        init_spawn_pose = scen_env.get("TEST_INIT_POSE", "")
        init_pitch_deg = float(scen_env.get("TEST_INIT_PITCH_DEG", "0.0"))
        if init_spawn_pose:
            parts = [float(x) for x in init_spawn_pose.split(",")]
            if len(parts) >= 3:
                pos_x0, pos_y0, yaw0 = parts[0], parts[1], parts[2]

        # [x_s, v, theta_fwd, theta_dot_fwd, pos_x, pos_y, yaw, yaw_rate]
        theta_fwd0 = -math.radians(init_pitch_deg)
        state = [0.0, 0.0, theta_fwd0, 0.0, pos_x0, pos_y0, yaw0, 0.0]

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

        dt = self.dt
        r_w = cfg.mechanics.wheel_radius
        half_track_r = cfg.mechanics.track_width / (2.0 * r_w)
        normal_wheel_force = 0.5 * (m_body + 2.0 * self.plant.m_wheel) * self.plant.gravity
        traction_limit = 1.8 * normal_wheel_force

        raw_left_pos = 0.0
        raw_right_pos = 0.0
        last_raw_left_pos = 0.0
        last_raw_right_pos = 0.0
        last_left_pos = 0.0
        last_right_pos = 0.0
        prev_raw_vel = 0.0
        linear_accel_est = 0.0
        box_z_rel = 0.0
        box_vz_rel = 0.0
        x_ddot_prev = 0.0
        theta_ddot_prev = 0.0
        first_step = True

        target_velocity = 0.0
        turn_command = 0.0
        push_remaining_steps = 0
        push_force_y = 0.0
        sim_time = 0.0
        rec_idx = 0

        is_homing_scen = scen_name == "homing" or scen_name.startswith("homing_")
        homing_docked_seen = False
        homing_dock_time_s: float | None = None
        homing_max_front_y = -float("inf")
        homing_max_funnel_x = 0.0
        homing_final_yaw_deg = 0.0

        c_off = math.cos(domain_pitch_offset_rad)
        s_off = math.sin(domain_pitch_offset_rad)
        has_pitch_offset = abs(domain_pitch_offset_rad) > 1e-9

        for step_count in range(1, steps + 1):
            sim_time += dt

            _, v_cur, theta_fwd, theta_dot_fwd, pos_x, pos_y, yaw, yaw_rate = state
            true_pitch_rad = -theta_fwd
            true_pitch_deg = math.degrees(true_pitch_rad)
            true_pitch_rate = -theta_dot_fwd

            # Sentetik IMU (tekerlek dogrusal ivmesi + kaldirac kolu tegetsel ivmesi)
            raw_ay = (
                self.plant.gravity * math.sin(true_pitch_rad)
                + x_ddot_prev * math.cos(true_pitch_rad)
                - cfg.fusion.imu_height_m * (-theta_ddot_prev)
            )
            raw_az = (
                self.plant.gravity * math.cos(true_pitch_rad)
                - x_ddot_prev * math.sin(true_pitch_rad)
                - cfg.fusion.imu_height_m * (true_pitch_rate * true_pitch_rate)
            )
            if has_pitch_offset:
                raw_ay, raw_az = (
                    raw_ay * c_off + raw_az * s_off,
                    -raw_ay * s_off + raw_az * c_off,
                )

            gyro_x = true_pitch_rate + rng.gauss(0.0, cfg.fusion.gyro_noise_std)
            accel_y = raw_ay + rng.gauss(0.0, cfg.fusion.accel_noise_std)
            accel_z = raw_az + rng.gauss(0.0, cfg.fusion.accel_noise_std)
            gyro_x, accel_y, accel_z = hw_plant.filter_imu(gyro_x, accel_y, accel_z, dt)

            left_pos = hw_plant.quantize_encoder(raw_left_pos)
            right_pos = hw_plant.quantize_encoder(raw_right_pos)

            if first_step:
                last_raw_left_pos = raw_left_pos
                last_raw_right_pos = raw_right_pos
                last_left_pos = left_pos
                last_right_pos = right_pos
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

            raw_wheel_vel = -0.5 * (omega_left + omega_right) * r_w
            raw_linear_accel = (raw_wheel_vel - prev_raw_vel) / dt
            prev_raw_vel = raw_wheel_vel
            linear_accel_est = 0.80 * linear_accel_est + 0.20 * raw_linear_accel

            pitch_angle, filtered_rate = fusion.update(
                gyro_x, accel_y, accel_z, dt, linear_accel_y=linear_accel_est
            )
            pitch_deg = math.degrees(pitch_angle)
            controller.update_odometry(omega_left, omega_right, dt, pitch_rate=filtered_rate)

            # Katman 4 Aspirin kaset yuvasi (20 mm duvar yuksekligi, kutu CoM = 12 mm):
            # Kutu 4 duvarli yuvanin icine gomulu oldugundan yalnizca dikey normal kuvvet
            # bosalmasiyla 20 mm duvari asarsa veya govde asiri egilirse duser.
            a_box_norm = (
                self.plant.gravity * math.cos(theta_fwd)
                + x_ddot_prev * math.sin(theta_fwd)
                - 0.135 * (theta_dot_fwd * theta_dot_fwd)
            )
            box_vz_rel += (-a_box_norm) * dt
            box_z_rel += box_vz_rel * dt
            if box_z_rel <= 0.0:
                box_z_rel = 0.0
                if box_vz_rel < 0.0:
                    box_vz_rel = 0.0
            if abs(true_pitch_deg) > 26.0 or box_z_rel > 0.020:
                return {
                    "scenario": scen_name,
                    "weight": float(weight),
                    "failure": "box_dropped_stdout",
                }

            if max(abs(true_pitch_deg), abs(pitch_deg)) > cfg.mechanics.fall_limit_deg:
                return {
                    "scenario": scen_name,
                    "weight": float(weight),
                    "failure": "robot_tipped",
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

            if homing.active:
                homing.update_odometry(yaw_rate, dt)
                front_x = pos_x - math.sin(yaw) * cfg.homing.receiver_forward_offset_m
                front_y = pos_y + math.cos(yaw) * cfg.homing.receiver_forward_offset_m
                tcrt_val = _synthesize_tcrt5000(front_x, front_y)
                rx_left, rx_right = _build_synthetic_webots_ir_receivers(
                    pos_x, pos_y, yaw, true_pitch_rad, cfg
                )
                ir_reading = homing.observe_webots_receivers(
                    rx_left,
                    rx_right,
                    tcrt5000_raw=tcrt_val,
                )
                desired_v, desired_turn, is_docked = homing.compute_commands(ir_reading)
                if is_docked:
                    if homing_dock_time_s is None:
                        homing_dock_time_s = sim_time
                    homing_docked_seen = True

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

            active_push = 0.0
            if push_remaining_steps > 0:
                push_remaining_steps -= 1
                active_push = push_force_y

            # Webots `robot_node.getVelocity()` govde kutle merkezinin +Y_body eksenindeki hizidir
            v_body_fwd = v_cur * math.cos(theta_fwd) + com_l * theta_dot_fwd

            state, x_ddot_prev, theta_ddot_prev = self._rk4_step(
                state,
                tau_left=tau_left,
                tau_right=tau_right,
                f_push_y=active_push,
                m_body=m_body,
                com_l=com_l,
                com_y_off=com_y_off,
                dt=dt,
            )

            # Enkoder konumlarini gercek fiziksel hizlarla ilerlet
            omega_mean_phys = -state[1] / r_w + state[3]
            omega_diff_phys = -state[7] * half_track_r
            raw_left_pos += (omega_mean_phys - omega_diff_phys) * dt
            raw_right_pos += (omega_mean_phys + omega_diff_phys) * dt

            if is_homing_scen:
                front_y_step = state[5] + cfg.homing.receiver_forward_offset_m * math.cos(state[6])
                if front_y_step > homing_max_front_y:
                    homing_max_front_y = front_y_step
                if front_y_step >= 1.380:
                    homing_max_funnel_x = max(homing_max_funnel_x, abs(state[4]))
                homing_final_yaw_deg = abs(math.degrees(state[6]))

            req_force = max(abs(tau_left / r_w), abs(tau_right / r_w))
            slip_speed = (
                (req_force - traction_limit) / max(traction_limit, 1e-6) * 0.15
                if req_force > traction_limit
                else 0.0
            )

            if rec_idx < n_expected:
                step_arr[rec_idx] = float(step_count)
                time_arr[rec_idx] = sim_time
                pitch_arr[rec_idx] = true_pitch_deg
                est_err_arr[rec_idx] = pitch_deg - (true_pitch_deg + domain_pitch_offset_deg)
                vel_arr[rec_idx] = v_body_fwd
                target_arr[rec_idx] = target_velocity
                left_v_arr[rec_idx] = v_left
                right_v_arr[rec_idx] = v_right
                box_arr[rec_idx] = 0.0
                omega_arr[rec_idx] = 0.5 * (omega_left + omega_right)
                yaw_rate_arr[rec_idx] = yaw_rate
                slip_arr[rec_idx] = slip_speed
                turn_omega_arr[rec_idx] = controller.turn_omega
                turn_target_arr[rec_idx] = turn_command
                yaw_deg_arr[rec_idx] = math.degrees(yaw)
                rec_idx += 1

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
        scenarios = scenarios_for_target(
            target,
            fast=self.fast,
            include_homing=self.include_homing,
        )
        self.target = target
        self.scenarios = scenarios
        self.scoring_profile = scoring_profile_for_target(target)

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
            scoring_profile=self.scoring_profile,
        )
        summary["controller_meta"] = meta
        summary["backend"] = "python"
        return eligible, total_cost, summary
