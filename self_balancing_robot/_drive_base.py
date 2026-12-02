"""
================================================================================
MODUL: ORTAK DIFERANSIYEL SURUS, SURTUNME VE DONUS KATMANI (_DRIVE_BASE)
================================================================================
PIDController ve LQIController tarafindan paylasilan ortak elektromekanik
alt katmandir:
  - Bagil enkoder hizi telafili odometri (v_world = v_enc - R * pitch_rate),
  - Kayan cipa (sliding-leash) yumusak yeniden hizalama,
  - Hiz-kapili (speed-gated) statik kalkis surtunme telafisi,
  - Duz gidiste yonelim tutmali ve Back-EMF farkindalikli headroom'lu PI donus,
  - Kontrolculer arasi ortak durum devri ve sifirlama.
================================================================================
"""

import json
import math
import os
from pathlib import Path

from .config import CONFIG, RobotConfig
from .dc_motor_model import DCMotorModel, clamp
from .disturbance_observer import DisturbanceObserver


class _DifferentialDriveBase:
    """PID ve LQI denge kontrolculeri icin ortak tekerlek, surtunme ve donus alt sinifi."""

    def __init__(self, cfg: RobotConfig = CONFIG):
        self.cfg = cfg
        self.motor = DCMotorModel(
            v_battery=cfg.motor.v_battery,
            r_armature=cfg.motor.r_armature,
            gear_ratio=cfg.motor.gear_ratio,
            kt_motor=cfg.motor.kt_motor,
            ke_motor=cfg.motor.ke_motor,
            efficiency=cfg.motor.efficiency,
            coulomb_friction=cfg.motor.coulomb_friction,
            viscous_friction=cfg.motor.viscous_friction,
            driver_resistance=cfg.motor.driver_resistance,
            deadband_volts=cfg.motor.deadband_volts,
            breakaway_omega=cfg.motor.breakaway_omega,
            coulomb_tanh_gain=cfg.motor.coulomb_tanh_gain,
            zoh_friction_slope=cfg.motor.zoh_friction_slope,
            i_no_load=cfg.motor.i_no_load,
            max_torque=cfg.motor.max_torque,
            max_pwm=cfg.motor.max_pwm,
        )

        c = cfg.control
        self.hold_cmd_threshold: float = c.hold_cmd_threshold
        self.hold_vel_threshold: float = c.hold_vel_threshold
        self.hold_max_pos_err: float = c.hold_max_pos_err
        self.hold_reanchor_vel: float = c.hold_reanchor_vel
        self.odometry_vel_alpha: float = c.odometry_vel_alpha
        self.turn_omega_alpha: float = c.turn_omega_alpha
        self.stiction_tanh_gain: float = c.stiction_tanh_gain
        self.back_emf_ff_ratio: float = c.back_emf_ff_ratio

        # Ortak durum degiskenleri
        self.robot_pos: float = 0.0
        self.target_pos: float = 0.0
        self.filtered_vel: float = 0.0
        self.raw_vel: float = 0.0
        self.is_holding_pos: bool = True
        self.hold_blend: float = 1.0
        self.dob = DisturbanceObserver(cfg)

        # Diferansiyel donus ve yonelim tutma degiskenleri
        self.turn_omega: float = 0.0
        self.omega_left: float = 0.0
        self.omega_right: float = 0.0
        self.KP_TURN: float = c.kp_turn
        self.KI_TURN: float = c.ki_turn
        self.turn_integral: float = 0.0
        self.MAX_TURN_VOLTS: float = c.max_turn_volts
        self.turn_integral_limit: float = c.turn_integral_limit
        self.turn_friction_tanh_gain: float = c.turn_friction_tanh_gain
        self.turn_damping_ke_ratio: float = c.turn_damping_ke_ratio
        self.kp_yaw_hold: float = c.kp_yaw_hold
        self.yaw_hold_max_err: float = c.yaw_hold_max_err
        self.yaw_diff: float = 0.0
        self.target_yaw_diff: float = 0.0
        self._was_turning: bool = False
        self._last_turn_sign: int = 0

        turn_params_file = os.environ.get("TURN_PARAMS_FILE")
        if turn_params_file:
            values = json.loads(Path(turn_params_file).read_text(encoding="utf-8"))
            key_map = {
                "kp_turn": "KP_TURN",
                "ki_turn": "KI_TURN",
                "kp_yaw_hold": "kp_yaw_hold",
                "turn_friction_tanh_gain": "turn_friction_tanh_gain",
                "turn_damping_ke_ratio": "turn_damping_ke_ratio",
            }
            if not isinstance(values, dict) or not values:
                raise ValueError("TURN_PARAMS_FILE must contain a non-empty JSON object")
            unknown = set(values) - set(key_map)
            if unknown:
                raise ValueError(f"Unknown turning parameter keys: {sorted(unknown)}")
            for key, value in values.items():
                if (
                    isinstance(value, bool)
                    or not isinstance(value, (int, float))
                    or not math.isfinite(value)
                ):
                    raise ValueError(f"Invalid turning parameter {key}: {value!r}")
                val_f = float(value)
                if key == "turn_damping_ke_ratio":
                    if val_f < 0.0:
                        raise ValueError(f"Invalid turning parameter {key}: {value!r}")
                elif val_f <= 0.0:
                    raise ValueError(f"Invalid turning parameter {key}: {value!r}")
                setattr(self, key_map[key], val_f)

    def update_odometry(
        self,
        omega_left: float,
        omega_right: float,
        dt: float,
        pitch_rate: float = 0.0,
    ) -> float:
        """
        Tekerlek acisal hizlarindan (ve govde yunuslama hizindan) robotun gercek
        zemin cizgisel hizini, konumunu ve diferansiyel yonelimini hesaplar.
        Webots cercevesinde +pitch_rate arkaya yatmadir -> v_world = v_enc - R * pitch_rate.
        """
        self.omega_left = omega_left
        self.omega_right = omega_right
        wheel_radius = self.cfg.mechanics.wheel_radius
        v_enc = -0.5 * (omega_left + omega_right) * wheel_radius
        raw_vel = v_enc - wheel_radius * pitch_rate
        self.raw_vel = raw_vel
        raw_turn_omega = (omega_right - omega_left) / 2.0
        self.yaw_diff += raw_turn_omega * dt
        t_alpha = self.turn_omega_alpha
        self.turn_omega = (1.0 - t_alpha) * self.turn_omega + t_alpha * raw_turn_omega
        self.robot_pos += raw_vel * dt
        alpha = self.odometry_vel_alpha
        self.filtered_vel = (1.0 - alpha) * self.filtered_vel + alpha * raw_vel
        return self.filtered_vel

    def _apply_sliding_reanchor(self, dt: float) -> float:
        """
        Durus modunda konumu basamak sicramasi yaratmadan kayan sinir (sliding leash)
        ile gunceller ve sinirlanmis konum hatasini dondurur.
        """
        if abs(self.filtered_vel) > self.hold_reanchor_vel:
            reanchor_alpha = min(1.0, dt / 0.15)
            self.target_pos += reanchor_alpha * (self.robot_pos - self.target_pos)

        pos_err = self.robot_pos - self.target_pos
        if pos_err > self.hold_max_pos_err:
            self.target_pos = self.robot_pos - self.hold_max_pos_err
            pos_err = self.hold_max_pos_err
        elif pos_err < -self.hold_max_pos_err:
            self.target_pos = self.robot_pos + self.hold_max_pos_err
            pos_err = -self.hold_max_pos_err
        return pos_err

    def _compute_stiction(self, u_balance: float) -> float:
        """
        Yalnizca durma/kalkis bolgesinde aktif olan, toplam denge gerilimine
        dayali hiz-kapili kuru surtunme (breakaway) telafisi uretir.
        """
        omega_mean = 0.5 * (self.omega_left + self.omega_right)
        static_blend = clamp(
            1.0 - abs(omega_mean) / max(2.0 * self.motor.breakaway_omega, 1e-6),
            0.0,
            1.0,
        )
        return static_blend * 0.65 * self.motor.deadband_volts * math.tanh(
            self.stiction_tanh_gain * u_balance
        )

    def _mix_turn_and_back_emf(
        self,
        u_volts: float,
        turn_command: float,
        dt: float,
        v_batt: float,
    ) -> tuple[float, float, int, int]:
        """
        Back-EMF farkindalikli denge-oncelikli headroom ile diferansiyel donus /
        duz gidis yonelim tutma kontrolu uygular ve 10-bit PWM ciktisini uretir.
        """
        total_resistance = self.motor.r_armature + self.motor.driver_resistance
        v_emf_left = self.back_emf_ff_ratio * self.motor.ke_wheel * self.omega_left
        v_emf_right = self.back_emf_ff_ratio * self.motor.ke_wheel * self.omega_right

        headroom_l = v_batt - abs(u_volts + v_emf_left)
        headroom_r = v_batt - abs(u_volts + v_emf_right)
        headroom = min(
            self.MAX_TURN_VOLTS,
            max(0.0, min(headroom_l, headroom_r)),
        )
        max_turn_speed = self.cfg.mechanics.turn_speed
        target_turn = clamp(turn_command, -max_turn_speed, max_turn_speed)
        turn_sign = 1 if target_turn >= 0.001 else (-1 if target_turn <= -0.001 else 0)
        if turn_sign != self._last_turn_sign:
            self.turn_integral = 0.0
            self.target_yaw_diff = self.yaw_diff
            self._last_turn_sign = turn_sign
            self._was_turning = turn_sign != 0
        is_turning = turn_sign != 0

        if not is_turning:
            self.target_yaw_diff = clamp(
                self.target_yaw_diff,
                self.yaw_diff - self.yaw_hold_max_err,
                self.yaw_diff + self.yaw_hold_max_err,
            )
            yaw_err = self.target_yaw_diff - self.yaw_diff
            turn_volts = self.KP_TURN * (0.0 - self.turn_omega) + self.kp_yaw_hold * yaw_err
            trial_integral = clamp(
                self.turn_integral + 0.25 * self.KI_TURN * yaw_err * dt,
                -self.turn_integral_limit,
                self.turn_integral_limit,
            )
            if (
                abs(turn_volts + trial_integral) <= headroom
                or yaw_err * (turn_volts + trial_integral) < 0.0
            ):
                self.turn_integral = trial_integral
        else:
            self.target_yaw_diff = self.yaw_diff
            friction_ff = self.motor.coulomb_friction * total_resistance / self.motor.kt_wheel
            damping_ff = (
                self.turn_damping_ke_ratio * self.motor.ke_wheel
                + self.motor.viscous_friction * total_resistance / self.motor.kt_wheel
            )
            turn_volts = self.KP_TURN * (target_turn - self.turn_omega)
            turn_volts += (
                friction_ff * math.tanh(self.turn_friction_tanh_gain * target_turn)
                + damping_ff * target_turn
            )

            error = target_turn - self.turn_omega
            trial_integral = clamp(
                self.turn_integral + self.KI_TURN * error * dt,
                -self.turn_integral_limit,
                self.turn_integral_limit,
            )
            if (
                abs(turn_volts + trial_integral) <= headroom
                or error * (turn_volts + trial_integral) < 0.0
            ):
                self.turn_integral = trial_integral

        turn_volts = clamp(turn_volts + self.turn_integral, -headroom, headroom)

        v_left = clamp(u_volts - turn_volts + v_emf_left, -v_batt, v_batt)
        v_right = clamp(u_volts + turn_volts + v_emf_right, -v_batt, v_batt)

        pwm_left = self.motor.voltage_to_pwm(v_left, v_battery_meas=v_batt)
        pwm_right = self.motor.voltage_to_pwm(v_right, v_battery_meas=v_batt)

        return v_left, v_right, pwm_left, pwm_right

    def _sync_common_state(self, other: object) -> None:
        """Kontrolculer arasi canli geciste ortak kinematik ve gozlemleyici durumunu devralir."""
        self.robot_pos = float(getattr(other, "robot_pos", self.robot_pos))
        self.target_pos = float(getattr(other, "target_pos", self.target_pos))
        self.filtered_vel = float(getattr(other, "filtered_vel", self.filtered_vel))
        self.raw_vel = float(getattr(other, "raw_vel", self.raw_vel))
        self.is_holding_pos = bool(getattr(other, "is_holding_pos", self.is_holding_pos))
        self.hold_blend = float(getattr(other, "hold_blend", self.hold_blend))
        self.turn_omega = float(getattr(other, "turn_omega", self.turn_omega))
        self.omega_left = float(getattr(other, "omega_left", self.omega_left))
        self.omega_right = float(getattr(other, "omega_right", self.omega_right))
        self.turn_integral = float(getattr(other, "turn_integral", self.turn_integral))
        self.yaw_diff = float(getattr(other, "yaw_diff", self.yaw_diff))
        self.target_yaw_diff = float(getattr(other, "target_yaw_diff", self.target_yaw_diff))
        self._was_turning = bool(getattr(other, "_was_turning", self._was_turning))
        self._last_turn_sign = int(getattr(other, "_last_turn_sign", self._last_turn_sign))

        if hasattr(other, "dob") and isinstance(other.dob, DisturbanceObserver):
            self.dob.sync_from(other.dob)

    def _reset_common_state(self) -> None:
        """Ortak durum ve integral degiskenlerini sifirlar."""
        self.robot_pos = 0.0
        self.target_pos = 0.0
        self.filtered_vel = 0.0
        self.raw_vel = 0.0
        self.is_holding_pos = True
        self.hold_blend = 1.0
        self.dob.reset()
        self.turn_omega = 0.0
        self.omega_left = 0.0
        self.omega_right = 0.0
        self.turn_integral = 0.0
        self.yaw_diff = 0.0
        self.target_yaw_diff = 0.0
        self._was_turning = False
        self._last_turn_sign = 0
