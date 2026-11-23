"""
================================================================================
MODUL: 5-DURUMLU AYRIK ZAMANLI LQI DENGE VE PI DONUS KONTROLCUSU
================================================================================
DARE (Discrete Algebraic Riccati Equation) cozumuyle elde edilen 5 durumlu
[pos_err, vel, theta_fwd, theta_dot_fwd, z_int] tam durum geri beslemeli
kontrol yasasini, mevcut %85 ters EMK ileri beslemesi, surtunme telafisi
(u_stiction) ve denge oncelikli diferansiyel PI donus katmaniyla birlestirir.

PIDController ile birebir ayni cagri sozlesmesini (update_odometry, compute, reset)
uygular; canli gecisler icin `sync_from()` bumpless transfer destegi sunar.
================================================================================
"""

from dataclasses import dataclass
import json
import math
import os
from pathlib import Path

from .config import CONFIG, RobotConfig
from .dc_motor_model import DCMotorModel, clamp
from .disturbance_observer import DisturbanceObserver


@dataclass(frozen=True)
class LQIGains:
    """5-durumlu ayrık zamanlı LQI (DARE) geri besleme katsayıları."""

    k_x: float = 10.6835          # Konum geri beslemesi (V/m)
    k_v: float = 19.9004          # Doğrusal hız geri beslemesi (V/(m/s))
    k_theta: float = 50.3282      # Gövde eğim açısı geri beslemesi (V/rad)
    k_theta_dot: float = 2.6055   # Gövde açısal hız sönümlemesi (V/(rad/s))
    k_i: float = 2.5043           # 5. durum konum/ofset integrali (V/(m*s))


class LQIController:
    """
    5-durumlu ayrık zamanlı LQI denge ve enkoder geri beslemeli PI dönüş kontrolcüsü.
    Mevcut Kaskad PID'den tamamen bağımsızdır ve aynı fiziksel motor/PWM arayüzünü kullanır.
    """

    def __init__(self, cfg: RobotConfig = CONFIG, gains: LQIGains | None = None):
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

        active_gains = gains if gains is not None else LQIGains()
        self.k_x: float = active_gains.k_x
        self.k_v: float = active_gains.k_v
        self.k_theta: float = active_gains.k_theta
        self.k_theta_dot: float = active_gains.k_theta_dot
        self.k_i: float = active_gains.k_i

        # Tekrarlanabilir DARE denemeleri için harici JSON kazanç yükleme desteği
        gains_file = os.environ.get("LQI_GAINS_FILE")
        if gains_file:
            raw = json.loads(Path(gains_file).read_text(encoding="utf-8"))
            allowed = ("k_x", "k_v", "k_theta", "k_theta_dot", "k_i")
            for key in allowed:
                if key not in raw:
                    raise ValueError(f"LQI gains file missing key: {key}")
                val = raw[key]
                if (
                    isinstance(val, bool)
                    or not isinstance(val, (int, float))
                    or not math.isfinite(val)
                    or val <= 0
                ):
                    raise ValueError(f"Invalid LQI gain {key}: {val}")
                setattr(self, key, float(val))

        # Durum değişkenleri (PIDController ile aynı alan adları)
        self.robot_pos: float = 0.0
        self.target_pos: float = 0.0
        self.filtered_vel: float = 0.0
        self.raw_vel: float = 0.0
        self.is_holding_pos: bool = True
        self.hold_blend: float = 1.0
        self.z_integral: float = 0.0
        self.last_ref_saturated: bool = False
        self.last_u_fwd: float = 0.0
        self.dob = DisturbanceObserver(cfg)

        # Diferansiyel dönüş kontrol değişkenleri
        self.turn_omega: float = 0.0
        self.omega_left: float = 0.0
        self.omega_right: float = 0.0
        self.KP_TURN: float = cfg.control.kp_turn
        self.KI_TURN: float = cfg.control.ki_turn
        self.turn_integral: float = 0.0
        self.MAX_TURN_VOLTS: float = cfg.control.max_turn_volts
        self.turn_integral_limit: float = cfg.control.turn_integral_limit
        self.turn_friction_tanh_gain: float = cfg.control.turn_friction_tanh_gain
        self.turn_damping_ke_ratio: float = cfg.control.turn_damping_ke_ratio

    def update_odometry(self, omega_left: float, omega_right: float, dt: float) -> float:
        """Tekerlek açısal hızlarından robotun çizgisel hız ve konumunu hesaplar."""
        self.omega_left = omega_left
        self.omega_right = omega_right
        wheel_radius = self.cfg.mechanics.wheel_radius
        v_left = -omega_left * wheel_radius
        v_right = -omega_right * wheel_radius
        raw_vel = (v_left + v_right) / 2.0
        self.raw_vel = raw_vel
        self.turn_omega = (omega_right - omega_left) / 2.0
        self.robot_pos += raw_vel * dt
        alpha = self.cfg.control.odometry_vel_alpha
        self.filtered_vel = (1.0 - alpha) * self.filtered_vel + alpha * raw_vel
        return self.filtered_vel

    def sync_from(self, other: object) -> None:
        """
        Başka bir kontrolcüden (ör. PIDController) canlı geçişte iç durumu
        darbesiz (bumpless) olarak devralır.
        """
        self.robot_pos = float(getattr(other, "robot_pos", self.robot_pos))
        self.target_pos = float(getattr(other, "target_pos", self.target_pos))
        self.filtered_vel = float(getattr(other, "filtered_vel", self.filtered_vel))
        self.is_holding_pos = bool(getattr(other, "is_holding_pos", self.is_holding_pos))
        self.hold_blend = float(getattr(other, "hold_blend", self.hold_blend))
        self.turn_omega = float(getattr(other, "turn_omega", self.turn_omega))
        self.omega_left = float(getattr(other, "omega_left", self.omega_left))
        self.omega_right = float(getattr(other, "omega_right", self.omega_right))
        self.turn_integral = float(getattr(other, "turn_integral", self.turn_integral))

        if hasattr(other, "pitch_trim") and hasattr(other, "KP_VOLT"):
            eq_volts = float(other.KP_VOLT) * float(other.pitch_trim)
            z_int_max = (self.k_theta * self.cfg.control.max_pitch_trim) / max(self.k_i, 1e-6)
            self.z_integral = clamp(eq_volts / max(self.k_i, 1e-6), -z_int_max, z_int_max)

        if hasattr(other, "dob") and isinstance(other.dob, DisturbanceObserver):
            self.dob.sync_from(other.dob)

    def compute(
        self,
        pitch_angle: float,
        filtered_rate: float,
        target_velocity: float,
        desired_v: float,
        turn_command: float,
        dt: float,
        v_battery_meas: float | None = None,
    ) -> tuple[float, float, int, int]:
        """
        5-durumlu LQI denge kontrolü, PI dönüş ve %85 ters EMK ileri beslemesiyle
        fiziksel motor gerilimlerini ve 8-bit PWM komutlarını hesaplar.
        Dönüş: (v_left_volts, v_right_volts, pwm_left, pwm_right)
        """
        c = self.cfg.control
        v_batt = (
            self.motor.v_battery
            if v_battery_meas is None or v_battery_meas <= 0
            else float(v_battery_meas)
        )

        # İşaret dönüşümü: öne eğilme +theta_fwd = -pitch_angle
        theta_fwd = -pitch_angle
        theta_dot_fwd = -filtered_rate
        d_theta_hat = self.dob.update(self.raw_vel, pitch_angle, filtered_rate, dt)

        u_outer_max = self.k_theta * c.max_pitch_target
        u_total_max = self.k_theta * c.max_total_pitch_target
        z_int_max = (self.k_theta * c.max_pitch_trim) / max(self.k_i, 1e-6)

        # 1. Dış Durumlar (Konum, Hız, 5. İntegral Durumu z_int)
        cmd_is_zero = (
            abs(desired_v) < c.hold_cmd_threshold
            and abs(target_velocity) < c.hold_vel_threshold
        )
        if cmd_is_zero and (self.is_holding_pos or abs(self.filtered_vel) < c.hold_vel_threshold):
            if not self.is_holding_pos:
                self.is_holding_pos = True
                self.target_pos = self.robot_pos

            pos_err = self.robot_pos - self.target_pos
            if abs(pos_err) > c.hold_max_pos_err or abs(self.filtered_vel) > c.hold_reanchor_vel:
                self.target_pos = self.robot_pos
                pos_err = 0.0

            self.hold_blend = min(1.0, self.hold_blend + dt / 0.25)
            hold_u = self.k_x * pos_err + self.k_v * self.filtered_vel
            drive_u = self.k_v * (self.filtered_vel - target_velocity)
            u_outer_raw = self.hold_blend * hold_u + (1.0 - self.hold_blend) * drive_u
            u_outer = clamp(u_outer_raw, -u_outer_max, u_outer_max)

            # Koşullu integral + anti-windup (yalnızca yarı-kararlı duruşta entegre edilir)
            quasi_steady = abs(pitch_angle) < 0.045 and abs(filtered_rate) < 0.25
            if quasi_steady and (not self.last_ref_saturated or pos_err * self.z_integral < 0.0):
                self.z_integral = clamp(self.z_integral + pos_err * dt, -z_int_max, z_int_max)
        else:
            self.is_holding_pos = False
            self.hold_blend = 0.0
            self.target_pos = self.robot_pos

            v_err = self.filtered_vel - target_velocity
            u_outer = clamp(self.k_v * v_err, -u_outer_max, u_outer_max)

        u_ref_raw = u_outer + self.k_i * self.z_integral
        u_ref_total = clamp(u_ref_raw, -u_total_max, u_total_max)
        self.last_ref_saturated = abs(u_ref_raw) >= u_total_max - 1e-4

        # 2. Tam Durum Geri Beslemesi + DOB Bozucu Telafisi + Sürtünme Telafisi
        theta_fwd_eff = theta_fwd + d_theta_hat
        u_prop_fwd = self.k_theta * theta_fwd_eff + u_ref_total
        u_stiction_fwd = 0.75 * self.motor.deadband_volts * math.tanh(
            c.stiction_tanh_gain * u_prop_fwd
        )
        u_fwd = u_prop_fwd + self.k_theta_dot * theta_dot_fwd + u_stiction_fwd
        self.last_u_fwd = u_fwd
        u_volts = -u_fwd

        # 3. Enkoder Geri Beslemeli Diferansiyel PI Dönüş Kontrolü (Denge Öncelikli)
        total_resistance = self.motor.r_armature + self.motor.driver_resistance
        headroom = min(self.MAX_TURN_VOLTS, max(0.0, v_batt - abs(u_volts)))
        max_turn_speed = self.cfg.mechanics.turn_speed
        target_turn = clamp(turn_command, -max_turn_speed, max_turn_speed)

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

        if abs(target_turn) < 0.001:
            self.turn_integral = 0.0
        else:
            error = target_turn - self.turn_omega
            trial_integral = clamp(
                self.turn_integral + self.KI_TURN * error * dt,
                -self.turn_integral_limit,
                self.turn_integral_limit,
            )
            if (
                abs(turn_volts + trial_integral) <= headroom
                or error * (turn_volts + trial_integral) < 0
            ):
                self.turn_integral = trial_integral

        turn_volts += self.turn_integral
        turn_volts = clamp(turn_volts, -headroom, headroom)

        v_left = clamp(u_volts - turn_volts, -v_batt, v_batt)
        v_right = clamp(u_volts + turn_volts, -v_batt, v_batt)

        # 4. Tekerlek Başına Ters EMK İleri Beslemesi (%85 Back-EMF Feedforward)
        v_left = clamp(
            v_left + c.back_emf_ff_ratio * self.motor.ke_wheel * self.omega_left,
            -v_batt,
            v_batt,
        )
        v_right = clamp(
            v_right + c.back_emf_ff_ratio * self.motor.ke_wheel * self.omega_right,
            -v_batt,
            v_batt,
        )

        pwm_left = self.motor.voltage_to_pwm(v_left, v_battery_meas=v_batt)
        pwm_right = self.motor.voltage_to_pwm(v_right, v_battery_meas=v_batt)

        return v_left, v_right, pwm_left, pwm_right

    def reset(self) -> None:
        """Kontrolcü durum ve integral değişkenlerini sıfırlar."""
        self.robot_pos = 0.0
        self.target_pos = 0.0
        self.filtered_vel = 0.0
        self.raw_vel = 0.0
        self.is_holding_pos = True
        self.hold_blend = 1.0
        self.z_integral = 0.0
        self.last_ref_saturated = False
        self.last_u_fwd = 0.0
        self.dob.reset()
        self.turn_omega = 0.0
        self.omega_left = 0.0
        self.omega_right = 0.0
        self.turn_integral = 0.0
