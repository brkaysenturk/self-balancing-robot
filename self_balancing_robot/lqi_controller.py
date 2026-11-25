"""
================================================================================
MODUL: 5-DURUMLU AYRIK ZAMANLI LQI DENGE VE PI DONUS KONTROLCUSU
================================================================================
DARE (Discrete Algebraic Riccati Equation) cozumuyle elde edilen 5 durumlu
[pos_err, vel, theta_fwd, theta_dot_fwd, z_int] tam durum geri beslemeli
kontrol yasasini, mevcut %85 ters EMK ileri beslemesi, hiz-kapili surtunme
telafisi (u_stiction) ve denge oncelikli diferansiyel PI donus katmaniyla
birlestirir.

PIDController ile birebir ayni cagri sozlesmesini (update_odometry, compute, reset)
uygular; canli gecisler icin `sync_from()` bumpless transfer destegi sunar.
================================================================================
"""

from dataclasses import dataclass
import json
import math
import os
from pathlib import Path

from ._drive_base import _DifferentialDriveBase
from .config import CONFIG, RobotConfig
from .dc_motor_model import clamp


@dataclass(frozen=True)
class LQIGains:
    """5-durumlu ayrık zamanlı LQI (DARE) geri besleme katsayıları."""

    k_x: float = CONFIG.control.lqi_k_x
    k_v: float = CONFIG.control.lqi_k_v
    k_theta: float = CONFIG.control.lqi_k_theta
    k_theta_dot: float = CONFIG.control.lqi_k_theta_dot
    k_i: float = CONFIG.control.lqi_k_i

    @classmethod
    def from_config(cls, cfg: RobotConfig = CONFIG) -> "LQIGains":
        c = cfg.control
        return cls(
            k_x=c.lqi_k_x,
            k_v=c.lqi_k_v,
            k_theta=c.lqi_k_theta,
            k_theta_dot=c.lqi_k_theta_dot,
            k_i=c.lqi_k_i,
        )


class LQIController(_DifferentialDriveBase):
    """
    5-durumlu ayrık zamanlı LQI denge ve enkoder geri beslemeli PI dönüş kontrolcüsü.
    Mevcut Kaskad PID'den tamamen bağımsızdır ve aynı fiziksel motor/PWM arayüzünü kullanır.
    """

    def __init__(self, cfg: RobotConfig = CONFIG, gains: LQIGains | None = None):
        super().__init__(cfg)

        active_gains = gains if gains is not None else LQIGains.from_config(cfg)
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

        # LQI iç durumları
        self.z_integral: float = 0.0
        self.last_ref_saturated: bool = False
        self.last_u_fwd: float = 0.0

    def sync_from(self, other: object) -> None:
        """
        Başka bir kontrolcüden (ör. PIDController) canlı geçişte iç durumu
        darbesiz (bumpless) olarak devralır.
        """
        self._sync_common_state(other)
        self.last_ref_saturated = False

        if hasattr(other, "pitch_trim"):
            eq_volts = self.k_theta * float(other.pitch_trim)
            z_int_max = (self.k_theta * self.cfg.control.max_pitch_trim) / max(self.k_i, 1e-6)
            self.z_integral = clamp(eq_volts / max(self.k_i, 1e-6), -z_int_max, z_int_max)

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
        fiziksel motor gerilimlerini ve 10-bit PWM komutlarını hesaplar.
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
            abs(desired_v) < self.hold_cmd_threshold
            and abs(target_velocity) < self.hold_vel_threshold
        )
        if cmd_is_zero and (self.is_holding_pos or abs(self.filtered_vel) < self.hold_vel_threshold):
            if not self.is_holding_pos:
                self.is_holding_pos = True
                self.target_pos = self.robot_pos

            pos_err = self._apply_sliding_reanchor(dt)
            self.hold_blend = min(1.0, self.hold_blend + dt / 0.25)
            hold_u = self.k_x * pos_err + self.k_v * self.filtered_vel
            drive_u = self.k_v * (self.filtered_vel - target_velocity)
            u_outer_raw = self.hold_blend * hold_u + (1.0 - self.hold_blend) * drive_u
            u_outer = clamp(u_outer_raw, -u_outer_max, u_outer_max)

            # Ofset-bağıl yarı-kararlı kontrol + DOB koordinasyonlu anti-windup
            eq_trim_fwd = (self.k_i * self.z_integral) / max(self.k_theta, 1e-6)
            quasi_steady = abs(theta_fwd + eq_trim_fwd) < 0.045 and abs(filtered_rate) < 0.25
            if quasi_steady and (not self.last_ref_saturated or pos_err * self.z_integral < 0.0):
                int_scale = 0.50 if self.dob.enabled else 1.0
                self.z_integral = clamp(
                    self.z_integral + int_scale * pos_err * dt,
                    -z_int_max,
                    z_int_max,
                )
        else:
            self.is_holding_pos = False
            self.hold_blend = 0.0
            self.target_pos = self.robot_pos

            v_err = self.filtered_vel - target_velocity
            u_outer = clamp(self.k_v * v_err, -u_outer_max, u_outer_max)

            # Sürüşte rampa oturduktan sonra kalıcı hız hatasını kapatmak için integral trimi
            ramp_settled = abs(target_velocity - desired_v) < 0.005
            if (
                not self.dob.enabled
                and ramp_settled
                and (not self.last_ref_saturated or v_err * self.z_integral < 0.0)
            ):
                self.z_integral = clamp(
                    self.z_integral + 0.22 * v_err * dt,
                    -z_int_max,
                    z_int_max,
                )

        u_ref_raw = u_outer + self.k_i * self.z_integral
        u_ref_total = clamp(u_ref_raw, -u_total_max, u_total_max)
        self.last_ref_saturated = abs(u_ref_raw) >= u_total_max - 1e-4

        # 2. Tam Durum Geri Beslemesi + DOB Bozucu Telafisi + Hız-Kapılı Sürtünme Telafisi
        theta_fwd_eff = theta_fwd + d_theta_hat
        u_prop_fwd = self.k_theta * theta_fwd_eff + u_ref_total
        u_balance_fwd = u_prop_fwd + self.k_theta_dot * theta_dot_fwd
        u_balance_volts = -u_balance_fwd
        u_stiction = self._compute_stiction(u_balance_volts)
        u_volts = u_balance_volts + u_stiction
        self.last_u_fwd = -u_volts

        # 3. Enkoder Geri Beslemeli Diferansiyel PI Dönüş, Yönelim Tutma ve Ters EMK FF
        return self._mix_turn_and_back_emf(u_volts, turn_command, dt, v_batt)

    def reset(self) -> None:
        """Kontrolcü durum ve integral değişkenlerini sıfırlar."""
        self._reset_common_state()
        self.z_integral = 0.0
        self.last_ref_saturated = False
        self.last_u_fwd = 0.0
