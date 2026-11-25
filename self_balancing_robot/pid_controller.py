"""
================================================================================
MODUL: KASKAD PID DENGE VE DIFERANSIYEL PI DONUS KONTROLCUSU (PID CONTROLLER)
================================================================================
Ic dongude 100 Hz aci PD kontrolu ile denge gerilimi ureten, dis dongude
histerezisli konum/hiz kaskadi ve surekli trim integraliyle hedef egim acisi
belirleyen, enkoder geri beslemeli denge oncelikli PI donus kontrol katmanidir.
================================================================================
"""

import json
import math
import os
from pathlib import Path

from ._drive_base import _DifferentialDriveBase
from .config import CONFIG, RobotConfig
from .dc_motor_model import clamp


class PIDController(_DifferentialDriveBase):
    """
    PWM/gerilim tabanlı kaskad PID denge ve PI dönüş kontrol algoritması.
    Donanım aktarımı ve ölçüme dayalı kalibrasyon henüz yapılmadı.
    """

    def __init__(self, cfg: RobotConfig = CONFIG):
        super().__init__(cfg)

        # SSOT CONFIG.control altından okunan aktif kazançlar ve eşikler
        self.KP_VOLT: float = cfg.control.kp_volt
        self.KD_VOLT: float = cfg.control.kd_volt
        self.KV_VEL: float = cfg.control.kv_vel
        self.KP_POS: float = cfg.control.kp_pos
        self.KP_VEL_DRIVE: float = cfg.control.kp_vel_drive
        self.KI_VEL_TRIM: float = cfg.control.ki_vel_trim
        self.MAX_PITCH_TARGET: float = cfg.control.max_pitch_target
        self.MAX_PITCH_TRIM: float = cfg.control.max_pitch_trim
        self.MAX_TOTAL_PITCH_TARGET: float = cfg.control.max_total_pitch_target

        # Tekrarlanabilir optimizasyon koşuları için harici parametre dosyası desteği
        parameter_file = os.environ.get("PID_PARAMS_FILE")
        if parameter_file:
            values = json.loads(Path(parameter_file).read_text(encoding="utf-8"))
            allowed = {"KP_VOLT", "KD_VOLT", "KV_VEL", "KP_POS", "KP_VEL_DRIVE"}
            if set(values) != allowed:
                raise ValueError("Parameter file must contain exactly the five voltage gains")
            for key, value in values.items():
                if (
                    isinstance(value, bool)
                    or not isinstance(value, (int, float))
                    or not math.isfinite(value)
                    or value <= 0
                ):
                    raise ValueError(f"Invalid gain: {key}")
                setattr(self, key, float(value))

        trim_gain_env = os.environ.get("PID_TRIM_GAIN")
        if trim_gain_env is not None and trim_gain_env.strip() != "":
            try:
                trim_gain = float(trim_gain_env)
            except ValueError as exc:
                raise ValueError(f"Invalid PID_TRIM_GAIN: {trim_gain_env!r}") from exc
            if not math.isfinite(trim_gain) or trim_gain < 0.0:
                raise ValueError(f"Invalid PID_TRIM_GAIN: {trim_gain_env!r}")
            self.KI_VEL_TRIM = trim_gain

        # Durum değişkenleri
        self.pitch_trim: float = 0.0
        self.last_pitch_target: float = 0.0

    def sync_from(self, other: object) -> None:
        """
        Başka bir kontrolcüden (ör. LQIController) canlı geçişte iç durumu
        darbesiz (bumpless) olarak devralır.
        """
        self._sync_common_state(other)
        if hasattr(other, "k_i") and hasattr(other, "z_integral") and hasattr(other, "k_theta"):
            eq_trim = (float(other.k_i) * float(other.z_integral)) / max(
                float(other.k_theta), 1e-6
            )
            self.pitch_trim = clamp(eq_trim, -self.MAX_PITCH_TRIM, self.MAX_PITCH_TRIM)
            self.last_pitch_target = self.pitch_trim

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
        Denge, dönüş ve ters EMK ileri beslemesiyle gerilim/PWM hesaplar.
        Her çevrimde önce update_odometry ile güncel tekerlek hızlarını verin.
        Dönüş: (v_left_volts, v_right_volts, pwm_left, pwm_right)
        """
        v_batt = (
            self.motor.v_battery
            if v_battery_meas is None or v_battery_meas <= 0
            else float(v_battery_meas)
        )
        d_theta_hat = self.dob.update(self.raw_vel, pitch_angle, filtered_rate, dt)

        # 1. Dış Döngü: Histerezisli Konum/Hız Kaskadı + Sürekli Trim İntegrali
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
            hold_pitch = (self.KP_POS * pos_err) + (self.KV_VEL * self.filtered_vel)
            drive_pitch = -self.KP_VEL_DRIVE * (target_velocity - self.filtered_vel)
            dyn_pitch = clamp(
                self.hold_blend * hold_pitch + (1.0 - self.hold_blend) * drive_pitch,
                -self.MAX_PITCH_TARGET,
                self.MAX_PITCH_TARGET,
            )

            # IMU montaj ofseti / CoM kaymasını sıfır kalıcı konum hatasıyla telafi et
            # Ofset bağıl quasi_steady yüksek kalıcı ofsetlerde (>2.5 deg) trim kilitlenmesini önler
            trim_err = pos_err
            quasi_steady = abs(pitch_angle - self.pitch_trim) < 0.045 and abs(filtered_rate) < 0.25
            if quasi_steady and (
                abs(self.last_pitch_target) < self.MAX_TOTAL_PITCH_TARGET - 1e-4
                or trim_err * self.pitch_trim < 0.0
            ):
                trim_gain = 0.25 * self.KI_VEL_TRIM if self.dob.enabled else self.KI_VEL_TRIM
                self.pitch_trim = clamp(
                    self.pitch_trim + trim_gain * trim_err * dt,
                    -self.MAX_PITCH_TRIM,
                    self.MAX_PITCH_TRIM,
                )
            pitch_target = clamp(
                dyn_pitch + self.pitch_trim,
                -self.MAX_TOTAL_PITCH_TARGET,
                self.MAX_TOTAL_PITCH_TARGET,
            )
        else:
            self.is_holding_pos = False
            self.hold_blend = 0.0
            self.target_pos = self.robot_pos

            vel_err = target_velocity - self.filtered_vel
            dyn_pitch = -clamp(
                self.KP_VEL_DRIVE * vel_err, -self.MAX_PITCH_TARGET, self.MAX_PITCH_TARGET
            )
            # Hız rampası oturduktan sonra kalıcı hız hatasını kapatmak için trim integrali
            trim_err = self.filtered_vel - target_velocity
            ramp_settled = abs(target_velocity - desired_v) < 0.005
            if not self.dob.enabled and ramp_settled and (
                abs(self.last_pitch_target) < self.MAX_TOTAL_PITCH_TARGET - 1e-4
                or trim_err * self.pitch_trim < 0.0
            ):
                self.pitch_trim = clamp(
                    self.pitch_trim + 2.0 * self.KI_VEL_TRIM * trim_err * dt,
                    -self.MAX_PITCH_TRIM,
                    self.MAX_PITCH_TRIM,
                )
            pitch_target = clamp(
                dyn_pitch + self.pitch_trim,
                -self.MAX_TOTAL_PITCH_TARGET,
                self.MAX_TOTAL_PITCH_TARGET,
            )
        self.last_pitch_target = pitch_target

        # 2. İç Döngü: Gerilim PD Denge Kontrolü + DOB Bozucu Telafisi + Hız-Kapılı Sürtünme Telafisi
        pitch_eff = pitch_angle - d_theta_hat
        pitch_error = pitch_eff - pitch_target
        u_prop = self.KP_VOLT * pitch_error
        u_balance = u_prop + (self.KD_VOLT * filtered_rate)
        u_stiction = self._compute_stiction(u_balance)
        u_volts = u_balance + u_stiction

        # 3. Enkoder Geri Beslemeli Diferansiyel PI Dönüş, Yönelim Tutma ve Ters EMK FF
        return self._mix_turn_and_back_emf(u_volts, turn_command, dt, v_batt)

    def reset(self) -> None:
        """Kontrolcü durum ve integral değişkenlerini sıfırlar."""
        self._reset_common_state()
        self.pitch_trim = 0.0
        self.last_pitch_target = 0.0
