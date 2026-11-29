"""
================================================================================
MODUL: 2-DURUMLU KALMAN FILTRESI VE SENSOR FUZYONU (SENSOR FUSION)
================================================================================
MPU-6050 jiroskop ve ivmeolcer verilerini dogrusal tekerlek ivmesi + IMU kaldirac
kolu tegetsel ivme telafisi ve adaptif olcum gurultusuyle birlestirerek govde egim
acisini ve EMA filtreli acisal hizi deterministik olarak kestiren saf moduldur.
================================================================================
"""

import json
import math
import os
from pathlib import Path

from .config import CONFIG, RobotConfig


class SensorFusion:
    """2-Durumlu [pitch, gyro_bias] Kalman filtresi ve açısal hız EMA filtresi."""

    def __init__(
        self,
        rate_ema_alpha: float = CONFIG.fusion.rate_ema_alpha,
        min_accel_z_g: float = CONFIG.fusion.min_accel_z_g,
        kf_q_angle: float = CONFIG.fusion.kf_q_angle,
        kf_q_bias: float = CONFIG.fusion.kf_q_bias,
        kf_r_accel: float = CONFIG.fusion.kf_r_accel,
        imu_height_m: float = CONFIG.fusion.imu_height_m,
    ):
        self.rate_ema_alpha = rate_ema_alpha
        self.min_accel_z_g = min_accel_z_g
        self.kf_q_angle = kf_q_angle
        self.kf_q_bias = kf_q_bias
        self.kf_r_accel = kf_r_accel
        self.imu_height_m = imu_height_m

        self.pitch_est = 0.0
        self.filtered_rate = 0.0
        self.gyro_bias = 0.0
        self.prev_unbiased_gyro = 0.0
        self.alpha_est = 0.0
        self.p00 = 1.0e-3
        self.p01 = 0.0
        self.p10 = 0.0
        self.p11 = 1.0e-4
        self.initialized = False

    @classmethod
    def from_config(cls, cfg: RobotConfig = CONFIG) -> "SensorFusion":
        """CONFIG.fusion parametreleriyle SensorFusion örneği oluşturur."""
        f = cfg.fusion
        kwargs: dict[str, float] = {
            "rate_ema_alpha": f.rate_ema_alpha,
            "min_accel_z_g": f.min_accel_z_g,
            "kf_q_angle": f.kf_q_angle,
            "kf_q_bias": f.kf_q_bias,
            "kf_r_accel": f.kf_r_accel,
            "imu_height_m": f.imu_height_m,
        }
        fusion_params_file = os.environ.get("FUSION_PARAMS_FILE")
        if fusion_params_file:
            values = json.loads(Path(fusion_params_file).read_text(encoding="utf-8"))
            allowed = {"kf_q_angle", "kf_q_bias", "kf_r_accel", "rate_ema_alpha"}
            if not isinstance(values, dict) or not values:
                raise ValueError("FUSION_PARAMS_FILE must contain a non-empty JSON object")
            unknown = set(values) - allowed
            if unknown:
                raise ValueError(f"Unknown fusion parameter keys: {sorted(unknown)}")
            for key, value in values.items():
                if (
                    isinstance(value, bool)
                    or not isinstance(value, (int, float))
                    or not math.isfinite(value)
                    or float(value) <= 0.0
                ):
                    raise ValueError(f"Invalid fusion parameter {key}: {value!r}")
                val_f = float(value)
                if key == "rate_ema_alpha" and val_f > 1.0:
                    raise ValueError(f"Invalid fusion parameter {key}: {value!r}")
                kwargs[key] = val_f
        return cls(**kwargs)

    def update(
        self,
        gyro_x: float,
        accel_y: float,
        accel_z: float,
        dt: float,
        linear_accel_y: float = 0.0,
    ) -> tuple[float, float]:
        """
        Sensör verilerini işler; doğrusal ivme + IMU kaldıraç kolu telafili ve
        adaptif darbe kapılı 2-durumlu [pitch, gyro_bias] Kalman filtresi uygular.
        Dönüş: (pitch_angle_rad, filtered_rate_rads)
        """
        unbiased_gyro = gyro_x - self.gyro_bias
        if self.initialized and dt > 1.0e-4:
            raw_alpha = (unbiased_gyro - self.prev_unbiased_gyro) / dt
            self.alpha_est = 0.90 * self.alpha_est + 0.10 * raw_alpha
        else:
            self.alpha_est = 0.0
        self.prev_unbiased_gyro = unbiased_gyro

        # Tekerlek doğrusal ivmesi + mil ekseninden L_imu yükseklikteki teğetsel ivme telafisi
        ay_corr = (
            accel_y
            - linear_accel_y * math.cos(self.pitch_est)
            + self.imu_height_m * self.alpha_est
        )
        accel_pitch = math.atan2(ay_corr, accel_z) if abs(accel_z) > self.min_accel_z_g else 0.0

        if not self.initialized:
            self.pitch_est = accel_pitch
            self.filtered_rate = gyro_x
            self.gyro_bias = 0.0
            self.prev_unbiased_gyro = gyro_x
            self.alpha_est = 0.0
            self.p00 = 1.0e-3
            self.p01 = 0.0
            self.p10 = 0.0
            self.p11 = 1.0e-4
            self.initialized = True
            return self.pitch_est, self.filtered_rate

        # 1. Durum ve 2x2 Kovaryans Önkestirimi
        pitch_pred = self.pitch_est + unbiased_gyro * dt
        dt_scale = dt / 0.01
        p00_pred = self.p00 - dt * (self.p01 + self.p10) + (dt * dt) * self.p11 + self.kf_q_angle * dt_scale
        p01_pred = self.p01 - dt * self.p11
        p10_pred = self.p10 - dt * self.p11
        p11_pred = self.p11 + self.kf_q_bias * dt_scale

        # 2. Adaptif Ölçüm Varyansı (Darbe ve Yüksek İvme Kapısı)
        innov = accel_pitch - pitch_pred
        r_eff = self.kf_r_accel * (
            1.0 + (linear_accel_y / 0.25) ** 2 + (innov / 0.030) ** 2
        )

        # 3. Kalman Kazancı ve Durum/Kovaryans Güncellemesi
        s = p00_pred + r_eff
        k0 = p00_pred / s
        k1 = p10_pred / s

        self.pitch_est = pitch_pred + k0 * innov
        self.gyro_bias = max(-0.05, min(0.05, self.gyro_bias + k1 * innov))

        self.p00 = max(1.0e-9, (1.0 - k0) * p00_pred)
        self.p01 = (1.0 - k0) * p01_pred
        self.p10 = p10_pred - k1 * p00_pred
        self.p11 = max(1.0e-9, p11_pred - k1 * p01_pred)

        # 4. Jiroskop alçak geçiren filtre (EMA - 50 Hz ayrık titremeyi önler)
        corr_gyro = gyro_x - self.gyro_bias
        self.filtered_rate = (
            (1.0 - self.rate_ema_alpha) * self.filtered_rate + self.rate_ema_alpha * corr_gyro
        )

        return self.pitch_est, self.filtered_rate

    def reset(self) -> None:
        """Filtre durumunu başlangıç değerlerine sıfırlar."""
        self.pitch_est = 0.0
        self.filtered_rate = 0.0
        self.gyro_bias = 0.0
        self.prev_unbiased_gyro = 0.0
        self.alpha_est = 0.0
        self.p00 = 1.0e-3
        self.p01 = 0.0
        self.p10 = 0.0
        self.p11 = 1.0e-4
        self.initialized = False
