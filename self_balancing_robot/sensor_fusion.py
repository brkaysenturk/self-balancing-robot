"""
================================================================================
MODUL: TAMAMLAYICI FILTRE VE SENSOR FUZYONU (SENSOR FUSION)
================================================================================
MPU-6050 jiroskop ve ivmeolcer verilerini birlestirerek gurultuden arindirilmis
govde egim acisini (%98 Gyro + %2 Accel) ve EMA filtreli acisal hizi deterministik
olarak kestiren saf filtre modülüdür.
================================================================================
"""

import math

from .config import CONFIG


class SensorFusion:
    """Deterministik tamamlayıcı filtre (%98 Jiroskop + %2 İvmeölçer) ve açısal hız EMA filtresi."""

    def __init__(
        self,
        alpha: float = CONFIG.fusion.alpha,
        rate_ema_alpha: float = CONFIG.fusion.rate_ema_alpha,
        min_accel_z_g: float = CONFIG.fusion.min_accel_z_g,
    ):
        self.alpha = alpha
        self.rate_ema_alpha = rate_ema_alpha
        self.min_accel_z_g = min_accel_z_g
        self.pitch_est = 0.0
        self.filtered_rate = 0.0
        self.gyro_bias = 0.0
        self.ki_bias = 0.005
        self.initialized = False

    def update(
        self,
        gyro_x: float,
        accel_y: float,
        accel_z: float,
        dt: float,
        linear_accel_y: float = 0.0,
    ) -> tuple[float, float]:
        """
        Sensör verilerini işler; doğrusal ivme telafili, darbe kapılı ve çevrimiçi
        jiroskop kayması (gyro bias) kestirimli 2-durumlu [pitch, gyro_bias]
        tamamlayıcı filtre ile EMA türev filtresi uygular.
        Dönüş: (pitch_angle_rad, filtered_rate_rads)
        """
        ay_corr = accel_y - linear_accel_y * math.cos(self.pitch_est)
        accel_pitch = math.atan2(ay_corr, accel_z) if abs(accel_z) > self.min_accel_z_g else 0.0

        if not self.initialized:
            self.pitch_est = accel_pitch
            self.filtered_rate = gyro_x
            self.gyro_bias = 0.0
            self.initialized = True
            return self.pitch_est, self.filtered_rate

        # 2-Durumlu Tamamlayıcı Filtre ([pitch, gyro_bias] + dinamik ivme kapısı)
        unbiased_gyro = gyro_x - self.gyro_bias
        gyro_pred = self.pitch_est + unbiased_gyro * dt
        innov = accel_pitch - gyro_pred
        accel_weight = 1.0 - self.alpha
        if abs(unbiased_gyro) > 0.02 or abs(linear_accel_y) > 0.05:
            accel_weight /= 1.0 + (abs(innov) / 0.025) ** 2
        else:
            # Durağan / düşük dinamik rejimde jiroskop kaymasını (bias drift) çevrimiçi öğren
            self.gyro_bias = max(-0.05, min(0.05, self.gyro_bias - self.ki_bias * innov * dt))

        self.pitch_est = gyro_pred + accel_weight * innov

        # Jiroskop alçak geçiren filtre (EMA - 50 Hz ayrık titremeyi önler)
        self.filtered_rate = (
            (1.0 - self.rate_ema_alpha) * self.filtered_rate + self.rate_ema_alpha * unbiased_gyro
        )

        return self.pitch_est, self.filtered_rate

    def reset(self) -> None:
        """Filtre durumunu başlangıç değerlerine sıfırlar."""
        self.pitch_est = 0.0
        self.filtered_rate = 0.0
        self.gyro_bias = 0.0
        self.initialized = False
