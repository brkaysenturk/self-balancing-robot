"""
================================================================================
MODUL: PAYLASILAN ACISAL-MOMENTUM BOZUCU GOZLEMLEYICI (DISTURBANCE OBSERVER)
================================================================================
Tekerlek zemin temas noktasi etrafindaki acisal momentum korunumu uzerinden
(d_t(c_v * v + c_w * theta_dot_fwd) = theta_fwd + d_theta):
  - Kalici IMU montaj ofseti,
  - Ilac kutusu yuk / CoM kaymasi,
  - Yavas dis bozucu kuvvetler (itme, zemin surtunme/egim farki)
turev almaksizin (gyro gurultusunu buyutmeden) ve SensorFusion hiz/egim faz
gecikmesine uyumlu Q-filtre ile esdeger egim ofseti olarak kestirilir.

CONFIG.control.enable_dob ile varsayilan durumu acilip kapatilabilir; calisma
aninda `set_enabled()` ile darbesiz (bumpless) gecis desteklenir.
================================================================================
"""

import json
import math
import os
from pathlib import Path

from .config import CONFIG, RobotConfig
from .dc_motor_model import clamp


class DisturbanceObserver:
    """Temas noktasi momentumu tabanli 1. derece Q-filtre + 1. derece momentum gozlemleyicisi."""

    def __init__(self, cfg: RobotConfig = CONFIG):
        self.cfg = cfg
        c = cfg.control
        self.enabled: bool = c.enable_dob
        self.omega: float = c.dob_omega
        self.q_omega: float = c.dob_q_omega
        self.max_angle_rad: float = c.dob_max_angle_rad
        self.max_slew_rad_s: float = c.dob_max_slew_rad_s
        self.c_v: float = c.dob_c_v
        self.c_w: float = c.dob_c_w
        self.vel_ema_alpha: float = cfg.fusion.rate_ema_alpha

        dob_params_file = os.environ.get("DOB_PARAMS_FILE")
        if dob_params_file:
            values = json.loads(Path(dob_params_file).read_text(encoding="utf-8"))
            allowed = {"omega", "q_omega", "max_slew_rad_s", "max_angle_rad"}
            if not isinstance(values, dict) or not values:
                raise ValueError("DOB_PARAMS_FILE must contain a non-empty JSON object")
            unknown = set(values) - allowed
            if unknown:
                raise ValueError(f"Unknown DOB parameter keys: {sorted(unknown)}")
            for key, value in values.items():
                if (
                    isinstance(value, bool)
                    or not isinstance(value, (int, float))
                    or not math.isfinite(value)
                    or value <= 0
                ):
                    raise ValueError(f"Invalid DOB parameter {key}: {value!r}")
                setattr(self, key, float(value))

        self.z_dob: float = 0.0
        self.v_ema: float = 0.0
        self.d_theta_hat: float = 0.0
        self._initialized: bool = False

    def set_enabled(
        self, enabled: bool, v_raw: float = 0.0, pitch_rate: float = 0.0
    ) -> None:
        """DOB'yi calisma aninda darbesiz (bumpless) olarak acar veya kapatir."""
        if enabled and not self.enabled:
            self.v_ema = v_raw
            p_mom = self.c_v * self.v_ema + self.c_w * (-pitch_rate)
            self.z_dob = -self.omega * p_mom
            self.d_theta_hat = 0.0
            self._initialized = True
        elif not enabled:
            self.v_ema = 0.0
            self.z_dob = 0.0
            self.d_theta_hat = 0.0
            self._initialized = False
        self.enabled = enabled

    def sync_from(self, other: "DisturbanceObserver") -> None:
        """Kontrolcu gecislerinde baska bir DOB orneginin durumunu devralir."""
        self.enabled = bool(other.enabled)
        self.v_ema = float(other.v_ema)
        self.z_dob = float(other.z_dob)
        self.d_theta_hat = float(other.d_theta_hat)
        self._initialized = bool(other._initialized)

    def update(
        self, v_raw: float, pitch_angle: float, pitch_rate: float, dt: float
    ) -> float:
        """
        10 ms adiminda esdeger bozucu aci kestirimini (radyan, ileri yonlu +d_theta)
        gunceller. Devre disiyken 0.0 dondurur.
        """
        if not self.enabled:
            self.d_theta_hat = 0.0
            return 0.0

        theta_fwd = -pitch_angle
        theta_dot_fwd = -pitch_rate

        if not self._initialized:
            self.v_ema = v_raw
            p_mom = self.c_v * self.v_ema + self.c_w * theta_dot_fwd
            self.z_dob = -self.omega * p_mom
            self._initialized = True
        else:
            a = self.vel_ema_alpha
            self.v_ema = (1.0 - a) * self.v_ema + a * v_raw
            p_mom = self.c_v * self.v_ema + self.c_w * theta_dot_fwd

        d_unclamped = self.z_dob + self.omega * p_mom
        d_raw = clamp(
            d_unclamped,
            -self.max_angle_rad,
            self.max_angle_rad,
        )
        if d_raw != d_unclamped:
            # Doyum aninda gozlemleyici durumunun sinirsiz sarmalanmasini (windup) onle
            self.z_dob = d_raw - self.omega * p_mom
        self.z_dob -= self.omega * (d_raw + theta_fwd) * dt

        q_alpha = clamp(self.q_omega * dt, 0.0, 1.0)
        max_step = self.max_slew_rad_s * dt
        delta = clamp(q_alpha * (d_raw - self.d_theta_hat), -max_step, max_step)
        self.d_theta_hat = clamp(
            self.d_theta_hat + delta,
            -self.max_angle_rad,
            self.max_angle_rad,
        )
        return self.d_theta_hat

    def reset(self) -> None:
        """Gozlemleyici ic durumunu sifirlar (enabled bayragini korur)."""
        self.v_ema = 0.0
        self.z_dob = 0.0
        self.d_theta_hat = 0.0
        self._initialized = False
