"""
================================================================================
MODUL: GERCEK DONANIM FAZ GECIKMESI, DISLI BOSLUGU VE PIL COKMESI MODELI
================================================================================
Webots dijital ikizini gercek ESP32 + MPU-6050 + JGB37-520 + 3S Li-ion
donanimina yaklastirmak icin modellenmeyen fiziksel kusurlari benzetimler:
  1. MPU-6050 42 Hz DLPF + I2C tasima gecikmesi (`imu_delay_s`, kesirli FIFO),
  2. Armatur L/R + LEDC PWM + hesaplama gecikmesi (`actuator_tau_s` 1. derece lag),
  3. JGB37-520 30:1 metal reduktor cikis mili disli boslugu (`gearbox_backlash_deg`),
  4. 4x kuadratur Hall enkoder konum nicemlemesi (`encoder_ppr`, 1320 PPR),
  5. 3S 18650 + BMS + 3A sigorta ic direnci kaynakli yuk altinda pil gerilimi cokmesi,
  6. Baslangic kalibrasyonundan kalan artık jiroskop ofseti (`gyro_bias_init_rads`).
================================================================================
"""

from __future__ import annotations

from collections import deque
from collections.abc import Mapping
import math
import os

from .config import CONFIG, RobotConfig
from .dc_motor_model import DCMotorModel, clamp


def _parse_bool_env(val: str | None, default: bool) -> bool:
    if val is None or val.strip() == "":
        return default
    low = val.strip().lower()
    if low in ("1", "true", "yes", "on"):
        return True
    if low in ("0", "false", "no", "off"):
        return False
    return default


def _parse_float_env(val: str | None, default: float) -> float:
    if val is None or val.strip() == "":
        return default
    return float(val)


class HardwarePlantModel:
    """Donanim faz gecikmesi, backlash, enkoder nicemlemesi ve pil cokmesi modeli."""

    def __init__(
        self,
        cfg: RobotConfig = CONFIG,
        *,
        enabled: bool | None = None,
        imu_delay_s: float | None = None,
        actuator_tau_s: float | None = None,
        gearbox_backlash_deg: float | None = None,
        encoder_ppr: float | None = None,
        battery_internal_r: float | None = None,
        gyro_bias_init_rads: float | None = None,
        com_offset_x_m: float | None = None,
        com_offset_y_m: float | None = None,
        com_offset_z_m: float | None = None,
        motor_asymmetry: float | None = None,
    ) -> None:
        h = cfg.hardware
        self.cfg = cfg
        self.enabled: bool = h.enabled if enabled is None else bool(enabled)
        self.imu_delay_s: float = max(0.0, h.imu_delay_s if imu_delay_s is None else float(imu_delay_s))
        self.actuator_tau_s: float = max(0.0, h.actuator_tau_s if actuator_tau_s is None else float(actuator_tau_s))
        self.gearbox_backlash_deg: float = max(
            0.0, h.gearbox_backlash_deg if gearbox_backlash_deg is None else float(gearbox_backlash_deg)
        )
        self.encoder_ppr: float = max(0.0, h.encoder_ppr if encoder_ppr is None else float(encoder_ppr))
        self.battery_internal_r: float = max(
            0.0, h.battery_internal_r if battery_internal_r is None else float(battery_internal_r)
        )
        self.gyro_bias_init_rads: float = (
            h.gyro_bias_init_rads if gyro_bias_init_rads is None else float(gyro_bias_init_rads)
        )
        self.com_offset_x_m: float = h.com_offset_x_m if com_offset_x_m is None else float(com_offset_x_m)
        self.com_offset_y_m: float = h.com_offset_y_m if com_offset_y_m is None else float(com_offset_y_m)
        self.com_offset_z_m: float = h.com_offset_z_m if com_offset_z_m is None else float(com_offset_z_m)
        asym_raw = h.motor_asymmetry if motor_asymmetry is None else float(motor_asymmetry)
        self.motor_asymmetry: float = clamp(asym_raw, -0.30, 0.30)

        self._imu_buf: deque[tuple[float, float, float]] = deque(maxlen=64)
        self._v_left_eff: float = 0.0
        self._v_right_eff: float = 0.0
        self._play_left: float = 0.0
        self._play_right: float = 0.0
        self._last_i_batt: float = 0.0

    @classmethod
    def from_env(
        cls, cfg: RobotConfig = CONFIG, env: Mapping[str, str] | None = None
    ) -> "HardwarePlantModel":
        src = os.environ if env is None else env
        h = cfg.hardware
        enabled = _parse_bool_env(src.get("ROBOT_HARDWARE_FIDELITY"), h.enabled)
        imu_delay_s = _parse_float_env(src.get("DOMAIN_IMU_DELAY_S"), h.imu_delay_s)
        actuator_tau_s = _parse_float_env(src.get("DOMAIN_ACTUATOR_TAU_S"), h.actuator_tau_s)
        gearbox_backlash_deg = _parse_float_env(src.get("DOMAIN_BACKLASH_DEG"), h.gearbox_backlash_deg)
        encoder_ppr = _parse_float_env(src.get("DOMAIN_ENCODER_PPR"), h.encoder_ppr)
        battery_internal_r = _parse_float_env(src.get("DOMAIN_BATT_INTERNAL_R"), h.battery_internal_r)
        gyro_bias_init_rads = _parse_float_env(src.get("DOMAIN_GYRO_BIAS_RADS"), h.gyro_bias_init_rads)
        com_offset_x_m = _parse_float_env(src.get("DOMAIN_COM_OFFSET_X_MM"), h.com_offset_x_m * 1000.0) / 1000.0
        com_offset_y_m = _parse_float_env(src.get("DOMAIN_COM_OFFSET_Y_MM"), h.com_offset_y_m * 1000.0) / 1000.0
        com_offset_z_m = _parse_float_env(src.get("DOMAIN_COM_OFFSET_Z_MM"), h.com_offset_z_m * 1000.0) / 1000.0
        motor_asymmetry = _parse_float_env(src.get("DOMAIN_MOTOR_ASYMMETRY"), h.motor_asymmetry)
        return cls(
            cfg,
            enabled=enabled,
            imu_delay_s=imu_delay_s,
            actuator_tau_s=actuator_tau_s,
            gearbox_backlash_deg=gearbox_backlash_deg,
            encoder_ppr=encoder_ppr,
            battery_internal_r=battery_internal_r,
            gyro_bias_init_rads=gyro_bias_init_rads,
            com_offset_x_m=com_offset_x_m,
            com_offset_y_m=com_offset_y_m,
            com_offset_z_m=com_offset_z_m,
            motor_asymmetry=motor_asymmetry,
        )

    def shifted_center_of_mass(
        self, base_com: tuple[float, float, float] | list[float]
    ) -> list[float]:
        """Temel Webots `centerOfMass` vektorune 3 eksenli CoM kacikligini ekler (m)."""
        return [
            float(base_com[0]) + self.com_offset_x_m,
            float(base_com[1]) + self.com_offset_y_m,
            float(base_com[2]) + self.com_offset_z_m,
        ]

    def reset(self) -> None:
        self._imu_buf.clear()
        self._v_left_eff = 0.0
        self._v_right_eff = 0.0
        self._play_left = 0.0
        self._play_right = 0.0
        self._last_i_batt = 0.0

    def filter_imu(
        self, gyro_x: float, accel_y: float, accel_z: float, dt: float
    ) -> tuple[float, float, float]:
        """Jiroskop artik ofseti ve DLPF/I2C kesirli tasima gecikmesi uygular."""
        gx = float(gyro_x) + self.gyro_bias_init_rads
        ay = float(accel_y)
        az = float(accel_z)
        if not self.enabled or self.imu_delay_s <= 1e-6 or dt <= 1e-6:
            return gx, ay, az

        sample = (gx, ay, az)
        if not self._imu_buf:
            # Baslangicta tamponu ilk ornekle doldurarak yapay basamak sicramasini onle
            n_fill = max(2, min(64, int(math.ceil(self.imu_delay_s / dt)) + 2))
            for _ in range(n_fill):
                self._imu_buf.append(sample)
        else:
            self._imu_buf.append(sample)

        delay_steps = min(float(len(self._imu_buf) - 1), self.imu_delay_s / dt)
        idx_hi = int(math.floor(delay_steps))
        frac = delay_steps - idx_hi
        buf_list = list(self._imu_buf)
        s0 = buf_list[-1 - idx_hi]
        if frac <= 1e-9 or (-2 - idx_hi) < -len(buf_list):
            return s0
        s1 = buf_list[-2 - idx_hi]
        return (
            s0[0] + frac * (s1[0] - s0[0]),
            s0[1] + frac * (s1[1] - s0[1]),
            s0[2] + frac * (s1[2] - s0[2]),
        )

    def quantize_encoder(self, pos_rad: float) -> float:
        """4x kuadratur Hall enkoder aci nicemlemesi uygular."""
        if not self.enabled or self.encoder_ppr <= 0.0:
            return float(pos_rad)
        tick_rad = (2.0 * math.pi) / self.encoder_ppr
        return round(float(pos_rad) / tick_rad) * tick_rad

    @staticmethod
    def _apply_wheel_backlash(
        tau: float,
        omega: float,
        play: float,
        beta: float,
        dt: float,
        c_lash: float = 0.0234,
    ) -> tuple[float, float]:
        del omega  # Disli konumu motor torku tarafindan yonlendirilir; tek yon suruste dis ayrilmaz
        if beta <= 1e-9:
            return tau, 0.0
        if abs(tau) <= 1e-9:
            return 0.0, play

        step_gap = (abs(tau) / max(c_lash, 1e-6)) * dt
        if tau > 0.0:
            if play >= beta - 1e-12:
                return tau, beta
            needed = beta - play
            if step_gap <= needed:
                return 0.0, play + step_gap
            frac_engaged = (step_gap - needed) / max(step_gap, 1e-9)
            return tau * frac_engaged, beta

        if play <= -beta + 1e-12:
            return tau, -beta
        needed = play + beta
        if step_gap <= needed:
            return 0.0, play - step_gap
        frac_engaged = (step_gap - needed) / max(step_gap, 1e-9)
        return tau * frac_engaged, -beta

    def step_actuators(
        self,
        v_left_cmd: float,
        v_right_cmd: float,
        omega_left: float,
        omega_right: float,
        dt: float,
        motor: DCMotorModel,
        v_batt_ocv: float,
    ) -> tuple[float, float, float, float, float]:
        """
        Yuk altinda pil gerilimi cokmesi, armatur/PWM 1. derece gecikmesi ve
        reduktor disli boslugu (backlash) ile fiziksel tekerlek torklarini uretir.
        Donus: (tau_left, tau_right, i_left, i_right, v_batt_loaded)
        """
        vb_ocv = float(v_batt_ocv) if v_batt_ocv > 0.0 else motor.v_battery
        if not self.enabled:
            tau_l, i_l = motor.compute_torque(v_left_cmd, omega_left)
            tau_r, i_r = motor.compute_torque(v_right_cmd, omega_right)
            if abs(self.motor_asymmetry) > 1e-9:
                tau_l *= 1.0 + self.motor_asymmetry
                tau_r *= 1.0 - self.motor_asymmetry
            return tau_l, tau_r, i_l, i_r, vb_ocv

        v_batt_loaded = clamp(vb_ocv - self.battery_internal_r * self._last_i_batt, 6.0, vb_ocv)
        v_l_clamped = clamp(v_left_cmd, -v_batt_loaded, v_batt_loaded)
        v_r_clamped = clamp(v_right_cmd, -v_batt_loaded, v_batt_loaded)

        if self.actuator_tau_s > 1e-6 and dt > 0.0:
            lag_alpha = 1.0 - math.exp(-dt / self.actuator_tau_s)
            self._v_left_eff += lag_alpha * (v_l_clamped - self._v_left_eff)
            self._v_right_eff += lag_alpha * (v_r_clamped - self._v_right_eff)
        else:
            self._v_left_eff = v_l_clamped
            self._v_right_eff = v_r_clamped

        self._v_left_eff = clamp(self._v_left_eff, -v_batt_loaded, v_batt_loaded)
        self._v_right_eff = clamp(self._v_right_eff, -v_batt_loaded, v_batt_loaded)

        tau_l_raw, i_l = motor.compute_torque(self._v_left_eff, omega_left)
        tau_r_raw, i_r = motor.compute_torque(self._v_right_eff, omega_right)

        beta = 0.5 * math.radians(self.gearbox_backlash_deg)
        r_total = max(motor.r_armature + motor.driver_resistance, 1e-6)
        c_lash = (motor.kt_wheel * motor.ke_wheel) / r_total
        tau_l, self._play_left = self._apply_wheel_backlash(
            tau_l_raw, omega_left, self._play_left, beta, dt, c_lash=c_lash
        )
        tau_r, self._play_right = self._apply_wheel_backlash(
            tau_r_raw, omega_right, self._play_right, beta, dt, c_lash=c_lash
        )
        if abs(self.motor_asymmetry) > 1e-9:
            tau_l *= 1.0 + self.motor_asymmetry
            tau_r *= 1.0 - self.motor_asymmetry

        self._last_i_batt = motor.estimate_battery_current(
            self._v_left_eff, i_l, self._v_right_eff, i_r, v_batt=v_batt_loaded
        )
        return tau_l, tau_r, i_l, i_r, v_batt_loaded
