"""
================================================================================
MODUL: JGB37-520 DC MOTOR VE TB6612FNG SURUCU FIZIKSEL MODELI (DC MOTOR MODEL)
================================================================================
ESP32 PWM / gerilim komutundan tekerlek torku ve armatur akimi uretimini
modelleyen, Ters EMK (Back-EMF), armatur direnci, reduktor verimi ve
Coulomb/viskoz surtunmeyi hesaplayan fiziksel eyleyici katmanidir.
================================================================================
"""

import math

from .config import CONFIG


def clamp(val: float, min_val: float, max_val: float) -> float:
    return max(min_val, min(val, max_val))


class DCMotorModel:
    """JGB37-520 12V DC redüktörlü motor ve TB6612FNG H-köprüsü elektromekanik modeli."""

    def __init__(
        self,
        v_battery: float = CONFIG.motor.v_battery,
        r_armature: float = CONFIG.motor.r_armature,
        gear_ratio: float = CONFIG.motor.gear_ratio,
        kt_motor: float = CONFIG.motor.kt_motor,
        ke_motor: float = CONFIG.motor.ke_motor,
        efficiency: float = CONFIG.motor.efficiency,
        coulomb_friction: float = CONFIG.motor.coulomb_friction,
        viscous_friction: float = CONFIG.motor.viscous_friction,
        max_current: float | None = None,
        driver_resistance: float = CONFIG.motor.driver_resistance,
        deadband_volts: float = CONFIG.motor.deadband_volts,
        breakaway_omega: float = CONFIG.motor.breakaway_omega,
        coulomb_tanh_gain: float = CONFIG.motor.coulomb_tanh_gain,
        zoh_friction_slope: float = CONFIG.motor.zoh_friction_slope,
        i_no_load: float = CONFIG.motor.i_no_load,
        max_torque: float = CONFIG.motor.max_torque,
        max_pwm: float = CONFIG.motor.max_pwm,
    ):
        if min(v_battery, r_armature, gear_ratio, kt_motor, ke_motor) <= 0:
            raise ValueError("Motor parameters must be positive")
        if driver_resistance < 0 or not 0 < efficiency <= 1:
            raise ValueError("Invalid driver resistance or efficiency")
        if max_current is not None and max_current <= 0:
            raise ValueError("Current limit must be positive or None")

        self.driver_resistance = driver_resistance
        self.v_battery = v_battery
        self.r_armature = r_armature
        self.gear_ratio = gear_ratio
        self.kt_motor = kt_motor
        self.ke_motor = ke_motor
        self.efficiency = efficiency
        self.coulomb_friction = coulomb_friction
        self.viscous_friction = viscous_friction
        self.max_current = max_current
        self.deadband_volts = deadband_volts
        self.breakaway_omega = breakaway_omega
        self.coulomb_tanh_gain = coulomb_tanh_gain
        self.zoh_friction_slope = zoh_friction_slope
        self.i_no_load = i_no_load
        self.max_pwm = max_pwm

        # Tekerlek miline indirgenmiş sabitler
        self.kt_wheel = self.kt_motor * self.gear_ratio * self.efficiency  # N*m / A
        self.ke_wheel = self.ke_motor * self.gear_ratio                    # V / (rad/s)
        # Webots eyleyici tavanı (patinaj sınırı değildir; kaymayı temas fiziği çözer)
        self.max_torque = max_torque

    def pwm_to_voltage(
        self, pwm: float, max_pwm: float | None = None, v_battery_meas: float | None = None
    ) -> float:
        """ESP32 PWM değerini (-1023 ile +1023 arası) TB6612 ortalama motor gerilimine çevirir."""
        limit = self.max_pwm if max_pwm is None else max_pwm
        v_batt = self.v_battery if v_battery_meas is None or v_battery_meas <= 0 else v_battery_meas
        duty = clamp(pwm / limit, -1.0, 1.0)
        return duty * v_batt

    def voltage_to_pwm(
        self, voltage: float, max_pwm: float | None = None, v_battery_meas: float | None = None
    ) -> int:
        """Motor gerilimini (-V_bat ile +V_bat) ESP32 10-bit işaretli PWM tam sayısına çevirir."""
        limit = self.max_pwm if max_pwm is None else max_pwm
        v_batt = self.v_battery if v_battery_meas is None or v_battery_meas <= 0 else v_battery_meas
        duty = clamp(voltage / v_batt, -1.0, 1.0)
        return int(round(duty * limit))

    def compute_torque(self, voltage: float, wheel_omega: float) -> tuple[float, float]:
        """
        Uygulanan gerilim (V) ve tekerlek anlık dönüş hızından (rad/s)
        mil torkunu (N*m) ve armatür akımını (A) hesaplar.
        Dönüş: (net_torque_Nm, armature_current_A)
        """
        # 1. Gerilimi batarya sınırlarına kırp
        v_app = clamp(voltage, -self.v_battery, self.v_battery)

        # 2. Ters EMK (Back-EMF)
        v_emf = self.ke_wheel * wheel_omega

        # 3. Net Armatür Gerilimi ve Akımı
        r_total = self.r_armature + self.driver_resistance
        v_net = v_app - v_emf
        i_arm = v_net / r_total
        if self.max_current is not None:
            i_arm = clamp(i_arm, -self.max_current, self.max_current)

        # 4. Elektromanyetik Brüt Tork
        tau_gross = self.kt_wheel * i_arm

        # 5. Redüktör İç Sürtünmesi (Implicit ZOH Sönümleme Sınırlı Coulomb + Viskoz)
        tau_fric_raw = (
            self.coulomb_friction * math.tanh(self.coulomb_tanh_gain * wheel_omega)
            + self.viscous_friction * wheel_omega
        )
        zoh_cap = self.zoh_friction_slope * abs(wheel_omega)
        if abs(wheel_omega) > 1e-9:
            tau_fric = tau_fric_raw * (zoh_cap / (zoh_cap + abs(tau_fric_raw)))
        else:
            tau_fric = 0.0

        # 6. Net Çıkış Torku ve Pürüzsüz Stribeck/Karnopp Kalkış Ölü Bölgesi
        tau_breakaway = self.kt_wheel * self.deadband_volts / r_total
        if abs(v_app) < self.deadband_volts:
            ratio = abs(v_app) / self.deadband_volts
            tau_static = tau_gross * (ratio ** 4) * 0.35
        else:
            tau_static = math.copysign(max(0.0, abs(tau_gross) - 0.65 * tau_breakaway), tau_gross)

        tau_dynamic = tau_gross - tau_fric
        if abs(wheel_omega) < self.breakaway_omega:
            blend = abs(wheel_omega) / self.breakaway_omega
            tau_net = (1.0 - blend) * tau_static + blend * tau_dynamic
        else:
            tau_net = tau_dynamic

        return tau_net, i_arm

    def estimate_battery_current(
        self,
        v_left: float,
        i_left: float,
        v_right: float,
        i_right: float,
        v_batt: float | None = None,
        i_logic_5v: float = 0.24,
        reg_efficiency: float = 0.82,
        driver_efficiency: float = 0.82,
    ) -> float:
        """
        12V batarya barasından çekilen gerçekçi toplam akımı (A) kestirir.
        Lojik kat (ESP32+Wi-Fi/ESP-NOW+sensörler @ XL4016 %82 verim), TB6612FNG
        anahtarlama/iletim kayıpları ve aktif motordaki boşta uyarma/çekirdek
        akımını (`i_no_load`) birlikte hesaplar.
        """
        vb = self.v_battery if v_batt is None or v_batt <= 0 else v_batt
        # 5V lojik hattı (ESP32 + MPU-6050 + TSOP2238 + Enkoderler) + XL4016 kaybı
        i_logic_bus = (5.0 * i_logic_5v / max(0.1, reg_efficiency)) / vb
        # TB6612 + PWM sürücü güç katı + aktif motor uyarma/demir/fırça kayıpları
        p_mot = (abs(v_left * i_left) + abs(v_right * i_right)) / max(0.1, driver_efficiency)
        active_left = abs(v_left) / vb
        active_right = abs(v_right) / vb
        i_mot_bus = p_mot / vb + self.i_no_load * (0.4 + active_left + active_right)
        return i_logic_bus + i_mot_bus
