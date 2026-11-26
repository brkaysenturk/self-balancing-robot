"""
================================================================================
MODUL: DENGE ROBOTU MERKEZI KONFIGURASYONU (SSOT - CONFIG)
================================================================================
Tum alt sistemlerin (Mekanik Geometri, Kaskad PID & PI Donus Kontrolcusu,
JGB37 DC Motor & TB6612 Surucu Fizigi, MPU-6050 2-Durumlu Kalman Sensor Fuzyonu
ve Yuk Emniyeti) ortak fiziksel ve algoritmik parametrelerini tek bir kaynakta
(Single Source of Truth) toplayan saf yaprak moduldur.
================================================================================
"""

from dataclasses import dataclass


@dataclass(frozen=True)
class MechanicsConfig:
    """Robot fiziksel geometrisi, surus hedefleri, yuk kutusu ve emniyet sinirlari."""

    wheel_radius: float = 0.0425       # 85 mm tekerlek capi / 2 = 0.0425 m
    track_width: float = 0.190         # 150 mm sasi + 35 mm tekerlek + iki yanda 2.5 mm aciklik
    fall_limit_deg: float = 36.0       # Devrilme emniyet kesici siniri (derece)
    drive_speed: float = 0.20          # m/s guvenli nominal surus hizi (Modul B)
    turn_speed: float = 1.20           # rad/s diferansiyel tekerlek hiz farki (~31 derece/saniye)
    payload_max_dx_m: float = 0.040    # Katman 4 kaset yuvasinda X ekseni azami sapma (m)
    payload_max_dy_m: float = 0.020    # Katman 4 kaset yuvasinda Y ekseni azami sapma (m)
    payload_min_dz_m: float = 0.100    # Katman 4 kaset yuvasinda Z ekseni alt yukseklik siniri (m)
    payload_max_dz_m: float = 0.190    # Katman 4 kaset yuvasinda Z ekseni ust yukseklik siniri (m)


@dataclass(frozen=True)
class ControlConfig:
    """Kaskad PID denge, konum tutma, IMU ofset trimi ve diferansiyel PI donus sabitleri."""

    # Ic ve Dis Dongu Kaskad PID Kazanclari (Optuna TPE Trial #100 - Seed 73 Dogrulamali)
    kp_volt: float = 93.1481           # Aci kazanci (V/rad) ~1.63 V/derece
    kd_volt: float = 2.8327            # Egim acisal hizi sonumleme gerilimi (V/(rad/s))
    kv_vel: float = 0.6256             # Hizdan hedef egim sonumlemesi (rad/(m/s))
    kp_pos: float = 0.4863             # Konumdan hedef egim (rad/m)
    kp_vel_drive: float = 0.5142       # Surus ani hiz hatasi hedef acisi kazanci

    # 5-Durumlu Ayrik Zamanli LQI (Optuna Trial #71: q=(1785.06,191.65,40264.73,0.25,158.97), R=0.0635)
    lqi_k_x: float = 30.6264           # Konum geri beslemesi (V/m)
    lqi_k_v: float = 38.8549           # Dogrusal hiz geri beslemesi (V/(m/s))
    lqi_k_theta: float = 109.4850      # Govde egim acisi geri beslemesi (V/rad)
    lqi_k_theta_dot: float = 4.2746    # Govde acisal hiz sonumlemesi (V/(rad/s))
    lqi_k_i: float = 6.4302            # 5. durum konum/ofset integrali (V/(m*s))

    # Dis Dongu Histerezis, Trim Integrali ve Doyum Sinirlari
    ki_vel_trim: float = 0.0183        # IMU ofset / surus hiz hatasi trim integrali (rad/m)
    max_pitch_trim: float = 0.035      # Trim integrali azami ofset telafisi (~2.00 derece)
    max_total_pitch_target: float = 0.060  # Dinamik + trim toplam hedef egim guvenlik tavani
    max_pitch_target: float = 0.025    # Dinamik hedef egim acisi siniri (~1.43 derece)
    hold_cmd_threshold: float = 0.01   # Durus moduna gecis komut hiz esigi (m/s)
    hold_vel_threshold: float = 0.02   # Durus moduna gecis gercek hiz esigi (m/s)
    hold_max_pos_err: float = 0.15     # Buyuk durtme sonrasi cipa yumusak sinir mesafesi (m)
    hold_reanchor_vel: float = 0.12    # Yumusak cipa yeniden hizalama hiz esigi (m/s)
    odometry_vel_alpha: float = 0.10   # Tekerlek odometri hizi EMA filtre katsayisi
    stiction_tanh_gain: float = 1.5    # Hiz-kapili surtunme telafisi tanh egimi
    back_emf_ff_ratio: float = 0.85    # Tekerlek basina ters EMK ileri besleme orani (%85)

    # Enkoder Geri Beslemeli Diferansiyel PI Donus ve Duz Gidis Yonelim Kontrolu
    kp_turn: float = 0.70              # Diferansiyel tekerlek hiz hatasi kazanci (V/(rad/s))
    ki_turn: float = 4.00              # Donus integrali kazanci (V/rad)
    kp_yaw_hold: float = 1.50          # Duz gidiste diferansiyel yonelim tutma kazanci (V/rad)
    yaw_hold_max_err: float = 0.50     # Duz gidis yonelim cipasi azami sapma siniri (rad)
    max_turn_volts: float = 3.00       # Donus icin ayrilan azami diferansiyel gerilim (V)
    turn_integral_limit: float = 2.60  # Donus anti-windup integral ust siniri (V)
    turn_friction_tanh_gain: float = 6.0  # Donus Coulomb surtunme ileri besleme tanh egimi
    turn_damping_ke_ratio: float = 0.15   # Donus viskoz/EMK sonumleme ileri besleme katsayisi

    # Webots / Komut Yumusatma Filtreleri
    cmd_vel_alpha: float = 0.04        # Hedef dogrusal hiz rampa EMA katsayisi
    cmd_turn_alpha: float = 0.10       # Hedef donus hizi rampa EMA katsayisi

    # Ortak Acisal-Momentum Bozucu Gozlemleyici (DOB - Optuna TPE Trial #39, Varsayilan Kapali)
    enable_dob: bool = False           # False=Kapali (varsayilan), True=DOB Aktif
    dob_omega: float = 0.2618          # Indirgenmis mertebeli DOB bant genisligi (rad/s)
    dob_q_omega: float = 5.7290        # 2. derece Q-filtre alcak geciren kesim frekansi (rad/s)
    dob_max_slew_rad_s: float = 0.0067 # Bozucu telafi acisi azami degisim hizi (rad/s)
    dob_max_angle_rad: float = 0.0365  # Bozucu egim ofset telafi ust siniri (~2.09 derece)
    dob_c_v: float = 0.1961            # Temas noktasi momentum katsayisi c_v (s^2/m)
    dob_c_w: float = 0.0225            # Temas noktasi momentum katsayisi c_w (s^2)


@dataclass(frozen=True)
class MotorConfig:
    """JGB37-520 12V DC reduktorlu motor ve TB6612FNG H-koprusu elektromekanik parametreleri."""

    v_battery: float = 12.0            # 3S 18650 Li-ion nominal batarya gerilimi (V)
    r_armature: float = 4.2            # JGB37 motor sargi (armatur) direnci (Ohm)
    driver_resistance: float = 0.5     # TB6612FNG MOSFET iletim ic direnci R_ds(on) (Ohm)
    gear_ratio: float = 30.0           # 30:1 metal duz disli reduktor orani
    kt_motor: float = 0.012            # Motor tork sabiti (N*m/A)
    ke_motor: float = 0.012            # Motor ters EMK sabiti (V/(rad/s))
    efficiency: float = 0.85           # Reduktor mekanik aktarim verimi (%85)
    coulomb_friction: float = 0.035    # Mil kuru (Coulomb) surtunme torku (N*m)
    viscous_friction: float = 0.0015   # Mil viskoz surtunme katsayisi (N*m/(rad/s))
    deadband_volts: float = 0.60       # Kalkis (breakaway) gerilim olu bolgesi (V)
    breakaway_omega: float = 0.15      # Statik olu bolge tekerlek acisal hiz esigi (rad/s)
    coulomb_tanh_gain: float = 6.0     # Reduktor Coulomb surtunmesi puruzsuz gecis tanh katsayisi
    zoh_friction_slope: float = 0.0055 # ZOH ayrık adim sönümleme siniri (J_wheel / dt altinda)
    i_no_load: float = 0.12            # Tek motor aktif uyarma / cekirdek bos akim tabani (A)
    max_torque: float = 3.0            # Webots eyleyici tork tavani (N*m)
    max_pwm: float = 1023.0            # ESP32 10-bit PWM tam olcek degeri (0 - 1023)


@dataclass(frozen=True)
class FusionConfig:
    """MPU-6050 2-durumlu Kalman filtresi ve sensor gurultu parametreleri."""

    rate_ema_alpha: float = 0.30       # Jiroskop acisal hiz EMA alcak geciren filtre katsayisi
    min_accel_z_g: float = 0.01        # atan2 tekillik koruma esigi (m/s^2)
    kf_q_angle: float = 5.0e-6         # Kalman aci surec gurultusu kovaryansi (rad^2 / 10ms)
    kf_q_bias: float = 2.0e-7          # Kalman gyro bias surec gurultusu ((rad/s)^2 / 10ms)
    kf_r_accel: float = 0.020          # Kalman ivmeolcer olcum varyansi (rad^2)
    imu_height_m: float = 0.083        # MPU-6050 mil ekseninden yuksekligi (m)
    gyro_noise_std: float = 0.002      # 100 Hz jiroskop beyaz gurultu standart sapmasi (rad/s)
    accel_noise_std: float = 0.012     # 100 Hz ivmeolcer beyaz gurultu standart sapmasi (m/s^2)


@dataclass(frozen=True)
class HardwarePlantConfig:
    """Gercek donanim faz gecikmeleri, disli boslugu, enkoder ve pil cokmesi modeli.

    Aktif SSOT Trial #100 (KP_VOLT = 93.1481) ve LQI Trial #71 (k_theta = 109.485)
    sifir gecikmeli Webots modelinde optimize edildiginden, 5 ms MPU-6050 DLPF+I2C gecikmesi
    altinda faz marji daralip kararsizliga girebilir. Bu nedenle varsayilan False tutularak
    mevcut regresyon paketi korunur; gercek donanima yonelik stres testi veya yeniden kazanc
    ayarlamasi icin `ROBOT_HARDWARE_FIDELITY=1` veya `--hardware-fidelity` ile etkinlestirilir.
    """

    enabled: bool = False
    imu_delay_s: float = 0.005         # MPU-6050 42 Hz DLPF (~4.8 ms) + I2C gecikmesi (s)
    actuator_tau_s: float = 0.003      # Armatur L/R + LEDC PWM + hesaplama gecikmesi (s)
    gearbox_backlash_deg: float = 1.5  # 30:1 JGB37-520 cikis mili boslugu (+/-0.75 deg)
    encoder_ppr: float = 1320.0        # 4x kuadratur Hall enkoder nicemlemesi (tick/tur)
    battery_internal_r: float = 0.20   # 3S 18650 + BMS + 3A sigorta ic direnci (Ohm)
    gyro_bias_init_rads: float = 0.0   # Baslangic jiroskop ofseti (rad/s)
    com_offset_x_m: float = 0.0        # Govde kutle merkezi sag/sol kaymasi (m)
    com_offset_y_m: float = 0.0        # Govde kutle merkezi one/arkaya kaymasi (m)
    com_offset_z_m: float = 0.0        # Govde kutle merkezi yukari/asagi kaymasi (m)
    motor_asymmetry: float = 0.0       # Sol/Sag motor tork asimetrisi (+0.05 -> Sol %105, Sag %95)


@dataclass(frozen=True)
class HomingConfig:
    """Modul C: 38 kHz IR verici feneri ve 2x TSOP2238 diferansiyel IR yanasma parametreleri."""

    receiver_spacing_m: float = 0.085          # Katman 3 on kenarda 2x TSOP2238 IR goz araligi (85 mm)
    receiver_forward_offset_m: float = 0.050  # Robot merkezinden on kenara IR goz mesafesi (50.0 mm)
    beacon_half_angle_deg: float = 45.0        # Sartname Modul C: 90 derece yaklasma konisi (yarim aci 45 derece)
    receiver_fov_half_deg: float = 60.0        # Optik simulasyon kesim yarim acisi; TSOP2238 veri sayfasi garantisi degil
    max_detection_range_m: float = 0.85        # Siperlikli 38 kHz IR verici efektif algilama menzili (m)
    dock_stop_distance_m: float = 0.065        # Frenleme baslangic mesafesi (tampon temas bolgesi Y~1.43m)
    dock_align_tolerance_rad: float = 0.060    # Hizalanma tamamlanma aci toleransi (~3.4 derece)
    cruise_speed_mps: float = 0.16             # Uzak mesafe (> 30 cm) IR yaklasma hizi (m/s)
    creep_speed_mps: float = 0.08              # Yakin mesafe (<= 30 cm yaklasma bolgesi) hassas yanasma hizi (m/s)
    slowdown_distance_m: float = 0.30          # Sartname 30 cm yaricapli hassas yaklasma bolgesi siniri (m)
    kp_ir_turn: float = 2.20                   # Diferansiyel IR sinyali donus kazanci (rad/s)
    kp_bearing_turn: float = 1.80              # Yonelim acisi (bearing) donus kazanci (rad/s / rad)
    max_homing_turn_rate: float = 1.15         # IR yanasma sirasinda azami donus komutu (rad/s)
    search_turn_rate: float = 1.10             # IR isigi gorulmediginde oldugu yerde tarama (scan) donus hizi (rad/s)


@dataclass(frozen=True)
class RobotConfig:
    """Tum alt sistem konfigurasyonlarini tek bir SSOT agacinda birlestiren kok sinif."""

    mechanics: MechanicsConfig = MechanicsConfig()
    control: ControlConfig = ControlConfig()
    motor: MotorConfig = MotorConfig()
    fusion: FusionConfig = FusionConfig()
    homing: HomingConfig = HomingConfig()
    hardware: HardwarePlantConfig = HardwarePlantConfig()

    @property
    def WHEEL_RADIUS(self) -> float:
        return self.mechanics.wheel_radius

    @property
    def TRACK_WIDTH(self) -> float:
        return self.mechanics.track_width

    @property
    def FALL_LIMIT_DEG(self) -> float:
        return self.mechanics.fall_limit_deg

    @property
    def DRIVE_SPEED(self) -> float:
        return self.mechanics.drive_speed

    @property
    def TURN_SPEED(self) -> float:
        return self.mechanics.turn_speed

    @property
    def GYRO_NOISE_STD(self) -> float:
        return self.fusion.gyro_noise_std

    @property
    def ACCEL_NOISE_STD(self) -> float:
        return self.fusion.accel_noise_std


CONFIG = RobotConfig()
