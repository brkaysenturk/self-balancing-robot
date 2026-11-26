#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

#include <stdbool.h>
#include <stdint.h>

/**
 * ================================================================================
 * IKI TEKERLEKLI ILAC TASIMA DENGE ROBOTU
 * MERKEZI KONFIGURASYON VE DONANIM HARITASI (SINGLE SOURCE OF TRUTH - SSOT)
 * ================================================================================
 * Bu modul; Python/Webots tarafindaki self_balancing_robot/config.py dosyasiyla
 * esdeger olup, tum fiziksel parametreleri, PID kazanclarini, zamanlama
 * periyotlarini ve ESP32 DevKit V1 (38-pin shield'siz doğrudan bağlantı) pin atamalarini tek bir
 * merkezde toplar.
 *
 * DONANIM EKSEN KURALI (NATURAL FORWARD-POSITIVE):
 *   +pitch : Govde one egilir        | +v / +omega : Tekerlek ileri doner
 *   +PWM   : Tekerlegi ileri surer   | +turn_cmd   : Saga donus (sol +, sag -)
 * Fiziksel montaj yonleri asagidaki *_DIR / *_SIGN makrolariyla kalibre edilir.
 * ================================================================================
 */

// ================================================================================
// 0. FIZIKSEL MONTAJ YON VE POLARITE KALIBRASYONU
// ================================================================================
#define IMU_PITCH_SIGN          1.0f        // MPU-6050 X-ekseni ters monte edildiyse -1.0f yapin
#define MOTOR_L_DIR             1           // Sol motor ileri yonu ters ise -1 yapin
#define MOTOR_R_DIR             1           // Sag motor ileri yonu ters ise -1 yapin
#define ENC_L_DIR               1           // Sol enkoder ileri donuste eksiliyorsa -1 yapin
#define ENC_R_DIR               -1          // Sag motor ayna simetrik montaj (-1 veya +1)

// ================================================================================
// 1. MEKANIK VE GEOMETRIK PARAMETRELER
// ================================================================================
#define WHEEL_RADIUS_M          0.0425f     // 85 mm tekerlek capi / 2 = 0.0425 m
#define TRACK_WIDTH_M           0.1900f     // 150 mm sasi + 35 mm tekerlek + 2x 2.5 mm aciklik (m)
#define FALL_LIMIT_DEG          36.0f       // E-Stop acil durum devrilme kesici esigi (derece)
#define DRIVE_SPEED_MPS         0.20f       // Guvenli nominal ileri/geri surus hizi (m/s)
#define TURN_SPEED_RADPS        1.20f       // Nominal diferansiyel donus hiz farki (~31 derece/saniye)

// ================================================================================
// 2. KASKAD PID, 5-DURUMLU LQI VE PAYLASILAN DOB KONTROLCU KAZANCLARI
// ================================================================================
// Gercek donanim profili (1 = 5 ms IMU + 3 ms eyleyici + 1.5 deg disli boslugu
// altinda Optuna ile dogrulanmis PID Trial #057 ve LQI Trial #093 kazanclari;
// 0 = gecikmesiz Webots SSOT Optuna Trial #100 / #71 kazanclari).
// ESP32 varsayilan olarak PID (CTRL_PID) modunda kalkar; [M] ile canli LQI'ye gecilir.
#ifndef HARDWARE_BRINGUP_SAFE_GAINS
#define HARDWARE_BRINGUP_SAFE_GAINS 1
#endif

#if HARDWARE_BRINGUP_SAFE_GAINS
// Gercek Donanim Profili - Kaskad PID (Hardware-Fidelity Optuna Trial #057, 11/12)
#define KP_VOLT                 44.2759f    // Donanim aci kazanci (V/rad) ~0.77 V/derece
#define KD_VOLT                 0.6984f     // Donanim acisal hiz sonumleme kazanci (V/(rad/s))
#define KP_POS                  0.1923f     // Durusta konumdan hedef egim kazanci (rad/m)
#define KV_VEL                  0.3127f     // Durusta hiz sonumleme kazanci (rad/(m/s))
#define KP_VEL_DRIVE            0.3279f     // Surus esnasinda hiz hatasi egim kazanci (rad/(m/s))
#define KI_VEL_TRIM             0.0111f     // IMU montaj ofseti / hiz hatasi trim integrali (rad/m)

// Gercek Donanim Profili - Dogrudan 5-Kazancli LQI (Hardware-Fidelity Optuna Trial #093, [M])
#define LQI_K_X                 10.6731f    // Donanim LQI konum geri beslemesi (V/m)
#define LQI_K_V                 14.9215f    // Donanim LQI dogrusal hiz geri beslemesi (V/(m/s))
#define LQI_K_THETA             32.7365f    // Donanim LQI govde egim acisi geri beslemesi (V/rad)
#define LQI_K_THETA_DOT         1.0147f     // Donanim LQI govde acisal hiz sonumlemesi (V/(rad/s))
#define LQI_K_I                 0.7177f     // Donanim LQI 5. durum konum/ofset integrali (V/(m*s))
#else
// Ic Dongu: Govde Acisi PD Gerilim Kontrolu (100 Hz - Optuna TPE Trial #100)
#define KP_VOLT                 93.1481f    // Aci kazanci (V/rad) ~1.63 V/derece
#define KD_VOLT                 2.8327f     // Acisal hiz sonumleme kazanci (V/(rad/s))

// Dis Dongu: Hiz ve Konum Kaskad Egim Hedefi Uretici (100 Hz - Optuna TPE Trial #100)
#define KP_POS                  0.4863f     // Durusta konumdan hedef egim kazanci (rad/m)
#define KV_VEL                  0.6256f     // Durusta hiz sonumleme kazanci (rad/(m/s))
#define KP_VEL_DRIVE            0.5142f     // Surus esnasinda hiz hatasi egim kazanci (rad/(m/s))
#define KI_VEL_TRIM             0.0183f     // IMU montaj ofseti / hiz hatasi trim integrali (rad/m)

// 5-Durumlu Ayrik Zamanli LQI (Optuna Trial #71: q=(1785.06,191.65,40264.73,0.25,158.97), R=0.0635)
#define LQI_K_X                 30.6264f    // Konum geri beslemesi (V/m)
#define LQI_K_V                 38.8549f    // Dogrusal hiz geri beslemesi (V/(m/s))
#define LQI_K_THETA             109.4850f   // Govde egim acisi geri beslemesi (V/rad)
#define LQI_K_THETA_DOT         4.2746f     // Govde acisal hiz sonumlemesi (V/(rad/s))
#define LQI_K_I                 6.4302f     // 5. durum konum/ofset integrali (V/(m*s))
#endif

// Paylasilan Acisal-Momentum Bozucu Gozlemleyicisi (DOB Trial #39, Varsayilan Kapali)
#define ENABLE_DOB_DEFAULT      false       // Varsayilan olarak kapali ([O] tusuyla canli acilir)
#define DOB_OMEGA               0.2618f     // Momentum gozlemleyici bant genisligi (rad/s)
#define DOB_Q_OMEGA             5.7290f     // 1. derece Q-filtre kesim frekansi (rad/s)
#define DOB_MAX_SLEW_RAD_S      0.0067f     // Bozucu kestirimi azami degisim hizi (rad/s)
#define DOB_MAX_ANGLE_RAD       0.0365f     // Bozucu esdeger aci kestirim tavani (~2.09 derece)
#define DOB_C_V                 0.1961f     // Temas noktasi momentumu cizgisel hiz katsayisi (s^2/m)
#define DOB_C_W                 0.0225f     // Temas noktasi momentumu acisal hiz katsayisi (s^2)

// Sinirlayicilar ve Anti-Windup Esikleri
#define MAX_PITCH_TARGET_RAD    0.0250f     // Dis dongu dinamik hedef egim acisi siniri (~1.43 derece)
#define MAX_PITCH_TRIM_RAD      0.0350f     // Trim integrali azami ofset telafisi (~2.00 derece)
#define MAX_TOTAL_PITCH_TARGET_RAD 0.0600f  // Dinamik + trim toplam hedef egim guvenlik tavani
#define HOLD_CMD_THRESHOLD_MPS  0.0100f     // Konum kilitleme komut hiz esigi (m/s)
#define HOLD_VEL_THRESHOLD_MPS  0.0200f     // Konum kilitleme gercek hiz esigi (m/s)
#define HOLD_MAX_POS_ERR_M      0.1500f     // Buyuk itme sonrasi yumusak cipa yeniden hizalama siniri (m)
#define HOLD_REANCHOR_VEL_MPS   0.1200f     // Yumusak cipa yeniden hizalama hiz esigi (m/s)
#define ODOMETRY_VEL_ALPHA      0.1000f     // Tekerlek hiz kestirimi EMA filtre katsayisi
#define STICTION_TANH_GAIN      1.5000f     // Hiz-kapili kalkis surtunme telafisi tanh egimi
#define BREAKAWAY_OMEGA_RADPS   0.1500f     // Statik surtunme gecis tekerlek hiz esigi (rad/s)
#define BACK_EMF_FF_RATIO       0.8500f     // Tekerlek basina ters EMK ileri besleme orani (%85)

// Enkoder Geri Beslemeli Diferansiyel PI Donus ve Duz Gidis Yonelim Kontrolu (Denge Oncelikli)
#define KP_TURN                 0.7000f     // Donus hiz hatasi kazanci (V/(rad/s))
#define KI_TURN                 4.0000f     // Donus integral kazanci (V/rad)
#define KP_YAW_HOLD             1.5000f     // Duz gidiste diferansiyel yonelim tutma kazanci (V/rad)
#define YAW_HOLD_MAX_ERR_RAD    0.5000f     // Duz gidis yonelim cipasi azami sapma siniri (rad)
#define MAX_TURN_VOLTS          3.0000f     // Donus icin ayrilan tavan gerilim (V)
#define TURN_INTEGRAL_LIMIT     2.6000f     // Donus anti-windup tavan gerilimi (V)
#define TURN_FRICTION_TANH_GAIN 6.0000f     // Donus Coulomb surtunme tanh katsayisi
#define TURN_DAMPING_KE_RATIO   0.1500f     // Donus viskoz/EMK sonumleme orani

// Komut Rampasi ve Yumusatma
#define CMD_VEL_ALPHA           0.0400f     // Dogrusal hiz komut rampasi EMA katsayisi
#define CMD_TURN_ALPHA          0.1000f     // Donus hizi komut rampasi EMA katsayisi

// ================================================================================
// 3. JGB37 DC MOTOR VE TB6612FNG ELEKTROMEKANIK PARAMETRELERI
// ================================================================================
#define V_BATTERY_NOMINAL       12.0f       // 3S 18650 Li-ion nominal gerilim (V)
#define R_ARMATURE              4.20f       // JGB37 motor sargi direnci (Ohm)
#define DRIVER_RESISTANCE       0.50f       // TB6612FNG MOSFET iletim ic direnci (Ohm)
#define GEAR_RATIO              30.0f       // 30:1 metal reduktor orani
#define KT_MOTOR                0.012f      // Motor tork sabiti (N*m/A)
#define KE_MOTOR                0.012f      // Motor ters EMK sabiti (V/(rad/s))
#define GEAR_EFFICIENCY         0.85f       // Reduktor mekanik verimi (%85)
#define KT_WHEEL                (KT_MOTOR * GEAR_RATIO * GEAR_EFFICIENCY) // 0.306 N*m/A
#define KE_WHEEL                (KE_MOTOR * GEAR_RATIO)                   // 0.360 V/(rad/s)
#define COULOMB_FRICTION_NM     0.035f      // Mil statik surtunme torku (N*m)
#define VISCOUS_FRICTION_NMS    0.0015f     // Mil viskoz surtunme katsayisi (N*m*s/rad)
#define DEADBAND_VOLTS          0.60f       // Motor baslama gerilim olu bolgesi (V)
#define MAX_PWM_VALUE           1023        // 10-bit tam olcek PWM degeri
#define IMU_MAX_CONSECUTIVE_FAILS 5         // Ardisik I2C IMU okuma hatasinda E-Stop esigi

// Batarya gerilim bolucu ADC okuma ayari:
// Not: ADC1 pinleri (GPIO 32-39) su an enkoder ve TSOP2238 alicilarina atanidir;
// fiziksel gerilim olcumu icin bos bir ADC1 pini (or. GPIO 32/33 bosaltilarak) acilip
// ENABLE_VBAT_ADC 1 yapilabilir. Varsayilan 0 iken V_BATTERY_NOMINAL kullanilir.
#define ENABLE_VBAT_ADC         0
#define PIN_VBAT_ADC            32
#define VBAT_DIVIDER_RATIO      4.0f        // Ornek 30k / 10k gerilim bolucu orani

// ================================================================================
// 4. MPU-6050 2-DURUMLU KALMAN SENSOR FUZYONU VE FILTRE PARAMETRELERI
// ================================================================================
#if HARDWARE_BRINGUP_SAFE_GAINS
// Hardware-Fidelity Trial #057 (5 ms DLPF zaten donanimda; masaustunde motor viziltisi olursa 0.85f'ye cek)
#define RATE_EMA_ALPHA          0.9860f     // Jiroskop acisal hiz EMA alcak geciren filtre katsayisi
#else
#define RATE_EMA_ALPHA          0.3000f     // Jiroskop acisal hiz EMA alcak geciren filtre katsayisi
#endif
#define MIN_ACCEL_Z_G           0.0100f     // atan2 tekillik emniyet esigi
#define KF_Q_ANGLE              5.0e-6f     // Kalman aci surec gurultusu kovaryansi (rad^2 / 10ms)
#define KF_Q_BIAS               2.0e-7f     // Kalman gyro bias surec gurultusu ((rad/s)^2 / 10ms)
#define KF_R_ACCEL              0.0200f     // Kalman ivmeolcer olcum varyansi (rad^2)
#define IMU_HEIGHT_M            0.0830f     // MPU-6050 mil ekseninden yuksekligi (teget ivme kolu, m)
#define PITCH_TRIM_STATIC_DEG   0.0f        // Gercek donanim statik denge acisi ofseti (derece)
#define PITCH_TRIM_STEP_DEG     0.2f        // Seri '+' / '-' canli kalibrasyon adimi (derece)
#define PITCH_TRIM_STATIC_LIMIT_DEG 10.0f   // Statik kalibrasyon guvenlik siniri (+/- derece)
#define GYRO_CALIBRATION_SAMPLES 300        // Baslangic jiroskop ofset kalibrasyon ornek sayisi
#define I2C_TIMEOUT_MS          5           // 400 kHz I2C kilitlenme zaman asimi (ms)

// ================================================================================
// 5. MODUL C: OTONOM 38 KHZ IR YANASMA (HOMING) PARAMETRELERI
// ================================================================================
#define HOMING_CRUISE_SPEED_MPS 0.16f       // Uzak mesafe yaklasma hizi (m/s)
#define HOMING_CREEP_SPEED_MPS  0.08f       // Yakin mesafe (<30 cm) hassas yanasma hizi (m/s)
#define HOMING_FINAL_CREEP_MPS  0.013f      // Son 5.5 cm bolme golgesi sirasinda hold esigi ustu son surunme (m/s)
#define HOMING_CREEP_BLIND_MS   3500U       // Son 5.5 cm yakin alan kor nokta duz surunme koruma penceresi (ms)
#define HOMING_SEARCH_TURN_RATE 1.10f       // IR isigi gorulmediginde tarama donus hizi (rad/s)
#define HOMING_KP_IR_TURN       2.20f       // Diferansiyel IR sinyali donus kazanci (rad/s)
#define HOMING_KP_BEARING_TURN  1.80f       // Yonelim acisi (bearing) donus kazanci (rad/s / rad)
#define HOMING_MAX_TURN_RATE    1.15f       // Yanasma sirasinda azami donus siniri (rad/s)
#define HOMING_DOCK_TIMEOUT_MS  12000       // Otonom yanasma azami guvenlik zaman asimi (ms)
#define IR_LEFT_MIN_US          400U        // Sol LED kisa burst alt suresi (us) - nominal 600 us
#define IR_LEFT_MAX_US          900U        // Sol LED kisa burst ust suresi (us)
#define IR_RIGHT_MIN_US         1100U       // Sag LED uzun burst alt suresi (us) - nominal 1400 us
#define IR_RIGHT_MAX_US         1700U       // Sag LED uzun burst ust suresi (us)
#define IR_SEEN_TIMEOUT_MS      80U         // TSOP burst gorunurluk zaman asimi penceresi (ms)

// ================================================================================
// 6. DONANIM VE PIN TANIMLARI (ESP32 DevKit V1 - Doğrudan Pin Bağlantısı)
// ================================================================================
// I2C Veri Yolu (MPU-6050 - Katman 3 Geometrik Merkez X=0, Y=0)
#define PIN_I2C_SDA             21
#define PIN_I2C_SCL             22
#define I2C_CLOCK_SPEED_HZ      400000      // 400 kHz Fast-Mode I2C

// TB6612FNG Motor Surucu (Katman 1 Taban - 3 cm Kisa Hatlar)
// Donanim Notu: GPIO 14 boot sirasinda kisa PWM darbesi uretebildiginden,
// TB6612 STBY (GPIO 4) hattina fiziksel 10 kOhm harici pull-down direnci baglayin.
#define PIN_TB6612_STBY         4           // Surucu Standby (HIGH = Aktif, LOW = Torku Kes)
#define PIN_MOTOR_L_PWM         25          // Sol Motor LEDC PWM (Kanal 0)
#define PIN_MOTOR_L_IN1         26          // Sol Motor Yon Girisi 1
#define PIN_MOTOR_L_IN2         27          // Sol Motor Yon Girisi 2
#define PIN_MOTOR_R_PWM         14          // Sag Motor LEDC PWM (Kanal 1)
#define PIN_MOTOR_R_IN1         16          // Sag Motor Yon Girisi 1 (RX2 pini)
#define PIN_MOTOR_R_IN2         17          // Sag Motor Yon Girisi 2 (TX2 pini)
#define PWM_FREQUENCY_HZ        20000       // 20 kHz Isitilmez Ultrasonik PWM
#define PWM_TIMER_BITS          10          // 10-bit cozunurluk (0 - 1023)
#define PWM_CHANNEL_L           0
#define PWM_CHANNEL_R           1

// JGB37 Manyetik Enkoder Fazlari (4x Kuadratur - GPIO 34..39 Yalniz Giris Pinleri)
#define PIN_ENC_L_A             34          // Sol Enkoder Faz A
#define PIN_ENC_L_B             35          // Sol Enkoder Faz B
#define PIN_ENC_R_A             36          // Sag Enkoder Faz A (VP pini)
#define PIN_ENC_R_B             39          // Sag Enkoder Faz B (VN pini)
#define ENCODER_PPR_1X          330.0f      // Tek kanal yukselen kenar sayimi (11 * 30:1)
#define ENCODER_PPR             (ENCODER_PPR_1X * 4.0f) // 1320.0f (4x kuadratur A+B CHANGE)

// Algilayicilar ve Gostergeler
// Not: GPIO 13 ADC2 blogundadir ve Wi-Fi/ESP-NOW aktifken analog okuma yapamaz;
// bu nedenle TCRT5000 modulu trimpotu 2.5 cm esigine ayarlanmis dijital DO (Aktif LOW)
// cikisi olarak kullanilir. Ileride analog V_bat eklenirse bos ADC1 hatti tercih edilmelidir.
#define PIN_TSOP_LEFT           32          // Sol TSOP2238 IR Alicisi (Aktif LOW, kesme tabanli)
#define PIN_TSOP_RIGHT          33          // Sag TSOP2238 IR Alicisi (Aktif LOW, kesme tabanli)
#define PIN_TCRT5000            13          // On Alt TCRT5000 Yakinlik Sensoru (2.5 cm Esik, Dijital DO Aktif LOW)
#define PIN_STATUS_LED          2           // Katman 4 Durum / Sarj LED'i (Dahili LED uyumlu)

// ================================================================================
// 7. GERCEK ZAMANLI ZAMANLAMA VE FREERTOS AYARLARI
// ================================================================================
#define CONTROL_LOOP_HZ         100         // 100 Hz Kontrol Dongusu (dt = 10 ms)
#define CONTROL_PERIOD_MS       (1000 / CONTROL_LOOP_HZ)
#define CONTROL_DT_SEC          (1.0f / (float)CONTROL_LOOP_HZ)
#define CONTROL_TASK_CORE       1           // Core 1: Kati Deterministik Kontrol Task'i
#define CONTROL_TASK_PRIORITY   10          // Sistem Wi-Fi/Timer gorevlerinin altinda, Teleop ustunde

#define TELEOP_LOOP_HZ          20          // 20 Hz Telemetri & Iletisim Dongusu (dt = 50 ms)
#define TELEOP_PERIOD_MS        (1000 / TELEOP_LOOP_HZ)
#define TELEOP_TASK_CORE        0           // Core 0: Wi-Fi, ESP-NOW ve Seri Iletisim Task'i
#define TELEOP_TASK_PRIORITY    1

#define SERIAL_BAUD_RATE        115200      // USB Seri Port Hizlandirilmis Hizi

#endif // ROBOT_CONFIG_H
