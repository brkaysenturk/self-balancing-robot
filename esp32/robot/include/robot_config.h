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
#define IMU_GYRO_SIGN           -1.0f       // MPU-6050 Y-ekseni etrafinda ters montaj (gx ters)
#define IMU_Z_SIGN              -1.0f       // MPU-6050 ters (cip asagi) monteli ise -1.0f yapin
#define MOTOR_L_DIR             -1          // Sol motor ileri yonu ters ise -1 yapin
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
// Birlesik Gercekci Donanim Profili (Webots Optuna 1100 g / 2.5 cm: PID #164 + LQI #111).
// ESP32 varsayilan olarak PID (CTRL_PID) modunda kalkar; [M] ile canli LQI'ye gecilir.
// Ic ve Dis Dongu Kaskad PID (100 Hz - Webots Optuna 1100 g / 2.5 cm Trial #164)
#define KP_VOLT                 25.4201f    // Donanim aci kazanci (V/rad) ~0.44 V/derece
#define KD_VOLT                 0.9766f     // Donanim acisal hiz sonumleme kazanci (V/(rad/s))
#define KP_POS                  0.4300f     // Durusta konumdan hedef egim kazanci (rad/m)
#define KV_VEL                  0.9957f     // Durusta hiz sonumleme kazanci (rad/(m/s))
#define KP_VEL_DRIVE            0.9954f     // Surus esnasinda hiz hatasi egim kazanci (rad/(m/s))
#define KI_VEL_TRIM             0.0725f     // IMU montaj ofseti / hiz hatasi trim integrali (rad/m)

// 5-Durumlu Ayrik Zamanli LQI (Webots Optuna 1100 g / 2.5 cm Trial #111, [M])
#define LQI_K_X                 12.4370f    // Donanim LQI konum geri beslemesi (V/m)
#define LQI_K_V                 31.0978f    // Donanim LQI dogrusal hiz geri beslemesi (V/(m/s))
#define LQI_K_THETA             26.3069f    // Donanim LQI govde egim acisi geri beslemesi (V/rad)
#define LQI_K_THETA_DOT         0.9549f     // Donanim LQI govde acisal hiz sonumlemesi (V/(rad/s))
#define LQI_K_I                 5.8755f     // Donanim LQI 5. durum konum/ofset integrali (V/(m*s))

// Paylasilan Acisal-Momentum Bozucu Gozlemleyicisi (DOB Optuna Trial #115, Varsayilan Kapali)
#define ENABLE_DOB_DEFAULT      false       // Varsayilan olarak kapali ([O] tusuyla canli acilir)
#define DOB_OMEGA               0.3871f     // Momentum gozlemleyici bant genisligi (rad/s)
#define DOB_Q_OMEGA             2.5796f     // 1. derece Q-filtre kesim frekansi (rad/s)
#define DOB_MAX_SLEW_RAD_S      0.0075f     // Bozucu kestirimi azami degisim hizi (rad/s)
#define DOB_MAX_ANGLE_RAD       0.0294f     // Bozucu esdeger aci kestirim tavani (~1.68 derece)
#define DOB_C_V                 0.1961f     // Temas noktasi momentumu cizgisel hiz katsayisi (s^2/m)
#define DOB_C_W                 0.0225f     // Temas noktasi momentumu acisal hiz katsayisi (s^2)

// Sinirlayicilar ve Anti-Windup Esikleri
#define MAX_PITCH_TARGET_RAD    0.0400f     // Dis dongu dinamik hedef egim acisi siniri (~2.29 derece)
#define MAX_PITCH_TRIM_RAD      0.0350f     // Trim integrali azami ofset telafisi (~2.00 derece)
#define MAX_TOTAL_PITCH_TARGET_RAD 0.0600f  // Dinamik + trim toplam hedef egim guvenlik tavani
#define HOLD_CMD_THRESHOLD_MPS  0.0100f     // Konum kilitleme komut hiz esigi (m/s)
#define HOLD_VEL_THRESHOLD_MPS  0.0200f     // Konum kilitleme gercek hiz esigi (m/s)
#define HOLD_MAX_POS_ERR_M      0.1500f     // Buyuk itme sonrasi yumusak cipa yeniden hizalama siniri (m)
#define HOLD_REANCHOR_VEL_MPS   0.1200f     // Yumusak cipa yeniden hizalama hiz esigi (m/s)
#define ODOMETRY_VEL_ALPHA      0.1000f     // Tekerlek hiz kestirimi EMA filtre katsayisi
#define TURN_OMEGA_ALPHA        0.3000f     // Diferansiyel donus hizi EMA filtre katsayisi
#define STICTION_TANH_GAIN      1.5000f     // Hiz-kapili kalkis surtunme telafisi tanh egimi
#define BREAKAWAY_OMEGA_RADPS   0.1500f     // Statik surtunme gecis tekerlek hiz esigi (rad/s)
#define BACK_EMF_FF_RATIO       0.8500f     // Tekerlek basina ters EMK ileri besleme orani (%85)

// Enkoder Geri Beslemeli Diferansiyel PI Donus ve Duz Gidis Yonelim Kontrolu (Webots Optuna 1100 g / 2.5 cm Trial #38)
#define KP_TURN                 1.4081f     // Donus hiz hatasi kazanci (V/(rad/s))
#define KI_TURN                 11.0468f    // Donus integral kazanci (V/rad)
#define KP_YAW_HOLD             4.9710f     // Duz gidiste diferansiyel yonelim tutma kazanci (V/rad)
#define YAW_HOLD_MAX_ERR_RAD    0.5000f     // Duz gidis yonelim cipasi azami sapma siniri (rad)
#define MAX_TURN_VOLTS          3.0000f     // Donus icin ayrilan tavan gerilim (V)
#define TURN_INTEGRAL_LIMIT     2.6000f     // Donus anti-windup tavan gerilimi (V)
#define TURN_FRICTION_TANH_GAIN 5.0335f     // Donus Coulomb surtunme tanh katsayisi
#define TURN_DAMPING_KE_RATIO   0.1812f     // Donus viskoz/EMK sonumleme orani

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
// Masaustu donanim olcumu (docs/hardware_measurements.md):
// KE_WHEEL = 0.3406 V/(rad/s) -> KE_MOTOR = 0.01135, DEADBAND = 53.5 PWM (0.628 V)
#define KT_MOTOR                0.01135f    // Olculen motor tork/EMK eslenigi (N*m/A)
#define KE_MOTOR                0.01135f    // Olculen motor ters EMK sabiti (V/(rad/s))
#define DEADBAND_VOLTS          0.628f      // Olculen motor kalkis olu bolgesi (V)
#define GEAR_EFFICIENCY         0.85f       // Reduktor mekanik verimi (%85)
#define KT_WHEEL                (KT_MOTOR * GEAR_RATIO * GEAR_EFFICIENCY) // 0.2894 N*m/A
#define KE_WHEEL                (KE_MOTOR * GEAR_RATIO)                   // 0.3405 V/(rad/s)
#define COULOMB_FRICTION_NM     0.035f      // Mil statik surtunme torku (N*m)
#define VISCOUS_FRICTION_NMS    0.0015f     // Mil viskoz surtunme katsayisi (N*m*s/rad)
#define MAX_PWM_VALUE           1023        // 10-bit tam olcek PWM degeri
#define IMU_MAX_CONSECUTIVE_FAILS 5         // Ardisik I2C IMU okuma hatasinda E-Stop esigi

// Batarya gerilim bolucu ADC okuma ayari:
// PIN_TSOP_LEFT GPIO 18'e tasindigi icin GPIO 32 (ADC1_CH4) batarya olcumune ayrilmistir.
// Gerilim bolucu orani: (R1 + R2) / R2. Varsayilan 47 kOhm / 10 kOhm -> 5.7f
// (Alternatifler: 33k/10k -> 4.3f, 100k/22k -> 5.545f, 30k/10k -> 4.0f)
#define ENABLE_VBAT_ADC         1
#define PIN_VBAT_ADC            32
#define VBAT_DIVIDER_RATIO      5.68f       // Multimetre kalibrasyonu: 11.85 V gercek / 11.99 V okuma * 5.75 = 5.68
#define VBAT_EMPTY_VOLTS        9.9f        // 3S Li-ion %0 gerilim esigi (V)
#define VBAT_FULL_VOLTS         12.1f       // 3S Li-ion %100 gerilim esigi (V)

// ================================================================================
// 4. MPU-6050 2-DURUMLU KALMAN SENSOR FUZYONU VE FILTRE PARAMETRELERI
// ================================================================================
// Joint PID+LQI Webots Optuna Trial #97 (5 ms DLPF + titreşim süzgeci)
#define RATE_EMA_ALPHA          0.9837f     // Jiroskop acisal hiz EMA alcak geciren filtre katsayisi
#define MIN_ACCEL_Z_G           0.0100f     // atan2 tekillik emniyet esigi
#define KF_Q_ANGLE              5.4957e-7f  // Kalman aci surec gurultusu kovaryansi (rad^2 / 10ms)
#define KF_Q_BIAS               2.7912e-8f  // Kalman gyro bias surec gurultusu ((rad/s)^2 / 10ms)
#define KF_R_ACCEL              0.001508f   // Kalman ivmeolcer olcum varyansi (rad^2)
#define IMU_HEIGHT_M            0.0830f     // MPU-6050 mil ekseninden yuksekligi (teget ivme kolu, m)
#define PITCH_TRIM_STATIC_DEG   0.0f        // Gercek donanim statik denge acisi ofseti (derece)
#define PITCH_TRIM_STEP_DEG     0.2f        // Seri '+' / '-' canli kalibrasyon adimi (derece)
#define PITCH_TRIM_STATIC_LIMIT_DEG 10.0f   // Statik kalibrasyon guvenlik siniri (+/- derece)
#define GYRO_CALIBRATION_SAMPLES 300        // Baslangic jiroskop ofset kalibrasyon ornek sayisi
#define GYRO_CAL_SAMPLE_DELAY_MS 3U         // Her pencere ornegi arasi bekleme (~0.9 s / pencere)
#define GYRO_CAL_MAX_WAIT_MS    8000U       // Hareketsizlik bekleme ust zaman asimi (ms)
#define GYRO_CAL_MAX_SPREAD_DPS 4.0f        // Pencere ici maks tepe-tepe dalgalanma (deg/s)
#define GYRO_CAL_MAX_BIAS_DPS   25.0f       // Kabul edilen azami sabit gyro ofseti (+/- deg/s)
#define I2C_TIMEOUT_MS          5           // 400 kHz I2C kilitlenme zaman asimi (ms)

// ================================================================================
// 5. MODUL C: OTONOM 38 KHZ IR YANASMA (HOMING - Optuna Trial #19) PARAMETRELERI
// ================================================================================
#define HOMING_CRUISE_SPEED_MPS 0.1029f     // Koridor disi yaklasma hizi (m/s)
#define HOMING_CREEP_SPEED_MPS  0.0700f     // Merkez koridor (<30 cm) hassas yanasma hizi (m/s)
#define HOMING_FINAL_CREEP_MPS  0.013f      // Son 5.5 cm bolme golgesi sirasinda hold esigi ustu son surunme (m/s)
#define HOMING_CREEP_BLIND_MS   3500U       // Son 5.5 cm yakin alan kor nokta duz surunme koruma penceresi (ms)
#define HOMING_SEARCH_TURN_RATE 1.10f       // IR isigi gorulmediginde tarama donus hizi (rad/s)
#define HOMING_KP_IR_TURN       7.0622f     // Hizalama / merkez koridor diferansiyel IR donus kazanci (rad/s)
#define HOMING_KP_BEARING_TURN  4.1886f     // Koridor disi merkeze yonlendirme donus kazanci (rad/s / rad)
#define HOMING_MAX_TURN_RATE    1.5643f     // Yanasma sirasinda azami donus siniri (rad/s)
#define HOMING_DOCK_ALIGN_TOL_RAD 0.0539f   // Hizalanma tamamlanma aci toleransi (~3.09 derece)
#define HOMING_HW_SPEED_SCALE    0.58f      // Gercek donanim yaklasma/surunme hiz olcegi (~6.0 / 4.7 cm/s)
#define HOMING_HW_TURN_SCALE     0.55f      // Gercek donanim donus hizi siniri olcegi (~0.86 rad/s = 49 deg/s)
#define HOMING_HW_BIAS_SCALE     0.65f      // Gercek ikili TSOP S-egrisi iceri kirilma yumusatma (0.42 / 0.27)
#define HOMING_DOCK_TIMEOUT_MS  20000       // Otonom yanasma azami guvenlik zaman asimi (ms)
#define HOMING_AUTO_ENABLE      1           // 1: 30 cm / 90 deg bolgesinde IR gorunce eldivensiz otomatik homing
#define HOMING_AUTO_DETECT_MS   400U        // Otomatik homing icin kesintisiz IR darbe onay suresi (ms)
#define HOMING_AUTO_COOLDOWN_MS 3000U       // Manuel surus/iptal sonrasi otomatik homing bekleme suresi (ms)
#define IR_BURST_MIN_US         250U        // Tekil kisa IR darbe alt suresi (us) - nominal 600 us
#define IR_BURST_MAX_US         1050U       // Tekil kisa IR darbe ust suresi (us) - VS1838B/TSOP uyumlu
#define IR_PAIR_LEFT_MIN_US     850U        // Sol LED cift-darbe baslangic araligi alt siniri (us) - nominal 1200 us
#define IR_PAIR_LEFT_MAX_US     1650U       // Sol LED cift-darbe baslangic araligi ust siniri (us)
#define IR_PAIR_RIGHT_MIN_US    1950U       // Sag LED cift-darbe baslangic araligi alt siniri (us) - nominal 2400 us
#define IR_PAIR_RIGHT_MAX_US    2950U       // Sag LED cift-darbe baslangic araligi ust siniri (us)
#define IR_SEEN_TIMEOUT_MS      90U         // TSOP cift-darbe gorunurluk zaman asimi penceresi (ms)

// ================================================================================
// 6. DONANIM VE PIN TANIMLARI (ESP32 DevKit V1 - Doğrudan Pin Bağlantısı)
// ================================================================================
// I2C Veri Yolu (MPU-6050 - Katman 3 Geometrik Merkez X=0, Y=0)
#define PIN_I2C_SDA             21
#define PIN_I2C_SCL             22
#define I2C_CLOCK_SPEED_HZ      400000      // 400 kHz Fast-Mode I2C

// TB6612FNG Motor Surucu (Katman 1 Taban - 3 cm Kisa Hatlar)
// Donanim Notu: GPIO 14 boot sirasinda kisa PWM darbesi uretebildiginden,
// TB6612 STBY (GPIO 25) hattina fiziksel 10 kOhm harici pull-down direnci baglayin.
#define PIN_TB6612_STBY         25          // Surucu Standby (HIGH = Aktif, LOW = Torku Kes)
#define PIN_MOTOR_L_PWM         4           // Sol Motor LEDC PWM (Kanal 0)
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
#define PIN_TSOP_LEFT           18          // Sol TSOP2238 IR Alicisi (Robotun arkasindan bakinca sol, Aktif LOW, kesme tabanli)
#define PIN_TSOP_RIGHT          33          // Sag TSOP2238 IR Alicisi (Robotun arkasindan bakinca sag, Aktif LOW, kesme tabanli)
#define PIN_TCRT5000            13          // On Alt TCRT5000 Yakinlik Sensoru (2.5 cm Esik, Dijital DO Aktif LOW)
#define PIN_STATUS_LED          2           // Katman 4 Durum / Sarj LED'i (Dahili LED uyumlu)
// Donanimsal Sarj Temas Pedi Algilama (Schottky diyot oncesi 47k/10k gerilim bolucu -> GPIO 19)
// Devreyi baglayinca ENABLE_CHG_DETECT_PIN degerini 1 yapin (0 iken gecici olarak MODE_DOCKED kullanilir).
#define ENABLE_CHG_DETECT_PIN   0
#define PIN_CHG_DETECT          19          // Bos GPIO, INPUT_PULLDOWN (12.6 V -> 47k/10k -> ~2.2 V = HIGH)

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

// ================================================================================
// 8. WI-FI SOFTAP KONTROL PANELI, CANLI TUNING VE TELEMETRI KAYIT AYARLARI
// ================================================================================
#define REQUIRE_MANUAL_ARM      1           // 1: Acilista motorlar kapali (BASLAT tusunu bekler)
#define WIFI_AP_SSID            "DengeRobot_AP"
#define WIFI_AP_PASS            ""          // Acik ag (sifresiz; iOS/Windows WPA2 el sikisma sorununu onler)
#define WIFI_AP_CHANNEL         1
#define WIFI_MDNS_HOST          "denge"     // Yerel agda http://denge.local adresi
#define WEB_SERVER_PORT         80
#define WS_SERVER_PORT          81
#define WS_TELEMETRY_PUSH_MS    200U        // WebSocket istemcilerine 5 Hz proaktif telemetri itme periyodu (ms)
#define CMD_TIMEOUT_MS          500U        // Surus komutu gelmezse guvenli durma suresi (ms)
#define WEB_TASK_CORE           0
#define WEB_TASK_PRIORITY       1
#define TELEMETRY_LOG_CAPACITY  1500        // 50 Hz'de 30 saniyelik RAM halka tamponu (~96 KB)
#define TELEMETRY_LOG_DIVIDER   2           // 100 Hz / 2 = 50 Hz telemetri kayit hizi

// Manyetik Dock Stabilizasyon ve Motor Kapatma (Sartname Sayfa 4: Stabil -> Motorlar Durur)
#define DOCK_MOTOR_CUTOFF_ENABLED  1           // 1: Miknatis kilitlenip stabil olunca motorlari kapat
#define DOCK_SETTLE_TIME_MS        1000U       // TCRT5000 + stabil durus onay suresi (ms)
#define DOCK_SETTLE_VEL_MPS        0.025f      // Stabil sayilacak azami tekerlek hizi (m/s)
#define DOCK_SETTLE_RATE_RADPS     0.15f       // Stabil sayilacak azami govde acisal hizi (~8.6 deg/s)
#define DOCK_SETTLE_MAX_PITCH_DEG  14.0f       // Miknatis kilitli dik/hafif yasli egim ust siniri (deg)
#define DOCK_UNDOCK_DEBOUNCE_MS    200U        // Istasyondan ayrilma TCRT5000 onay suresi (ms)

#endif // ROBOT_CONFIG_H
