#ifndef ROBOT_TYPES_H
#define ROBOT_TYPES_H

#include <stdint.h>
#include <stdbool.h>

/**
 * ================================================================================
 * SISTEM VERI YAPILARI VE DURUM MAKINELERI
 * ================================================================================
 */

// Robotun Calisma Modlari
typedef enum {
    MODE_DISARMED = 0,      // Motorlar kapali, guvenli bekleme
    MODE_BALANCING,         // Oldugu yerde dik denge ve konum kilitleme (Modul A)
    MODE_DRIVING,           // Eldiven veya klavye ile ileri/geri surus (Modul B)
    MODE_TURNING,           // Oldugu yerde saga/sola donus
    MODE_HOMING,            // Otonom 38 kHz IR istasyona yaklasma (Modul C)
    MODE_DOCKED,            // Istasyona kenetlendi, dik durus ve sarj devrede (Modul D)
    MODE_ESTOP              // Devrilme acil durdurma (Egim > 36 derece)
} RobotMode_t;

// Komut Kaynagi
typedef enum {
    CMD_SOURCE_NONE = 0,
    CMD_SOURCE_SERIAL,      // Bilgisayar USB Klavye (W/S/A/D/Space/H)
    CMD_SOURCE_ESPNOW,      // Giyilebilir Kontrol Eldiveni
    CMD_SOURCE_WIFI,        // Wi-Fi SoftAP Web Kontrol Paneli
    CMD_SOURCE_AUTONOMOUS   // Otonom Homing Kontrolcusu
} CommandSource_t;

// Canli ayarlanabilir PID kazanclari (saf C++ yapi)
typedef struct {
    float kp_volt;
    float kd_volt;
    float kp_pos;
    float kv_vel;
    float kp_vel_drive;
    float ki_vel_trim;
} PIDGains_t;

// Canli ayarlanabilir 5-durumlu LQI kazanclari (saf C++ yapi)
typedef struct {
    float k_x;
    float k_v;
    float k_theta;
    float k_theta_dot;
    float k_i;
} LQIGains_t;

// Eldiven veya Bilgisayardan Gelen Surus Komut Paketi
typedef struct {
    float desired_velocity;     // Hedef dogrusal cizgisel hiz (m/s)
    float desired_turn;         // Hedef acisal donus hizi (rad/s)
    CommandSource_t source;     // Komutun geldigi kaynak
    uint32_t last_cmd_time_ms;  // Zaman asimi emniyet damgasi
    bool estop_requested;       // Kullanici acil stop talebi
    bool homing_requested;      // Otonom yanasma tetikleyicisi
    bool reset_requested;       // Sifirlama talebi
} TeleopCommand_t;

// MPU-6050 ve Sensor Fuzyonu Ciktisi
typedef struct {
    float pitch_rad;            // Filtrelenmis govde egim acisi (radyan)
    float pitch_deg;            // Filtrelenmis govde egim acisi (derece)
    float pitch_rate_rads;      // EMA filtrelenmis acisal hiz (rad/s)
    float raw_gx_rads;          // Ham jiroskop X acisal hizi (rad/s)
    float raw_ay_mps2;          // Ham ivmeolcer Y ivmesi (m/s^2)
    float raw_az_mps2;          // Ham ivmeolcer Z ivmesi (m/s^2)
    bool imu_healthy;           // I2C haberlesme saglik bayragi
} IMUState_t;

// Tekerlek ve Odometri Durumu
typedef struct {
    int32_t enc_left_ticks;     // Sol enkoder toplam pulse (4x kuadratur)
    int32_t enc_right_ticks;    // Sag enkoder toplam pulse (4x kuadratur)
    float omega_left_rads;      // Sol tekerlek acisal hizi (rad/s)
    float omega_right_rads;     // Sag tekerlek acisal hizi (rad/s)
    float linear_velocity_mps;  // Robot govde cizgisel hizi (m/s)
    float filtered_vel_mps;     // EMA filtrelenmis cizgisel hiz (m/s)
    float linear_position_m;    // Kat edilen toplam mesafe (m)
    float turn_omega_rads;      // Diferansiyel donus hizi (rad/s)
    float yaw_diff_rad;         // Enkoder tabanli entegre yonelim acisi (rad)
} OdometryState_t;

// Aktif Denge Kontrolcusu Secimi
typedef enum {
    CTRL_PID = 0,           // Kaskad Gerilim PID Kontrolcusu (Varsayilan, Optuna Trial #154)
    CTRL_LQI = 1            // 5-Durumlu Ayrik Zamanli LQI Kontrolcusu (Optuna Trial #145)
} ControllerType_t;

// Denge Kontrolcusu Cikis Durumu (PID veya LQI + Opsiyonel DOB)
typedef struct {
    float pitch_target_rad;     // Dis dongu hedef yatma acisi / LQI esdegeri (rad)
    float pitch_trim_rad;       // Ogrenilmis trim / LQI integral ofseti (rad)
    float dob_est_rad;          // DOB bozucu egim kestirimi (rad, kapaliyken 0.0)
    float u_balance_volts;      // Ic dongu denge gerilimi (V)
    float u_turn_volts;         // Donus gerilimi (V)
    float v_left_volts;         // Sol motor nihai gerilimi (V)
    float v_right_volts;        // Sag motor nihai gerilimi (V)
    int16_t pwm_left;           // Sol motor 10-bit PWM (-1023 ... +1023)
    int16_t pwm_right;          // Sag motor 10-bit PWM (-1023 ... +1023)
    ControllerType_t controller_type; // Aktif denge kontrolcusu (CTRL_PID / CTRL_LQI)
    bool dob_enabled;           // Paylasilan DOB aktif mi?
    bool is_holding_position;   // Durus modunda konum kilitli mi?
} ControllerOutput_t;

#endif // ROBOT_TYPES_H
