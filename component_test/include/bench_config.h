#ifndef BENCH_CONFIG_H
#define BENCH_CONFIG_H

#include <Arduino.h>

// ================================================================================
// DONANIM PIN TANIMLARI (esp32/robot/include/robot_config.h ile birebir ayni)
// ================================================================================
static constexpr int PIN_I2C_SDA     = 21;
static constexpr int PIN_I2C_SCL     = 22;
static constexpr uint32_t I2C_HZ     = 400000;

static constexpr int PIN_TB6612_STBY = 4;
static constexpr int PIN_MOTOR_L_PWM = 25;
static constexpr int PIN_MOTOR_L_IN1 = 26;
static constexpr int PIN_MOTOR_L_IN2 = 27;
static constexpr int PIN_MOTOR_R_PWM = 14;
static constexpr int PIN_MOTOR_R_IN1 = 16;
static constexpr int PIN_MOTOR_R_IN2 = 17;

static constexpr int PWM_FREQ_HZ     = 20000;
static constexpr int PWM_RES_BITS    = 10;
static constexpr int MAX_TEST_PWM    = 1023;
static constexpr int MIN_TEST_PWM    = 20;
static constexpr int MAX_USER_PWM    = 880;
static constexpr int PWM_CH_L        = 0;
static constexpr int PWM_CH_R        = 1;

static constexpr int PIN_ENC_L_A     = 34;
static constexpr int PIN_ENC_L_B     = 35;
static constexpr int PIN_ENC_R_A     = 36;
static constexpr int PIN_ENC_R_B     = 39;

static constexpr int ENC_L_DIR       = 1;
static constexpr int ENC_R_DIR       = -1;

static constexpr int PIN_STATUS_LED  = 2;

// MPU-6050 Registerlar
static constexpr uint8_t MPU_REG_CONFIG       = 0x1A;
static constexpr uint8_t MPU_REG_GYRO_CONFIG  = 0x1B;
static constexpr uint8_t MPU_REG_ACCEL_CONFIG = 0x1C;
static constexpr uint8_t MPU_REG_ACCEL_XOUT_H = 0x3B;
static constexpr uint8_t MPU_REG_PWR_MGMT_1   = 0x6B;
static constexpr uint8_t MPU_REG_WHO_AM_I     = 0x75;

static constexpr float RAD_TO_DEG_F = 57.2957795f;
static constexpr float DEG_TO_RAD_F = 0.0174532925f;
static constexpr float PI_F         = 3.14159265f;
static constexpr float GRAVITY_MSS  = 9.80665f;
static constexpr float GEAR_RATIO_F = 30.0f;

static constexpr float BALANCE_DEADZONE_DEG  = 2.0f;
static constexpr float BALANCE_ESTOP_DEG     = 36.0f;
static constexpr uint32_t MOTOR_AUTO_STOP_MS = 4000; // 4 sn sonra emniyet durdurmasi

// ================================================================================
// DURUM TIPLERI VE PAYLASILAN BENCH DURUMU
// ================================================================================
enum TestMode {
    MODE_IDLE = 0,
    MODE_IMU_STREAM,
    MODE_ENCODER_STREAM,
    MODE_IMU_MOTOR_TEST
};

struct BenchMeasurements {
    bool has_static_imu = false;
    float pitch_mean_deg = 0.0f;
    float gyro_bias_x_dps = 0.0f;
    float gyro_noise_std_rads = 0.0f;
    float accel_noise_std_mps2 = 0.0f;
    float accel_norm_mps2 = 0.0f;

    bool has_vib_imu = false;
    float vib_gyro_std_rads = 0.0f;
    float vib_accel_std_mps2 = 0.0f;

    bool has_deadband = false;
    int deadband_pwm_lf = 0;
    int deadband_pwm_lr = 0;
    int deadband_pwm_rf = 0;
    int deadband_pwm_rr = 0;
    float deadband_volts_avg = 0.0f;

    bool has_speed_ke = false;
    float ke_wheel_l = 0.0f;
    float ke_wheel_r = 0.0f;
    float ke_wheel_avg = 0.0f;
    float v_drop_l = 0.0f;
    float v_drop_r = 0.0f;
    float motor_asymmetry = 0.0f;
    float omega_l_high = 0.0f;
    float omega_r_high = 0.0f;

    bool has_backlash_l = false;
    float backlash_l_deg = 0.0f;
    bool has_backlash_r = false;
    float backlash_r_deg = 0.0f;

    bool has_step = false;
    float lag_l_ms = 0.0f;
    float lag_r_ms = 0.0f;
    float tau_l_ms = 0.0f;
    float tau_r_ms = 0.0f;
};

extern TestMode g_mode;
extern uint8_t g_mpu_addr;
extern bool g_mpu_ok;

extern float g_v_batt;
extern float g_enc_ppr;

extern float g_gyro_bias[3];
extern float g_pitch_deg;
extern float g_roll_deg;
extern float g_gx_dps;
extern bool g_fusion_init;
extern uint32_t g_last_imu_us;

extern int g_test_pwm;
extern int g_balance_sign;

extern int g_cmd_l;
extern int g_cmd_r;
extern uint32_t g_motor_timeout_ms;
extern int32_t g_manual_start_l;
extern int32_t g_manual_start_r;
extern uint32_t g_manual_start_ms;

extern BenchMeasurements g_meas;

#endif // BENCH_CONFIG_H
