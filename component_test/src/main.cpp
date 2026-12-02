#include <Arduino.h>
#include <Wire.h>
#include <math.h>

#include "bench_config.h"
#include "bench_imu.h"
#include "bench_menu.h"
#include "bench_motor_enc.h"

// Paylasilan bench durumu
TestMode g_mode = MODE_IDLE;
uint8_t g_mpu_addr = 0x68;
bool g_mpu_ok = false;

float g_v_batt = 12.0f;
float g_enc_ppr = 1320.0f;

float g_gyro_bias[3] = {0.0f, 0.0f, 0.0f};
float g_pitch_deg = 0.0f;
float g_roll_deg = 0.0f;
float g_gx_dps = 0.0f;
bool g_fusion_init = false;
uint32_t g_last_imu_us = 0;

int g_test_pwm = 360;
int g_balance_sign = 1;

int g_cmd_l = 0;
int g_cmd_r = 0;
uint32_t g_motor_timeout_ms = 0;
int32_t g_manual_start_l = 0;
int32_t g_manual_start_r = 0;
uint32_t g_manual_start_ms = 0;

BenchMeasurements g_meas;

void setup() {
    Serial.begin(115200);
    delay(300);

    pinMode(PIN_STATUS_LED, OUTPUT);
    digitalWrite(PIN_STATUS_LED, LOW);

    initMotors();
    initEncoders();

    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_HZ);
    delay(50);
    scanI2C();
    if (initMPU6050()) {
        calibrateGyro(200);
    }

    printMenu();
}

void loop() {
    handleSerial();

    uint32_t now = millis();

    // Manuel motor testinde (MODE_IDLE) 4 sn otomatik emniyet zaman asimi ve enkoder/hiz raporu
    if (g_mode == MODE_IDLE && (g_cmd_l != 0 || g_cmd_r != 0)) {
        static uint32_t last_mot_log = 0;
        if (now - last_mot_log >= 250) {
            last_mot_log = now;
            Serial.printf("[MOTOR-DURUM] EncL=%ld | EncR=%ld\n", (long)getEncL(), (long)getEncR());
        }
        if (now - g_motor_timeout_ms >= MOTOR_AUTO_STOP_MS) {
            bool both_active = (g_cmd_l != 0 && g_cmd_r != 0);
            int32_t dl = getEncL() - g_manual_start_l;
            int32_t dr = getEncR() - g_manual_start_r;
            float dt_s = (float)(now - g_manual_start_ms) * 1e-3f;
            stopAllMotors();
            Serial.println("[MOTOR] 4 saniye doldu, otomatik guvenlik durusu yapildi (STBY = LOW).");
            if (both_active && dt_s > 0.5f) {
                float ticks_to_rad = (2.0f * PI_F) / g_enc_ppr;
                float wl = ((float)dl * ticks_to_rad) / dt_s;
                float wr = ((float)dr * ticks_to_rad) / dt_s;
                float mean_w = 0.5f * (fabsf(wl) + fabsf(wr));
                float diff_pct = (mean_w > 0.1f) ? ((fabsf(wl) - fabsf(wr)) / mean_w) * 100.0f : 0.0f;
                Serial.printf("[MOTOR-OZET] w_L = %+.2f rad/s | w_R = %+.2f rad/s | Fark = %+.2f%%\n",
                              wl, wr, diff_pct);
            }
        }
    }

    // IMU canli akis (100 ms periyot)
    if (g_mode == MODE_IMU_STREAM) {
        static uint32_t last_imu_log = 0;
        if (now - last_imu_log >= 100) {
            last_imu_log = now;
            readAndPrintIMU();
        }
    }

    // Enkoder canli akis (150 ms periyot)
    if (g_mode == MODE_ENCODER_STREAM) {
        static uint32_t last_enc_log = 0;
        if (now - last_enc_log >= 150) {
            last_enc_log = now;
            int32_t el = getEncL();
            int32_t er = getEncR();
            Serial.printf("[ENKODER] Sol: %+ld (%.2f tur) | Sag: %+ld (%.2f tur)\n",
                          (long)el, (float)el / g_enc_ppr, (long)er, (float)er / g_enc_ppr);
        }
    }

    // IMU -> Motor tepki testi (100 Hz kontrol, 10 Hz seri log)
    if (g_mode == MODE_IMU_MOTOR_TEST) {
        static uint32_t last_bal_ms = 0;
        static uint32_t last_bal_log = 0;
        if (now - last_bal_ms >= 10) {
            last_bal_ms = now;

            if (!updateIMU(nullptr, nullptr, nullptr, nullptr, nullptr, nullptr)) {
                stopAllMotors();
                g_mode = MODE_IDLE;
                Serial.println("[B-MODU] I2C okuma hatasi! Motorlar guvenlik icin durduruldu.");
            } else if (fabsf(g_pitch_deg) > BALANCE_ESTOP_DEG) {
                stopAllMotors();
                g_mode = MODE_IDLE;
                Serial.println("[B-MODU] E-STOP: Egim 36 dereceyi asti, motorlar durduruldu!");
            } else {
                int pwm = 0;
                if (fabsf(g_pitch_deg) >= BALANCE_DEADZONE_DEG) {
                    float raw = (float)g_balance_sign * (24.0f * g_pitch_deg + 0.60f * g_gx_dps);
                    pwm = (int)roundf(raw);
                    if (pwm > g_test_pwm) pwm = g_test_pwm;
                    if (pwm < -g_test_pwm) pwm = -g_test_pwm;
                }

                setRawMotors(pwm, pwm);

                if (now - last_bal_log >= 100) {
                    last_bal_log = now;
                    Serial.printf("[B-MODU] Pitch: %+6.2f deg | Gx: %+6.1f deg/s | PWM: %+4d (Limit: %d, Yon: %+d)\n",
                                  g_pitch_deg, g_gx_dps, pwm, g_test_pwm, g_balance_sign);
                }
            }
        }
    }

    // Kalp atisi LED'i
    static uint32_t last_led = 0;
    if (now - last_led >= 500) {
        last_led = now;
        digitalWrite(PIN_STATUS_LED, !digitalRead(PIN_STATUS_LED));
    }

    delay(5);
}
