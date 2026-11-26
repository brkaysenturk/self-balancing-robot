#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <soc/gpio_struct.h>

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

// ================================================================================
// DURUM DEGISKENLERI
// ================================================================================
enum TestMode {
    MODE_IDLE = 0,
    MODE_IMU_STREAM,
    MODE_ENCODER_STREAM,
    MODE_IMU_MOTOR_TEST
};

TestMode g_mode = MODE_IDLE;
uint8_t g_mpu_addr = 0x68;
bool g_mpu_ok = false;

float g_v_batt = 12.0f;
float g_enc_ppr = 1320.0f; // 4x kuadratur varsayilan (11 PPR * 30:1 * 4)

float g_gyro_bias[3] = {0.0f, 0.0f, 0.0f};
float g_pitch_deg = 0.0f;
float g_roll_deg = 0.0f;
float g_gx_dps = 0.0f;
bool g_fusion_init = false;
uint32_t g_last_imu_us = 0;

int g_test_pwm = 360; // Guvenli baslangic PWM (~%35 guc, 10-bit 0-1023)
int g_balance_sign = 1; // b modu IMU -> motor tepki yonu (+1 / -1)
static constexpr float BALANCE_DEADZONE_DEG = 2.0f;
static constexpr float BALANCE_ESTOP_DEG    = 36.0f;

int g_cmd_l = 0;
int g_cmd_r = 0;
uint32_t g_motor_timeout_ms = 0;
int32_t g_manual_start_l = 0;
int32_t g_manual_start_r = 0;
uint32_t g_manual_start_ms = 0;
static constexpr uint32_t MOTOR_AUTO_STOP_MS = 4000; // 4 sn sonra emniyet durdurmasi

// 4x Kuadratur Enkoder Durumu
volatile int32_t g_enc_l = 0;
volatile int32_t g_enc_r = 0;
volatile uint8_t g_prev_ab_l = 0;
volatile uint8_t g_prev_ab_r = 0;
portMUX_TYPE g_enc_mux = portMUX_INITIALIZER_UNLOCKED;

static const int8_t DRAM_ATTR kQuadTable[16] = {
     0, -1, +1,  0,
    +1,  0,  0, -1,
    -1,  0,  0, +1,
     0, +1, -1,  0
};

// Olculen Parametreler Rapor Yapisi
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

BenchMeasurements g_meas;

// ================================================================================
// 4x KUADRATUR ENKODER ISR VE YARDIMCILARI
// ================================================================================
inline uint8_t IRAM_ATTR readPinInputFast(int pin) {
    if (pin >= 32) {
        return (uint8_t)((GPIO.in1.val >> (pin - 32)) & 1U);
    }
    return (uint8_t)((GPIO.in >> pin) & 1U);
}

void IRAM_ATTR isrEncL() {
    uint8_t curr = (uint8_t)((readPinInputFast(PIN_ENC_L_A) << 1) | readPinInputFast(PIN_ENC_L_B));
    portENTER_CRITICAL_ISR(&g_enc_mux);
    uint8_t idx = (uint8_t)((g_prev_ab_l << 2) | curr);
    int8_t step = (int8_t)(kQuadTable[idx] * ENC_L_DIR);
    g_prev_ab_l = curr;
    g_enc_l += step;
    portEXIT_CRITICAL_ISR(&g_enc_mux);
}

void IRAM_ATTR isrEncR() {
    uint8_t curr = (uint8_t)((readPinInputFast(PIN_ENC_R_A) << 1) | readPinInputFast(PIN_ENC_R_B));
    portENTER_CRITICAL_ISR(&g_enc_mux);
    uint8_t idx = (uint8_t)((g_prev_ab_r << 2) | curr);
    int8_t step = (int8_t)(kQuadTable[idx] * ENC_R_DIR);
    g_prev_ab_r = curr;
    g_enc_r += step;
    portEXIT_CRITICAL_ISR(&g_enc_mux);
}

int32_t getEncL() {
    int32_t val;
    portENTER_CRITICAL(&g_enc_mux);
    val = g_enc_l;
    portEXIT_CRITICAL(&g_enc_mux);
    return val;
}

int32_t getEncR() {
    int32_t val;
    portENTER_CRITICAL(&g_enc_mux);
    val = g_enc_r;
    portEXIT_CRITICAL(&g_enc_mux);
    return val;
}

void resetEncoders() {
    portENTER_CRITICAL(&g_enc_mux);
    g_enc_l = 0;
    g_enc_r = 0;
    g_prev_ab_l = (uint8_t)((readPinInputFast(PIN_ENC_L_A) << 1) | readPinInputFast(PIN_ENC_L_B));
    g_prev_ab_r = (uint8_t)((readPinInputFast(PIN_ENC_R_A) << 1) | readPinInputFast(PIN_ENC_R_B));
    portEXIT_CRITICAL(&g_enc_mux);
}

// ================================================================================
// PWM YARDIMCILARI (Arduino ESP32 v2.x ve v3.x uyumlu)
// ================================================================================
void pwmInitPin(int pin, int channel) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(pin, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcWrite(pin, 0);
#else
    ledcSetup(channel, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcAttachPin(pin, channel);
    ledcWrite(channel, 0);
#endif
}

void pwmSet(int pin, int channel, uint32_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(pin, duty);
#else
    ledcWrite(channel, duty);
#endif
}

// ================================================================================
// MOTOR SURUCU VE EMNIYETLI BEKLEME FONKSIYONLARI
// ================================================================================
void stopAllMotors() {
    g_cmd_l = 0;
    g_cmd_r = 0;
    digitalWrite(PIN_TB6612_STBY, LOW);
    pwmSet(PIN_MOTOR_L_PWM, PWM_CH_L, 0);
    pwmSet(PIN_MOTOR_R_PWM, PWM_CH_R, 0);
    digitalWrite(PIN_MOTOR_L_IN1, LOW);
    digitalWrite(PIN_MOTOR_L_IN2, LOW);
    digitalWrite(PIN_MOTOR_R_IN1, LOW);
    digitalWrite(PIN_MOTOR_R_IN2, LOW);
}

void applyMotor(int in1, int in2, int pwm_pin, int ch, int speed) {
    if (speed > MAX_TEST_PWM) speed = MAX_TEST_PWM;
    if (speed < -MAX_TEST_PWM) speed = -MAX_TEST_PWM;

    if (speed > 0) {
        digitalWrite(in1, HIGH);
        digitalWrite(in2, LOW);
        pwmSet(pwm_pin, ch, (uint32_t)speed);
    } else if (speed < 0) {
        digitalWrite(in1, LOW);
        digitalWrite(in2, HIGH);
        pwmSet(pwm_pin, ch, (uint32_t)(-speed));
    } else {
        digitalWrite(in1, HIGH);
        digitalWrite(in2, HIGH);
        pwmSet(pwm_pin, ch, 0);
    }
}

void setRawMotors(int left_pwm, int right_pwm) {
    g_cmd_l = left_pwm;
    g_cmd_r = right_pwm;
    digitalWrite(PIN_TB6612_STBY, HIGH);
    applyMotor(PIN_MOTOR_L_IN1, PIN_MOTOR_L_IN2, PIN_MOTOR_L_PWM, PWM_CH_L, left_pwm);
    applyMotor(PIN_MOTOR_R_IN1, PIN_MOTOR_R_IN2, PIN_MOTOR_R_PWM, PWM_CH_R, right_pwm);
}

bool waitOrAbortMs(uint32_t duration_ms) {
    uint32_t start = millis();
    do {
        while (Serial.available() > 0) {
            char c = (char)Serial.read();
            if (c == ' ' || c == 's' || c == 'S') {
                stopAllMotors();
                g_mode = MODE_IDLE;
                Serial.println("[IPTAL] Test kullanici tarafindan durduruldu.");
                return false;
            }
        }
        uint32_t elapsed = millis() - start;
        if (elapsed >= duration_ms) break;
        uint32_t rem = duration_ms - elapsed;
        delay(rem < 5 ? rem : 5);
    } while (true);
    return true;
}

void driveTestMotors(int left_pwm, int right_pwm, const char* label) {
    g_mode = MODE_IDLE;
    g_manual_start_l = getEncL();
    g_manual_start_r = getEncR();
    g_manual_start_ms = millis();
    g_motor_timeout_ms = g_manual_start_ms;

    setRawMotors(left_pwm, right_pwm);

    Serial.printf("[MOTOR] %s -> Sol PWM: %+d, Sag PWM: %+d (4 sn sonra otomatik durur, Space ile hemen durdur)\n",
                  label, left_pwm, right_pwm);
}

// ================================================================================
// MPU-6050 I2C FONKSIYONLARI
// ================================================================================
bool mpuWriteReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(g_mpu_addr);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission() == 0;
}

bool mpuReadRegs(uint8_t reg, uint8_t* buf, size_t len) {
    Wire.beginTransmission(g_mpu_addr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((int)g_mpu_addr, (int)len) != (int)len) return false;
    for (size_t i = 0; i < len; ++i) buf[i] = Wire.read();
    return true;
}

void scanI2C() {
    Serial.println("[I2C] Veri yolu taraniyor (SDA=21, SCL=22)...");
    int found = 0;
    for (uint8_t addr = 1; addr < 127; ++addr) {
        Wire.beginTransmission(addr);
        if (Wire.endTransmission() == 0) {
            Serial.printf("[I2C] Cihaz bulundu: 0x%02X", addr);
            if (addr == 0x68 || addr == 0x69) Serial.print(" (MPU-6050 adresi)");
            Serial.println();
            found++;
        }
    }
    if (found == 0) {
        Serial.println("[I2C] HICBIR CIHAZ BULUNAMADI! SDA/SCL/VCC/GND baglantilarini kontrol edin.");
    }
}

bool initMPU6050() {
    uint8_t candidates[2] = {0x68, 0x69};
    for (uint8_t addr : candidates) {
        g_mpu_addr = addr;
        uint8_t who = 0;
        if (mpuReadRegs(MPU_REG_WHO_AM_I, &who, 1) && (who == 0x68 || who == 0x70 || who == 0x72)) {
            Serial.printf("[MPU6050] Bulundu! Adres: 0x%02X, WHO_AM_I: 0x%02X\n", addr, who);
            mpuWriteReg(MPU_REG_PWR_MGMT_1, 0x01);
            delay(10);
            mpuWriteReg(MPU_REG_CONFIG, 0x03);       // 42 Hz DLPF
            mpuWriteReg(MPU_REG_GYRO_CONFIG, 0x00);  // +/- 250 deg/s
            mpuWriteReg(MPU_REG_ACCEL_CONFIG, 0x00); // +/- 2g
            g_mpu_ok = true;
            return true;
        }
    }
    Serial.println("[MPU6050] HATA: MPU-6050 yanit vermiyor!");
    g_mpu_ok = false;
    return false;
}

void calibrateGyro(int samples = 300) {
    if (!g_mpu_ok) {
        Serial.println("[MPU6050] Kalibrasyon yapilamadi: sensor bagli degil.");
        return;
    }
    Serial.printf("[MPU6050] Jiroskop kalibrasyonu (%d ornek) - sensoru sabit tutun...\n", samples);
    float sx = 0, sy = 0, sz = 0;
    uint8_t buf[14];
    int ok_count = 0;
    for (int i = 0; i < samples; ++i) {
        if (mpuReadRegs(MPU_REG_ACCEL_XOUT_H, buf, 14)) {
            sx += (float)(int16_t)((buf[8] << 8) | buf[9]);
            sy += (float)(int16_t)((buf[10] << 8) | buf[11]);
            sz += (float)(int16_t)((buf[12] << 8) | buf[13]);
            ok_count++;
        }
        delay(3);
    }
    if (ok_count > 0) {
        g_gyro_bias[0] = (sx / ok_count) / 131.0f;
        g_gyro_bias[1] = (sy / ok_count) / 131.0f;
        g_gyro_bias[2] = (sz / ok_count) / 131.0f;
        g_fusion_init = false;
        Serial.printf("[MPU6050] Bias (deg/s): Gx=%+.2f, Gy=%+.2f, Gz=%+.2f\n",
                      g_gyro_bias[0], g_gyro_bias[1], g_gyro_bias[2]);
    }
}

bool readRawIMU(float* ax, float* ay, float* az, float* gx_dps, float* gy_dps, float* gz_dps) {
    if (!g_mpu_ok) return false;
    uint8_t buf[14];
    if (!mpuReadRegs(MPU_REG_ACCEL_XOUT_H, buf, 14)) {
        return false;
    }
    int16_t raw_ax = (int16_t)((buf[0] << 8) | buf[1]);
    int16_t raw_ay = (int16_t)((buf[2] << 8) | buf[3]);
    int16_t raw_az = (int16_t)((buf[4] << 8) | buf[5]);
    int16_t raw_gx = (int16_t)((buf[8] << 8) | buf[9]);
    int16_t raw_gy = (int16_t)((buf[10] << 8) | buf[11]);
    int16_t raw_gz = (int16_t)((buf[12] << 8) | buf[13]);

    if (ax) *ax = ((float)raw_ax / 16384.0f) * GRAVITY_MSS;
    if (ay) *ay = ((float)raw_ay / 16384.0f) * GRAVITY_MSS;
    if (az) *az = ((float)raw_az / 16384.0f) * GRAVITY_MSS;
    if (gx_dps) *gx_dps = ((float)raw_gx / 131.0f) - g_gyro_bias[0];
    if (gy_dps) *gy_dps = ((float)raw_gy / 131.0f) - g_gyro_bias[1];
    if (gz_dps) *gz_dps = ((float)raw_gz / 131.0f) - g_gyro_bias[2];
    return true;
}

bool updateIMU(float* ax_out,
               float* ay_out,
               float* az_out,
               float* gx_out,
               float* gy_out,
               float* gz_out) {
    float ax = 0, ay = 0, az = 0;
    float gx_dps = 0, gy_dps = 0, gz_dps = 0;
    if (!readRawIMU(&ax, &ay, &az, &gx_dps, &gy_dps, &gz_dps)) {
        return false;
    }
    g_gx_dps = gx_dps;

    uint32_t now_us = micros();
    float dt = (g_last_imu_us == 0) ? 0.01f : (float)(now_us - g_last_imu_us) * 1e-6f;
    g_last_imu_us = now_us;
    if (dt <= 0.0f || dt > 0.5f) dt = 0.01f;

    float accel_pitch = atan2f(ay, az) * RAD_TO_DEG_F;
    float accel_roll  = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG_F;

    if (!g_fusion_init) {
        g_pitch_deg = accel_pitch;
        g_roll_deg = accel_roll;
        g_fusion_init = true;
    } else {
        g_pitch_deg = 0.98f * (g_pitch_deg + gx_dps * dt) + 0.02f * accel_pitch;
        g_roll_deg  = 0.98f * (g_roll_deg  + gy_dps * dt) + 0.02f * accel_roll;
    }

    if (ax_out) *ax_out = ax;
    if (ay_out) *ay_out = ay;
    if (az_out) *az_out = az;
    if (gx_out) *gx_out = gx_dps;
    if (gy_out) *gy_out = gy_dps;
    if (gz_out) *gz_out = gz_dps;
    return true;
}

void readAndPrintIMU() {
    if (!g_mpu_ok) {
        Serial.println("[MPU6050] Sensor bagli degil!");
        g_mode = MODE_IDLE;
        return;
    }

    float ax = 0, ay = 0, az = 0;
    float gx_dps = 0, gy_dps = 0, gz_dps = 0;
    if (!updateIMU(&ax, &ay, &az, &gx_dps, &gy_dps, &gz_dps)) {
        Serial.println("[MPU6050] I2C okuma hatasi!");
        return;
    }

    Serial.printf("[IMU] Pitch(Y/Z): %+6.2f deg | Roll(X/Z): %+6.2f deg | Gyro(deg/s): %+6.1f %+6.1f %+6.1f | Acc(m/s2): %+5.2f %+5.2f %+5.2f\n",
                  g_pitch_deg, g_roll_deg, gx_dps, gy_dps, gz_dps, ax, ay, az);
}

// ================================================================================
// OTOMATIK PARAMETRE OLCUM RUTINLERI
// ================================================================================
void printPPRCalculator() {
    int32_t l = getEncL();
    int32_t r = getEncR();
    Serial.println("\n[PPR] Enkoder PPR Hesaplayici (4x Kuadratur, beklenen = 1320):");
    Serial.printf("  Anlik Tik -> Sol: %+ld | Sag: %+ld\n", (long)l, (long)r);
    Serial.printf("  1 tur cevirdiyseniz  -> PPR_L = %6.1f | PPR_R = %6.1f\n", fabsf((float)l), fabsf((float)r));
    Serial.printf("  5 tur cevirdiyseniz  -> PPR_L = %6.1f | PPR_R = %6.1f\n", fabsf((float)l) / 5.0f, fabsf((float)r) / 5.0f);
    Serial.printf("  10 tur cevirdiyseniz -> PPR_L = %6.1f | PPR_R = %6.1f\n", fabsf((float)l) / 10.0f, fabsf((float)r) / 10.0f);
    Serial.println("  (Once [z] ile sifirlayip tekerlegi tam 5 veya 10 tur ileri cevirin.)\n");
}

void runStaticIMUNoiseTest() {
    stopAllMotors();
    g_mode = MODE_IDLE;
    if (!g_mpu_ok) {
        Serial.println("[IMU-GURULTU] HATA: MPU-6050 bagli degil!");
        return;
    }

    Serial.println("\n[IMU-GURULTU] Sabit IMU Gurultu ve Ofset Testi (300 ornek @ 100 Hz = 3.0 sn)...");
    Serial.println("[IMU-GURULTU] Sensoru/robotu masada kipirdatmadan bekleyin (iptal icin Space)...");

    const int N = 300;
    double sum_gx = 0.0, sum_gx2 = 0.0;
    double sum_ay = 0.0, sum_ay2 = 0.0;
    double sum_az = 0.0, sum_az2 = 0.0;
    double sum_pitch = 0.0, sum_norm = 0.0;
    int ok = 0;

    for (int i = 0; i < N; ++i) {
        float ax = 0, ay = 0, az = 0, gx_dps = 0;
        if (readRawIMU(&ax, &ay, &az, &gx_dps, nullptr, nullptr)) {
            double gx_rads = (double)(gx_dps * DEG_TO_RAD_F);
            double ay_d = (double)ay;
            double az_d = (double)az;
            double pitch_deg = (double)(atan2f(ay, az) * RAD_TO_DEG_F);
            double norm = sqrt((double)ax * ax + ay_d * ay_d + az_d * az_d);

            sum_gx += gx_rads;
            sum_gx2 += gx_rads * gx_rads;
            sum_ay += ay_d;
            sum_ay2 += ay_d * ay_d;
            sum_az += az_d;
            sum_az2 += az_d * az_d;
            sum_pitch += pitch_deg;
            sum_norm += norm;
            ok++;
        }
        if (!waitOrAbortMs(10)) return;
    }

    if (ok < 10) {
        Serial.println("[IMU-GURULTU] HATA: Yeterli IMU ornegi alinamadi!");
        return;
    }

    double n = (double)ok;
    double mean_gx = sum_gx / n;
    double var_gx = max(0.0, (sum_gx2 - n * mean_gx * mean_gx) / (n - 1.0));
    double std_gx = sqrt(var_gx);

    double mean_ay = sum_ay / n;
    double var_ay = max(0.0, (sum_ay2 - n * mean_ay * mean_ay) / (n - 1.0));
    double mean_az = sum_az / n;
    double var_az = max(0.0, (sum_az2 - n * mean_az * mean_az) / (n - 1.0));
    double std_acc = sqrt(0.5 * (var_ay + var_az));

    float pitch_mean = (float)(sum_pitch / n);
    float norm_mean = (float)(sum_norm / n);

    g_meas.has_static_imu = true;
    g_meas.pitch_mean_deg = pitch_mean;
    g_meas.gyro_bias_x_dps = g_gyro_bias[0];
    g_meas.gyro_noise_std_rads = (float)std_gx;
    g_meas.accel_noise_std_mps2 = (float)std_acc;
    g_meas.accel_norm_mps2 = norm_mean;

    Serial.printf("[IMU-GURULTU] Ornek: %d/%d\n", ok, N);
    Serial.printf("  gyro_noise_std   = %.5f rad/s  (varsayilan: 0.00200)\n", g_meas.gyro_noise_std_rads);
    Serial.printf("  accel_noise_std  = %.5f m/s^2  (varsayilan: 0.01200)\n", g_meas.accel_noise_std_mps2);
    Serial.printf("  Ortalama Pitch   = %+.2f deg    (masada yataysa ~0 olmali)\n", pitch_mean);
    Serial.printf("  Yercekimi Normu  = %.3f m/s^2   (beklenen: ~9.807)\n\n", norm_mean);
}

void runVibrationIMUNoiseTest() {
    stopAllMotors();
    g_mode = MODE_IDLE;
    if (!g_mpu_ok) {
        Serial.println("[IMU-TITRESIM] HATA: MPU-6050 bagli degil!");
        return;
    }

    Serial.printf("\n[IMU-TITRESIM] Motor Acikken Titresim Gurultu Testi (PWM=%d, 2.5 sn, TEKERLEKLER HAVADA!)...\n",
                  g_test_pwm);
    setRawMotors(g_test_pwm, g_test_pwm);
    if (!waitOrAbortMs(500)) return;

    const int N = 200;
    double sum_gx = 0.0, sum_gx2 = 0.0;
    double sum_ay = 0.0, sum_ay2 = 0.0;
    double sum_az = 0.0, sum_az2 = 0.0;
    int ok = 0;

    for (int i = 0; i < N; ++i) {
        float ax = 0, ay = 0, az = 0, gx_dps = 0;
        if (readRawIMU(&ax, &ay, &az, &gx_dps, nullptr, nullptr)) {
            double gx_rads = (double)(gx_dps * DEG_TO_RAD_F);
            double ay_d = (double)ay;
            double az_d = (double)az;
            sum_gx += gx_rads;
            sum_gx2 += gx_rads * gx_rads;
            sum_ay += ay_d;
            sum_ay2 += ay_d * ay_d;
            sum_az += az_d;
            sum_az2 += az_d * az_d;
            ok++;
        }
        if (!waitOrAbortMs(10)) return;
    }
    stopAllMotors();

    if (ok < 10) {
        Serial.println("[IMU-TITRESIM] HATA: Yeterli IMU ornegi alinamadi!");
        return;
    }

    double n = (double)ok;
    double mean_gx = sum_gx / n;
    double std_gx = sqrt(max(0.0, (sum_gx2 - n * mean_gx * mean_gx) / (n - 1.0)));
    double mean_ay = sum_ay / n;
    double var_ay = max(0.0, (sum_ay2 - n * mean_ay * mean_ay) / (n - 1.0));
    double mean_az = sum_az / n;
    double var_az = max(0.0, (sum_az2 - n * mean_az * mean_az) / (n - 1.0));
    double std_acc = sqrt(0.5 * (var_ay + var_az));

    g_meas.has_vib_imu = true;
    g_meas.vib_gyro_std_rads = (float)std_gx;
    g_meas.vib_accel_std_mps2 = (float)std_acc;

    Serial.printf("[IMU-TITRESIM] Ornek: %d/%d @ PWM=%d\n", ok, N, g_test_pwm);
    Serial.printf("  vib_gyro_std     = %.5f rad/s\n", g_meas.vib_gyro_std_rads);
    Serial.printf("  vib_accel_std    = %.5f m/s^2\n", g_meas.vib_accel_std_mps2);
    if (g_meas.vib_gyro_std_rads > 0.030f) {
        Serial.println("  [ONERI] Motor titresimi yuksek (>0.03 rad/s); robot_config.h icinde RATE_EMA_ALPHA = 0.85f yapabilirsiniz.\n");
    } else {
        Serial.println("  [OK] Titresim dusuk; RATE_EMA_ALPHA = 0.986f uygun gorunuyor.\n");
    }
}

int measureSingleDeadband(bool is_left, int dir, const char* label) {
    int32_t start_enc = is_left ? getEncL() : getEncR();
    int found_pwm = 0;

    for (int pwm = 10; pwm <= 220; pwm += 2) {
        int signed_pwm = dir * pwm;
        if (is_left) {
            setRawMotors(signed_pwm, 0);
        } else {
            setRawMotors(0, signed_pwm);
        }
        if (!waitOrAbortMs(40)) return -1;

        int32_t curr = is_left ? getEncL() : getEncR();
        if (abs(curr - start_enc) >= 6) {
            found_pwm = pwm;
            break;
        }
    }

    stopAllMotors();
    if (!waitOrAbortMs(350)) return -1;

    if (found_pwm > 0) {
        float volts = ((float)found_pwm / (float)MAX_TEST_PWM) * g_v_batt;
        Serial.printf("  %-10s -> PWM = %3d / 1023  (V_deadband = %.3f V)\n", label, found_pwm, volts);
    } else {
        Serial.printf("  %-10s -> PWM 220'ye kadar hareket algilanamadi! (kablo/enkoder kontrol edin)\n", label);
    }
    return found_pwm;
}

void runDeadbandTest() {
    stopAllMotors();
    g_mode = MODE_IDLE;
    Serial.println("\n[DEADBAND] Otomatik Kalkis Olu Bolgesi Testi Basliyor (tekerlekler/miller havada)...");
    Serial.println("[DEADBAND] Sol (+/-) ve Sag (+/-) yavasca artirilir (iptal icin Space)...");

    int lf = measureSingleDeadband(true, +1, "Sol Ileri");
    if (lf < 0) return;
    int lr = measureSingleDeadband(true, -1, "Sol Geri");
    if (lr < 0) return;
    int rf = measureSingleDeadband(false, +1, "Sag Ileri");
    if (rf < 0) return;
    int rr = measureSingleDeadband(false, -1, "Sag Geri");
    if (rr < 0) return;

    int sum_pwm = 0;
    int cnt = 0;
    int vals[4] = {lf, lr, rf, rr};
    for (int v : vals) {
        if (v > 0) {
            sum_pwm += v;
            cnt++;
        }
    }

    if (cnt > 0) {
        float avg_pwm = (float)sum_pwm / (float)cnt;
        float avg_volts = (avg_pwm / (float)MAX_TEST_PWM) * g_v_batt;
        g_meas.has_deadband = true;
        g_meas.deadband_pwm_lf = lf;
        g_meas.deadband_pwm_lr = lr;
        g_meas.deadband_pwm_rf = rf;
        g_meas.deadband_pwm_rr = rr;
        g_meas.deadband_volts_avg = avg_volts;
        Serial.printf("[DEADBAND] Ortalama = %.1f PWM -> DEADBAND_VOLTS = %.3f V (varsayilan: 0.600 V)\n\n",
                      avg_pwm, avg_volts);
    } else {
        Serial.println("[DEADBAND] Hicbir yonde hareket algilanamadi.\n");
    }
}

void runTwoPointSpeedKeTest() {
    stopAllMotors();
    g_mode = MODE_IDLE;
    Serial.println("\n[KE-HIZ] 2-Noktali Hiz, KE_WHEEL, V_drop ve Asimetri Testi (tekerlekler havada)...");

    const int pwm1 = 350;
    const int pwm2 = 600;
    const float v1 = ((float)pwm1 / (float)MAX_TEST_PWM) * g_v_batt;
    const float v2 = ((float)pwm2 / (float)MAX_TEST_PWM) * g_v_batt;
    const float ticks_to_rad = (2.0f * PI_F) / g_enc_ppr;

    // Nokta 1: PWM1 = 350
    setRawMotors(pwm1, pwm1);
    if (!waitOrAbortMs(600)) return;
    int32_t l1_a = getEncL();
    int32_t r1_a = getEncR();
    uint32_t t1_a = micros();
    if (!waitOrAbortMs(1200)) return;
    int32_t l1_b = getEncL();
    int32_t r1_b = getEncR();
    uint32_t t1_b = micros();
    stopAllMotors();
    if (!waitOrAbortMs(400)) return;

    // Nokta 2: PWM2 = 600
    setRawMotors(pwm2, pwm2);
    if (!waitOrAbortMs(600)) return;
    int32_t l2_a = getEncL();
    int32_t r2_a = getEncR();
    uint32_t t2_a = micros();
    if (!waitOrAbortMs(1200)) return;
    int32_t l2_b = getEncL();
    int32_t r2_b = getEncR();
    uint32_t t2_b = micros();
    stopAllMotors();

    float dt1 = (float)(t1_b - t1_a) * 1e-6f;
    float dt2 = (float)(t2_b - t2_a) * 1e-6f;
    if (dt1 < 0.2f || dt2 < 0.2f) {
        Serial.println("[KE-HIZ] HATA: Zaman olcumu gecersiz.");
        return;
    }

    float w1_l = ((float)(l1_b - l1_a) * ticks_to_rad) / dt1;
    float w1_r = ((float)(r1_b - r1_a) * ticks_to_rad) / dt1;
    float w2_l = ((float)(l2_b - l2_a) * ticks_to_rad) / dt2;
    float w2_r = ((float)(r2_b - r2_a) * ticks_to_rad) / dt2;

    Serial.printf("  Nokta 1 (PWM=%d, %.2f V): w_L = %+6.2f rad/s (%+6.1f RPM) | w_R = %+6.2f rad/s (%+6.1f RPM)\n",
                  pwm1, v1, w1_l, w1_l * 60.0f / (2.0f * PI_F), w1_r, w1_r * 60.0f / (2.0f * PI_F));
    Serial.printf("  Nokta 2 (PWM=%d, %.2f V): w_L = %+6.2f rad/s (%+6.1f RPM) | w_R = %+6.2f rad/s (%+6.1f RPM)\n",
                  pwm2, v2, w2_l, w2_l * 60.0f / (2.0f * PI_F), w2_r, w2_r * 60.0f / (2.0f * PI_F));

    if (w1_l <= 0.1f || w2_l <= 0.1f) {
        Serial.println("  [UYARI] Sol enkoder/motor yonu ters veya bagli degil! (w_L <= 0)");
    }
    if (w1_r <= 0.1f || w2_r <= 0.1f) {
        Serial.println("  [UYARI] Sag enkoder/motor yonu ters veya bagli degil! (w_R <= 0)");
    }

    float dw_l = fabsf(w2_l) - fabsf(w1_l);
    float dw_r = fabsf(w2_r) - fabsf(w1_r);
    if (dw_l < 0.5f || dw_r < 0.5f) {
        Serial.println("[KE-HIZ] HATA: Iki hiz noktasi arasinda yeterli hiz farki yok (enkoder baglantisini kontrol edin).\n");
        return;
    }

    float ke_l = (v2 - v1) / dw_l;
    float ke_r = (v2 - v1) / dw_r;
    float ke_avg = 0.5f * (ke_l + ke_r);
    float v_drop_l = v1 - ke_l * fabsf(w1_l);
    float v_drop_r = v1 - ke_r * fabsf(w1_r);
    float mean_w2 = 0.5f * (fabsf(w2_l) + fabsf(w2_r));
    float asym = (mean_w2 > 0.1f) ? (fabsf(w2_l) - fabsf(w2_r)) / mean_w2 : 0.0f;

    g_meas.has_speed_ke = true;
    g_meas.ke_wheel_l = ke_l;
    g_meas.ke_wheel_r = ke_r;
    g_meas.ke_wheel_avg = ke_avg;
    g_meas.v_drop_l = v_drop_l;
    g_meas.v_drop_r = v_drop_r;
    g_meas.motor_asymmetry = asym;
    g_meas.omega_l_high = fabsf(w2_l);
    g_meas.omega_r_high = fabsf(w2_r);

    Serial.printf("  KE_WHEEL_L = %.4f V/(rad/s) | V_drop_L = %.3f V\n", ke_l, v_drop_l);
    Serial.printf("  KE_WHEEL_R = %.4f V/(rad/s) | V_drop_R = %.3f V\n", ke_r, v_drop_r);
    Serial.printf("  KE_WHEEL (Ort) = %.4f V/(rad/s) (varsayilan: 0.3600) | KE_MOTOR = %.5f\n",
                  ke_avg, ke_avg / GEAR_RATIO_F);
    Serial.printf("  motor_asymmetry = %+.4f (%+.2f%%; + ise Sol hizli)\n\n", asym, asym * 100.0f);
}

void runBacklashTest(bool is_left) {
    stopAllMotors();
    g_mode = MODE_IDLE;

    const char* side_str = is_left ? "SOL" : "SAG";
    int gentle_pwm = 150;
    if (g_meas.has_deadband) {
        int db = is_left
                     ? ((g_meas.deadband_pwm_lf + g_meas.deadband_pwm_lr) / 2)
                     : ((g_meas.deadband_pwm_rf + g_meas.deadband_pwm_rr) / 2);
        if (db > 0) {
            gentle_pwm = db + 65;
            if (gentle_pwm < 130) gentle_pwm = 130;
            if (gentle_pwm > 210) gentle_pwm = 210;
        }
    }

    Serial.printf("\n[BACKLASH-%s] Disli Boslugu Testi (Yumusak PWM=%d, ~%.2f V)\n",
                  side_str, gentle_pwm, ((float)gentle_pwm / (float)MAX_TEST_PWM) * g_v_batt);
    Serial.printf("[BACKLASH-%s] %s tekerlegi/cikis milini ELINIZLE SIKICA SABIT TUTUN (donmesin)!\n",
                  side_str, side_str);
    Serial.print("[BACKLASH] Basliyor: 2...");
    if (!waitOrAbortMs(1000)) { Serial.println(); return; }
    Serial.print(" 1...");
    if (!waitOrAbortMs(1000)) { Serial.println(); return; }
    Serial.println(" OLCULUYOR!");

    auto applySide = [is_left](int pwm) {
        if (is_left) setRawMotors(pwm, 0);
        else setRawMotors(0, pwm);
    };
    auto readSide = [is_left]() -> int32_t {
        return is_left ? getEncL() : getEncR();
    };

    // On-oturtma (pre-seat): +pwm ile bir yone daya
    applySide(+gentle_pwm);
    if (!waitOrAbortMs(350)) return;
    applySide(0);
    if (!waitOrAbortMs(150)) return;

    int32_t diffs[6] = {0};
    bool slipped = false;
    for (int cyc = 0; cyc < 3; ++cyc) {
        int32_t t0 = readSide();
        applySide(-gentle_pwm);
        if (!waitOrAbortMs(350)) return;
        applySide(0);
        if (!waitOrAbortMs(150)) return;
        int32_t t1 = readSide();
        diffs[cyc * 2] = abs(t1 - t0);

        applySide(+gentle_pwm);
        if (!waitOrAbortMs(350)) return;
        applySide(0);
        if (!waitOrAbortMs(150)) return;
        int32_t t2 = readSide();
        diffs[cyc * 2 + 1] = abs(t2 - t1);

        if (diffs[cyc * 2] > 60 || diffs[cyc * 2 + 1] > 60) {
            slipped = true;
        }
    }
    stopAllMotors();

    int32_t sum_ticks = 0;
    Serial.print("  6 Yari-Dongu Tikleri: ");
    for (int i = 0; i < 6; ++i) {
        sum_ticks += diffs[i];
        Serial.printf("%ld%s", (long)diffs[i], (i < 5) ? ", " : "\n");
    }

    float avg_ticks = (float)sum_ticks / 6.0f;
    float backlash_deg = (avg_ticks / g_enc_ppr) * 360.0f;

    if (slipped) {
        Serial.println("  [UYARI] Bazi adimlarda >60 tik (>16 deg) olculdu; mil elinizde kaymis olabilir! Daha siki tutup tekrar deneyin.");
    }

    if (is_left) {
        g_meas.has_backlash_l = true;
        g_meas.backlash_l_deg = backlash_deg;
    } else {
        g_meas.has_backlash_r = true;
        g_meas.backlash_r_deg = backlash_deg;
    }

    Serial.printf("[BACKLASH-%s] Ortalama = %.2f tik -> gearbox_backlash_deg = %.2f deg (varsayilan: 1.50 deg)\n\n",
                  side_str, avg_ticks, backlash_deg);
}

void runStepResponseTest() {
    stopAllMotors();
    g_mode = MODE_IDLE;

    const int step_pwm = 550;
    const int SAMPLES = 60; // 60 * 10 ms = 600 ms
    int32_t enc_l[SAMPLES + 1];
    int32_t enc_r[SAMPLES + 1];

    Serial.printf("\n[STEP] Motor Basamak Tepkisi Testi (0 -> %d PWM, 600 ms @ 100 Hz, TEKERLEKLER HAVADA)...\n",
                  step_pwm);
    if (!waitOrAbortMs(300)) return;

    enc_l[0] = getEncL();
    enc_r[0] = getEncR();
    setRawMotors(step_pwm, step_pwm);

    for (int k = 1; k <= SAMPLES; ++k) {
        if (!waitOrAbortMs(10)) return;
        enc_l[k] = getEncL();
        enc_r[k] = getEncR();
    }
    stopAllMotors();

    const float dt = 0.010f;
    const float ticks_to_rads = (2.0f * PI_F) / (g_enc_ppr * dt);
    float wl[SAMPLES];
    float wr[SAMPLES];

    float ss_l = 0.0f, ss_r = 0.0f;
    for (int k = 0; k < SAMPLES; ++k) {
        wl[k] = fabsf((float)(enc_l[k + 1] - enc_l[k])) * ticks_to_rads;
        wr[k] = fabsf((float)(enc_r[k + 1] - enc_r[k])) * ticks_to_rads;
        if (k >= 45) {
            ss_l += wl[k];
            ss_r += wr[k];
        }
    }
    ss_l /= 15.0f;
    ss_r /= 15.0f;

    float lag_l = -1.0f, lag_r = -1.0f;
    float tau_l = -1.0f, tau_r = -1.0f;
    for (int k = 0; k < SAMPLES; ++k) {
        float t_ms = (float)(k + 1) * 10.0f;
        if (lag_l < 0.0f && abs(enc_l[k + 1] - enc_l[0]) >= 2) lag_l = t_ms;
        if (lag_r < 0.0f && abs(enc_r[k + 1] - enc_r[0]) >= 2) lag_r = t_ms;
        if (tau_l < 0.0f && ss_l > 0.5f && wl[k] >= 0.632f * ss_l) tau_l = t_ms;
        if (tau_r < 0.0f && ss_r > 0.5f && wr[k] >= 0.632f * ss_r) tau_r = t_ms;
    }

    g_meas.has_step = true;
    g_meas.lag_l_ms = lag_l;
    g_meas.lag_r_ms = lag_r;
    g_meas.tau_l_ms = tau_l;
    g_meas.tau_r_ms = tau_r;

    Serial.printf("  Sol Motor -> Kararli Hiz = %5.2f rad/s | Ilk Hareket = %.0f ms | %s = %.0f ms\n",
                  ss_l, lag_l, "%63.2 Zaman Sabiti (tau)", tau_l);
    Serial.printf("  Sag Motor -> Kararli Hiz = %5.2f rad/s | Ilk Hareket = %.0f ms | %s = %.0f ms\n\n",
                  ss_r, lag_r, "%63.2 Zaman Sabiti (tau)", tau_r);
}

void printConsolidatedReport() {
    Serial.println("\n================ TOPLU OLCUM RAPORU (robot_config.h / config.py) ================");
    Serial.printf("  V_BATTERY_NOMINAL  : %.2f V\n", g_v_batt);
    Serial.printf("  ENCODER_PPR (4x)   : %.1f (varsayilan: 1320.0)\n", g_enc_ppr);

    if (g_meas.has_static_imu) {
        Serial.printf("  IMU_GYRO_BIAS_X    : %+.3f deg/s\n", g_meas.gyro_bias_x_dps);
        Serial.printf("  GYRO_NOISE_STD     : %.5f rad/s  (varsayilan: 0.00200)\n", g_meas.gyro_noise_std_rads);
        Serial.printf("  ACCEL_NOISE_STD    : %.5f m/s^2  (varsayilan: 0.01200)\n", g_meas.accel_noise_std_mps2);
        Serial.printf("  STATIC_PITCH_MEAN  : %+.2f deg | AccNorm = %.3f m/s^2\n",
                      g_meas.pitch_mean_deg, g_meas.accel_norm_mps2);
    } else {
        Serial.println("  [IMU Sabit Gurultu]: [Olculmedi] -> [n] ile calistirin");
    }

    if (g_meas.has_vib_imu) {
        Serial.printf("  VIB_GYRO_STD       : %.5f rad/s\n", g_meas.vib_gyro_std_rads);
        Serial.printf("  VIB_ACCEL_STD      : %.5f m/s^2\n", g_meas.vib_accel_std_mps2);
    } else {
        Serial.println("  [IMU Titresim]     : [Olculmedi] -> [v] ile calistirin");
    }

    if (g_meas.has_deadband) {
        Serial.printf("  DEADBAND_VOLTS     : %.3f V (PWM L:+%d/-%d, R:+%d/-%d | varsayilan: 0.600 V)\n",
                      g_meas.deadband_volts_avg,
                      g_meas.deadband_pwm_lf, g_meas.deadband_pwm_lr,
                      g_meas.deadband_pwm_rf, g_meas.deadband_pwm_rr);
    } else {
        Serial.println("  DEADBAND_VOLTS     : [Olculmedi] -> [d] ile calistirin");
    }

    if (g_meas.has_speed_ke) {
        Serial.printf("  KE_WHEEL           : %.4f V/(rad/s) (L=%.4f, R=%.4f | varsayilan: 0.3600)\n",
                      g_meas.ke_wheel_avg, g_meas.ke_wheel_l, g_meas.ke_wheel_r);
        Serial.printf("  KE_MOTOR           : %.5f V/(rad/s) (varsayilan: 0.01200)\n",
                      g_meas.ke_wheel_avg / GEAR_RATIO_F);
        Serial.printf("  V_DROP (Surtunme)  : L=%.3f V, R=%.3f V\n", g_meas.v_drop_l, g_meas.v_drop_r);
        Serial.printf("  MOTOR_ASYMMETRY    : %+.4f (%+.2f%%)\n",
                      g_meas.motor_asymmetry, g_meas.motor_asymmetry * 100.0f);
    } else {
        Serial.println("  KE_WHEEL / ASIMETRI: [Olculmedi] -> [w] ile calistirin");
    }

    if (g_meas.has_backlash_l) {
        Serial.printf("  BACKLASH_LEFT      : %.2f deg (varsayilan: 1.50 deg)\n", g_meas.backlash_l_deg);
    } else {
        Serial.println("  BACKLASH_LEFT      : [Olculmedi] -> [g] ile calistirin");
    }

    if (g_meas.has_backlash_r) {
        Serial.printf("  BACKLASH_RIGHT     : %.2f deg (varsayilan: 1.50 deg)\n", g_meas.backlash_r_deg);
    } else {
        Serial.println("  BACKLASH_RIGHT     : [Olculmedi] -> [h] ile calistirin");
    }

    if (g_meas.has_step) {
        Serial.printf("  STEP RESPONSE      : Lag L=%.0f ms R=%.0f ms | tau L=%.0f ms R=%.0f ms\n",
                      g_meas.lag_l_ms, g_meas.lag_r_ms, g_meas.tau_l_ms, g_meas.tau_r_ms);
    } else {
        Serial.println("  STEP RESPONSE      : [Olculmedi] -> [t] ile calistirin");
    }
    Serial.println("=================================================================================\n");
}

// ================================================================================
// MENU VE SERI KOMUT ISLEME
// ================================================================================
void printMenu() {
    Serial.println("\n================================================================");
    Serial.println("YTU CDTP - DONANIM BILESEN VE PARAMETRE OLCUM TESTI (4x = 1320 PPR)");
    Serial.println("================================================================");
    Serial.printf("Aktif Test PWM: %d / %d (%.2f V) | b Modu Yon: %+d\n",
                  g_test_pwm, MAX_TEST_PWM, ((float)g_test_pwm / (float)MAX_TEST_PWM) * g_v_batt, g_balance_sign);
    Serial.println("--- IMU & Enkoder ---");
    Serial.println("  [i] : IMU Canli Izleme (Pitch/Roll/Gyro/Accel)");
    Serial.println("  [c] : IMU Jiroskop Kalibrasyonu (sensoru sabit tutun)");
    Serial.println("  [k] : I2C Veri Yolu Tekrar Tara ve MPU-6050 Baslat");
    Serial.println("  [n] : Sabit IMU Gurultu & Ofset Olcumu (3 sn)");
    Serial.println("  [v] : Motor Acik Titresim IMU Gurultu Olcumu (2.5 sn, havada)");
    Serial.println("  [e] : Enkoder Canli 4x Tick & Tur Izleme");
    Serial.println("  [z] : Enkoder Sayaclarini Sifirla");
    Serial.println("  [p] : Enkoder PPR Hesaplayici (1 / 5 / 10 tur icin)");
    Serial.println("--- Manuel Motor & Denge Tepki ---");
    Serial.println("  [1]/[2] : Sol Motor ILERI / GERI      [3]/[4] : Sag Motor ILERI / GERI");
    Serial.println("  [5]/[6] : Her Iki Motor ILERI / GERI (4 sn sonunda hiz ozeti)");
    Serial.println("  [b] : IMU -> Motor Tepki Modu (havada, +/-36 deg E-Stop)  [f] : b yonu cevir");
    Serial.println("  [+]/[-] : Test PWM +/- 40             [[]/[]] : Ince PWM +/- 10");
    Serial.println("--- Otomatik Parametre Tanimlama ---");
    Serial.println("  [d] : Otomatik Deadband (Kalkis Olu Bolgesi) Olcumu");
    Serial.println("  [w] : 2-Noktali Hiz, KE_WHEEL, V_drop & Asimetri Testi (havada)");
    Serial.println("  [g]/[h] : Sol / Sag Reduktor Disli Boslugu (Backlash) Olcumu");
    Serial.println("  [t] : Motor Basamak Tepkisi (0->550 PWM, gecikme & tau)");
    Serial.println("  [r] : Toplu Olcum Raporunu Yazdir");
    Serial.println("  [Space / s] : ACIL DURDUR (STBY = LOW)");
    Serial.println("  [m] : Bu Menuyu Tekrar Yazdir");
    Serial.println("================================================================\n");
}

void handleSerial() {
    while (Serial.available() > 0) {
        char ch = (char)Serial.read();
        if (ch == '\r' || ch == '\n') continue;

        switch (ch) {
            case 'i':
            case 'I':
                stopAllMotors();
                g_mode = MODE_IMU_STREAM;
                g_last_imu_us = 0;
                Serial.println("[MOD] IMU Canli Izleme Basladi (durdurmak icin Space veya s):");
                break;
            case 'c':
            case 'C':
                stopAllMotors();
                g_mode = MODE_IDLE;
                calibrateGyro(300);
                break;
            case 'k':
            case 'K':
                stopAllMotors();
                g_mode = MODE_IDLE;
                scanI2C();
                initMPU6050();
                break;
            case 'n':
            case 'N':
                runStaticIMUNoiseTest();
                break;
            case 'v':
            case 'V':
                runVibrationIMUNoiseTest();
                break;
            case 'z':
            case 'Z':
                resetEncoders();
                Serial.println("[ENKODER] Sayaclar sifirlandi (Sol=0, Sag=0).");
                break;
            case 'p':
            case 'P':
                printPPRCalculator();
                break;
            case 'd':
            case 'D':
                runDeadbandTest();
                break;
            case 'w':
            case 'W':
                runTwoPointSpeedKeTest();
                break;
            case 'g':
            case 'G':
                runBacklashTest(true);
                break;
            case 'h':
            case 'H':
                runBacklashTest(false);
                break;
            case 't':
            case 'T':
                runStepResponseTest();
                break;
            case 'r':
            case 'R':
                printConsolidatedReport();
                break;
            case '1':
                driveTestMotors(+g_test_pwm, 0, "SOL ILERI");
                break;
            case '2':
                driveTestMotors(-g_test_pwm, 0, "SOL GERI");
                break;
            case '3':
                driveTestMotors(0, +g_test_pwm, "SAG ILERI");
                break;
            case '4':
                driveTestMotors(0, -g_test_pwm, "SAG GERI");
                break;
            case '5':
                driveTestMotors(+g_test_pwm, +g_test_pwm, "IKI MOTOR ILERI");
                break;
            case '6':
                driveTestMotors(-g_test_pwm, -g_test_pwm, "IKI MOTOR GERI");
                break;
            case 'e':
            case 'E':
                stopAllMotors();
                g_mode = MODE_ENCODER_STREAM;
                Serial.println("[MOD] Enkoder 4x Izleme Basladi (tekerlekleri elle cevirin, sifirlamak icin z, cikmak icin Space):");
                break;
            case 'b':
            case 'B':
                stopAllMotors();
                if (!g_mpu_ok) {
                    g_mode = MODE_IDLE;
                    Serial.println("[B-MODU] HATA: MPU-6050 bagli degil!");
                } else {
                    g_fusion_init = false;
                    g_last_imu_us = 0;
                    g_mode = MODE_IMU_MOTOR_TEST;
                    Serial.printf("[B-MODU] IMU -> Motor Tepki Modu AKTIF! Tekerlekler havada olmali. Max PWM=%d, Yon=%+d\n",
                                  g_test_pwm, g_balance_sign);
                    Serial.println("[B-MODU] Durdurmak icin Space/s, yon degistirmek icin f, PWM limiti icin +/- basin.");
                }
                break;
            case 'f':
            case 'F':
                g_balance_sign = -g_balance_sign;
                Serial.printf("[AYAR] b Modu Motor Tepki Yonu: %+d\n", g_balance_sign);
                break;
            case '+':
            case '=':
                g_test_pwm = min(MAX_USER_PWM, g_test_pwm + 40);
                Serial.printf("[AYAR] Test PWM = %d / %d (%.2f V)\n",
                              g_test_pwm, MAX_TEST_PWM, ((float)g_test_pwm / (float)MAX_TEST_PWM) * g_v_batt);
                break;
            case '-':
            case '_':
                g_test_pwm = max(MIN_TEST_PWM, g_test_pwm - 40);
                Serial.printf("[AYAR] Test PWM = %d / %d (%.2f V)\n",
                              g_test_pwm, MAX_TEST_PWM, ((float)g_test_pwm / (float)MAX_TEST_PWM) * g_v_batt);
                break;
            case ']':
                g_test_pwm = min(MAX_USER_PWM, g_test_pwm + 10);
                Serial.printf("[AYAR] Ince Test PWM = %d / %d (%.2f V)\n",
                              g_test_pwm, MAX_TEST_PWM, ((float)g_test_pwm / (float)MAX_TEST_PWM) * g_v_batt);
                break;
            case '[':
                g_test_pwm = max(MIN_TEST_PWM, g_test_pwm - 10);
                Serial.printf("[AYAR] Ince Test PWM = %d / %d (%.2f V)\n",
                              g_test_pwm, MAX_TEST_PWM, ((float)g_test_pwm / (float)MAX_TEST_PWM) * g_v_batt);
                break;
            case ' ':
            case 's':
            case 'S':
                stopAllMotors();
                g_mode = MODE_IDLE;
                Serial.println("[DUR] Tum motorlar durduruldu (STBY = LOW).");
                break;
            case 'm':
            case 'M':
            case '?':
                printMenu();
                break;
            default:
                break;
        }
    }
}

void setup() {
    Serial.begin(115200);
    delay(300);

    pinMode(PIN_STATUS_LED, OUTPUT);
    digitalWrite(PIN_STATUS_LED, LOW);

    // Motor pinleri baslangicta kesinlikle kapali
    pinMode(PIN_TB6612_STBY, OUTPUT);
    pinMode(PIN_MOTOR_L_IN1, OUTPUT);
    pinMode(PIN_MOTOR_L_IN2, OUTPUT);
    pinMode(PIN_MOTOR_R_IN1, OUTPUT);
    pinMode(PIN_MOTOR_R_IN2, OUTPUT);
    pwmInitPin(PIN_MOTOR_L_PWM, PWM_CH_L);
    pwmInitPin(PIN_MOTOR_R_PWM, PWM_CH_R);
    stopAllMotors();

    // 4x Kuadratur Enkoder girisleri ve kesmeleri (esp32/robot ile birebir ayni)
    pinMode(PIN_ENC_L_A, INPUT);
    pinMode(PIN_ENC_L_B, INPUT);
    pinMode(PIN_ENC_R_A, INPUT);
    pinMode(PIN_ENC_R_B, INPUT);

    portENTER_CRITICAL(&g_enc_mux);
    g_prev_ab_l = (uint8_t)((readPinInputFast(PIN_ENC_L_A) << 1) | readPinInputFast(PIN_ENC_L_B));
    g_prev_ab_r = (uint8_t)((readPinInputFast(PIN_ENC_R_A) << 1) | readPinInputFast(PIN_ENC_R_B));
    portEXIT_CRITICAL(&g_enc_mux);

    attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), isrEncL, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_B), isrEncL, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), isrEncR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_B), isrEncR, CHANGE);

    // I2C & MPU-6050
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
