#include <Arduino.h>
#include <Wire.h>
#include <math.h>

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
static constexpr int PWM_RES_BITS    = 8;
static constexpr int PWM_CH_L        = 0;
static constexpr int PWM_CH_R        = 1;

static constexpr int PIN_ENC_L_A     = 34;
static constexpr int PIN_ENC_L_B     = 35;
static constexpr int PIN_ENC_R_A     = 36;
static constexpr int PIN_ENC_R_B     = 39;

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
static constexpr float GRAVITY_MSS  = 9.80665f;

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

float g_gyro_bias[3] = {0.0f, 0.0f, 0.0f};
float g_pitch_deg = 0.0f;
float g_roll_deg = 0.0f;
float g_gx_dps = 0.0f;
bool g_fusion_init = false;
uint32_t g_last_imu_us = 0;

int g_test_pwm = 90; // Guvenli baslangic PWM (~%35 guc)
int g_balance_sign = 1; // b modu IMU -> motor tepki yonu (+1 / -1)
static constexpr float BALANCE_DEADZONE_DEG = 2.0f;
static constexpr float BALANCE_ESTOP_DEG    = 36.0f;

int g_cmd_l = 0;
int g_cmd_r = 0;
uint32_t g_motor_timeout_ms = 0;
static constexpr uint32_t MOTOR_AUTO_STOP_MS = 4000; // 4 sn sonra emniyet durdurmasi

volatile int32_t g_enc_l = 0;
volatile int32_t g_enc_r = 0;

void IRAM_ATTR isrEncL() {
    if (digitalRead(PIN_ENC_L_B) == HIGH) {
        g_enc_l = g_enc_l + 1;
    } else {
        g_enc_l = g_enc_l - 1;
    }
}

void IRAM_ATTR isrEncR() {
    if (digitalRead(PIN_ENC_R_B) == HIGH) {
        g_enc_r = g_enc_r - 1;
    } else {
        g_enc_r = g_enc_r + 1;
    }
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
// MOTOR SURUCU FONKSIYONLARI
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
    if (speed > 255) speed = 255;
    if (speed < -255) speed = -255;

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

void driveTestMotors(int left_pwm, int right_pwm, const char* label) {
    g_mode = MODE_IDLE;
    g_cmd_l = left_pwm;
    g_cmd_r = right_pwm;
    g_motor_timeout_ms = millis();

    digitalWrite(PIN_TB6612_STBY, HIGH);
    applyMotor(PIN_MOTOR_L_IN1, PIN_MOTOR_L_IN2, PIN_MOTOR_L_PWM, PWM_CH_L, left_pwm);
    applyMotor(PIN_MOTOR_R_IN1, PIN_MOTOR_R_IN2, PIN_MOTOR_R_PWM, PWM_CH_R, right_pwm);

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

bool updateIMU(float* ax_out,
               float* ay_out,
               float* az_out,
               float* gx_out,
               float* gy_out,
               float* gz_out) {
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

    float ax = ((float)raw_ax / 16384.0f) * GRAVITY_MSS;
    float ay = ((float)raw_ay / 16384.0f) * GRAVITY_MSS;
    float az = ((float)raw_az / 16384.0f) * GRAVITY_MSS;

    float gx_dps = ((float)raw_gx / 131.0f) - g_gyro_bias[0];
    float gy_dps = ((float)raw_gy / 131.0f) - g_gyro_bias[1];
    float gz_dps = ((float)raw_gz / 131.0f) - g_gyro_bias[2];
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
// MENU VE SERI KOMUT ISLEME
// ================================================================================
void printMenu() {
    Serial.println("\n================================================================");
    Serial.println("YTU CDTP - DONANIM BILESEN TESTI (IMU + TB6612 + MOTOR + ENKODER)");
    Serial.println("================================================================");
    Serial.printf("Aktif Test PWM Gucu: %d / 255 | b Modu Yon: %+d\n", g_test_pwm, g_balance_sign);
    Serial.println("  [i] : IMU Canli Izleme (Pitch/Roll/Gyro/Accel)");
    Serial.println("  [c] : IMU Jiroskop Kalibrasyonu (sensoru sabit tutun)");
    Serial.println("  [k] : I2C Veri Yolu Tekrar Tara ve MPU-6050 Baslat");
    Serial.println("  [1] : Sol Motor ILERI");
    Serial.println("  [2] : Sol Motor GERI");
    Serial.println("  [3] : Sag Motor ILERI");
    Serial.println("  [4] : Sag Motor GERI");
    Serial.println("  [5] : Her Iki Motor ILERI");
    Serial.println("  [6] : Her Iki Motor GERI");
    Serial.println("  [e] : Enkoder Canli Tick & Yon Izleme");
    Serial.println("  [b] : IMU -> Motor Tepki Modu (Tekerlekler havada, +/-36 deg E-Stop)");
    Serial.println("  [f] : b Modu Motor Tepki Yonunu Ters Cevir (+1 / -1)");
    Serial.println("  [+] / [-] : Test PWM Gucunu Artir / Azalt (+/- 20)");
    Serial.println("  [Space / s] : TUM MOTORLARI DURDUR (STBY = LOW)");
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
                Serial.println("[MOD] Enkoder Izleme Basladi (tekerlekleri elle cevirin, cikmak icin Space):");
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
                g_test_pwm = min(220, g_test_pwm + 20);
                Serial.printf("[AYAR] Test PWM = %d / 255\n", g_test_pwm);
                break;
            case '-':
            case '_':
                g_test_pwm = max(40, g_test_pwm - 20);
                Serial.printf("[AYAR] Test PWM = %d / 255\n", g_test_pwm);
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

    // Enkoder girisleri
    pinMode(PIN_ENC_L_A, INPUT);
    pinMode(PIN_ENC_L_B, INPUT);
    pinMode(PIN_ENC_R_A, INPUT);
    pinMode(PIN_ENC_R_B, INPUT);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), isrEncL, RISING);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), isrEncR, RISING);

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

    // Manuel motor testinde (MODE_IDLE) 4 sn otomatik emniyet zaman asimi ve enkoder raporu
    if (g_mode == MODE_IDLE && (g_cmd_l != 0 || g_cmd_r != 0)) {
        static uint32_t last_mot_log = 0;
        if (now - last_mot_log >= 250) {
            last_mot_log = now;
            Serial.printf("[MOTOR-DURUM] EncL=%ld | EncR=%ld\n", (long)g_enc_l, (long)g_enc_r);
        }
        if (now - g_motor_timeout_ms >= MOTOR_AUTO_STOP_MS) {
            stopAllMotors();
            Serial.println("[MOTOR] 4 saniye doldu, otomatik guvenlik durusu yapildi (STBY = LOW).");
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
            Serial.printf("[ENKODER] Sol Ticks: %+ld | Sag Ticks: %+ld\n",
                          (long)g_enc_l, (long)g_enc_r);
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
                    float raw = (float)g_balance_sign * (6.0f * g_pitch_deg + 0.15f * g_gx_dps);
                    pwm = (int)roundf(raw);
                    if (pwm > g_test_pwm) pwm = g_test_pwm;
                    if (pwm < -g_test_pwm) pwm = -g_test_pwm;
                }

                g_cmd_l = pwm;
                g_cmd_r = pwm;
                digitalWrite(PIN_TB6612_STBY, HIGH);
                applyMotor(PIN_MOTOR_L_IN1, PIN_MOTOR_L_IN2, PIN_MOTOR_L_PWM, PWM_CH_L, pwm);
                applyMotor(PIN_MOTOR_R_IN1, PIN_MOTOR_R_IN2, PIN_MOTOR_R_PWM, PWM_CH_R, pwm);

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
