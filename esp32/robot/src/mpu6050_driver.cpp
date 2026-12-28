#include "../include/mpu6050_driver.h"
#include <math.h>

// MPU-6050 Dahili Register Haritasi
#define MPU_REG_CONFIG          0x1A
#define MPU_REG_GYRO_CONFIG     0x1B
#define MPU_REG_ACCEL_CONFIG    0x1C
#define MPU_REG_ACCEL_XOUT_H    0x3B
#define MPU_REG_PWR_MGMT_1      0x6B
#define MPU_REG_WHO_AM_I        0x75

#define DEG_TO_RAD_F            0.0174532925f
#define GRAVITY_MSS             9.80665f

MPU6050Driver::MPU6050Driver(uint8_t i2c_addr)
    : addr_(i2c_addr),
      gyro_x_bias_(0.0f),
      is_calibrated_(false) {
}

bool MPU6050Driver::begin(int sda_pin, int scl_pin, uint32_t frequency) {
    Wire.begin(sda_pin, scl_pin, frequency);
    Wire.setTimeOut(I2C_TIMEOUT_MS);
    delay(50);

    // 1. Cihaz ID kontrolu (orijinal 0x68 + klon MPU6050/MPU6500 varyantlari 0x70/0x72)
    uint8_t who_am_i = 0;
    if (!readRegisters(MPU_REG_WHO_AM_I, &who_am_i, 1) ||
        (who_am_i != 0x68 && who_am_i != 0x70 && who_am_i != 0x72)) {
        Serial.printf("[MPU6050] Hata! Cihaz bulunamadi veya ID gecersiz: 0x%02X (Beklenen: 0x68/0x70/0x72)\n", who_am_i);
        return false;
    }

    // 2. Temiz soft reset ve uyku modundan cikar (X-ekseni gyro PLL referansi)
    if (!writeRegister(MPU_REG_PWR_MGMT_1, 0x80)) {
        Serial.println("[MPU6050] Hata! Soft reset yazilamadi.");
        return false;
    }
    delay(50);
    if (!writeRegister(MPU_REG_PWR_MGMT_1, 0x01)) {
        Serial.println("[MPU6050] Hata! PWR_MGMT_1 PLL ayari yazilamadi.");
        return false;
    }
    delay(50);

    // 3. Dahili Alcak Geciren Filtre (DLPF) Ayari: 42 Hz Bant Genisligi
    // 100 Hz ornekleme icin Nyquist frekansinin (50 Hz) altinda sekerlemeyi (aliasing) engeller
    if (!writeRegister(MPU_REG_CONFIG, 0x03)) {
        Serial.println("[MPU6050] Hata! DLPF register yazilamadi.");
        return false;
    }

    // 4. Jiroskop Olcek Araligi: +/- 250 deg/s (Hassasiyet: 131.0 LSB / (deg/s))
    if (!writeRegister(MPU_REG_GYRO_CONFIG, 0x00)) {
        Serial.println("[MPU6050] Hata! GYRO_CONFIG register yazilamadi.");
        return false;
    }

    // 5. Ivmeolcer Olcek Araligi: +/- 2g (Hassasiyet: 16384.0 LSB / g)
    if (!writeRegister(MPU_REG_ACCEL_CONFIG, 0x00)) {
        Serial.println("[MPU6050] Hata! ACCEL_CONFIG register yazilamadi.");
        return false;
    }

    // 6. DLPF hatti oturmasi icin 5 isinma okumasi (atilir)
    uint8_t warmup[14];
    for (uint8_t i = 0; i < 5; ++i) {
        readRegisters(MPU_REG_ACCEL_XOUT_H, warmup, 14);
        delay(4);
    }

    Serial.println("[MPU6050] Basariyla baslatildi (400 kHz, soft reset, 42 Hz DLPF, +/-250 deg/s, +/-2g)");
    return true;
}

bool MPU6050Driver::calibrateGyro(uint16_t samples, uint32_t max_wait_ms) {
    if (samples == 0) {
        samples = 1;
    }
    Serial.printf("[MPU6050] Hareketsizlik dogrulamali jiroskop kalibrasyonu basliyor (%u ornek, maks %lu ms)...\n",
                  (unsigned)samples, (unsigned long)max_wait_ms);

    const int32_t max_spread_lsb = (int32_t)lroundf(GYRO_CAL_MAX_SPREAD_DPS * 131.0f);
    const uint32_t start_ms = millis();
    float sum_gx = 0.0f;
    uint16_t ok_count = 0;
    int16_t min_gx = 32767;
    int16_t max_gx = -32768;
    uint16_t motion_rejects = 0;
    uint8_t consec_i2c_fails = 0;
    uint8_t buffer[14];

    while (true) {
        if (readRegisters(MPU_REG_ACCEL_XOUT_H, buffer, 14)) {
            consec_i2c_fails = 0;
            const int16_t raw_gx = (int16_t)((buffer[8] << 8) | buffer[9]);
            if (raw_gx < min_gx) min_gx = raw_gx;
            if (raw_gx > max_gx) max_gx = raw_gx;
            sum_gx += (float)raw_gx;
            ok_count++;

            // Erken hareket reddi: pencere ici tepe-tepe dalgalanma esigi asildiysa sifirla
            if (((int32_t)max_gx - (int32_t)min_gx) > max_spread_lsb) {
                ok_count = 0;
                sum_gx = 0.0f;
                min_gx = 32767;
                max_gx = -32768;
                motion_rejects++;
            } else if (ok_count >= samples) {
                const float bias_dps = (sum_gx / (float)ok_count) / 131.0f;
                const float spread_dps = (float)((int32_t)max_gx - (int32_t)min_gx) / 131.0f;
                if (fabsf(bias_dps) <= GYRO_CAL_MAX_BIAS_DPS) {
                    gyro_x_bias_ = bias_dps * DEG_TO_RAD_F;
                    is_calibrated_ = true;
                    Serial.printf("[MPU6050] Kalibrasyon tamam (%u ornek, yayilim: %.2f deg/s, ret: %u)! X-Ofset: %.4f rad/s (%.2f deg/s)\n",
                                  (unsigned)ok_count, spread_dps, (unsigned)motion_rejects,
                                  gyro_x_bias_, bias_dps);
                    return true;
                }
                // Sabit fakat asiri donus / ofset: pencereyi reddet ve yeniden dene
                ok_count = 0;
                sum_gx = 0.0f;
                min_gx = 32767;
                max_gx = -32768;
                motion_rejects++;
            }
        } else {
            consec_i2c_fails++;
            if (consec_i2c_fails >= 10) {
                Serial.println("[MPU6050] UYARI: Ardisik I2C hatasi nedeniyle kalibrasyon iptal edildi; mevcut ofset korundu.");
                return false;
            }
        }

        if ((uint32_t)(millis() - start_ms) >= max_wait_ms) {
            break;
        }
        delay(GYRO_CAL_SAMPLE_DELAY_MS);
    }

    Serial.printf("[MPU6050] UYARI: Kalibrasyon zaman asimi (%lu ms, ret: %u); mevcut ofset korundu (kalibre=%d).\n",
                  (unsigned long)max_wait_ms, (unsigned)motion_rejects, is_calibrated_ ? 1 : 0);
    return false;
}

bool MPU6050Driver::readSensor(IMUState_t* imu_state) {
    if (!imu_state) return false;

    uint8_t buffer[14];
    if (!readRegisters(MPU_REG_ACCEL_XOUT_H, buffer, 14)) {
        imu_state->imu_healthy = false;
        return false;
    }

    // int16_t donusumleri (Big-endian)
    int16_t raw_ax = (int16_t)((buffer[0] << 8) | buffer[1]);
    (void)raw_ax;
    int16_t raw_ay = (int16_t)((buffer[2] << 8) | buffer[3]);
    int16_t raw_az = (int16_t)((buffer[4] << 8) | buffer[5]);
    // buffer[6..7] Sicaklik
    int16_t raw_gx = (int16_t)((buffer[8] << 8) | buffer[9]);

    // Ivmeolcer donusumu: +/- 2g olcek (16384 LSB/g) -> m/s^2 (IMU_PITCH_SIGN / IMU_Z_SIGN polariteli)
    imu_state->raw_ay_mps2 = (((float)raw_ay / 16384.0f) * GRAVITY_MSS) * IMU_PITCH_SIGN;
    imu_state->raw_az_mps2 = (((float)raw_az / 16384.0f) * GRAVITY_MSS) * IMU_Z_SIGN;

    // Jiroskop donusumu: +/- 250 deg/s (131 LSB / deg/s) -> rad/s
    float gx_rads = ((float)raw_gx / 131.0f) * DEG_TO_RAD_F;
    imu_state->raw_gx_rads = (gx_rads - gyro_x_bias_) * IMU_GYRO_SIGN; // Ofset & polarite duzeltmesi

    imu_state->imu_healthy = true;
    return true;
}

bool MPU6050Driver::writeRegister(uint8_t reg, uint8_t data) {
    Wire.beginTransmission(addr_);
    Wire.write(reg);
    Wire.write(data);
    return (Wire.endTransmission() == 0);
}

bool MPU6050Driver::readRegisters(uint8_t reg, uint8_t* buffer, size_t length) {
    Wire.beginTransmission(addr_);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) {
        return false;
    }
    size_t count = Wire.requestFrom((int)addr_, (int)length);
    if (count != length) {
        return false;
    }
    for (size_t i = 0; i < length; ++i) {
        buffer[i] = Wire.read();
    }
    return true;
}

