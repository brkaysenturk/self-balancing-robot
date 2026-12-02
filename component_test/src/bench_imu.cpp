#include "bench_imu.h"
#include "bench_config.h"
#include <Wire.h>
#include <math.h>

static bool mpuWriteReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(g_mpu_addr);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission() == 0;
}

static bool mpuReadRegs(uint8_t reg, uint8_t* buf, size_t len) {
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

void calibrateGyro(int samples) {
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
