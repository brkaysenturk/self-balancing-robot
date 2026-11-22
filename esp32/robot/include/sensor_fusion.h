#ifndef SENSOR_FUSION_H
#define SENSOR_FUSION_H

#include "robot_config.h"
#include <stdbool.h>

/**
 * ================================================================================
 * 2-DURUMLU [PITCH, GYRO_BIAS] KALMAN FILTRESI VE SENSOR FUZYONU
 * ================================================================================
 * MPU-6050 jiroskop ve ivmeolcer verilerini dogrusal tekerlek ivmesi + IMU kaldirac
 * kolu telafisi ve adaptif olcum gurultusuyle birlestirerek egim acisini ve
 * EMA filtreli acisal hizi deterministik kestirir.
 * ================================================================================
 */

class SensorFusion {
public:
    SensorFusion(float alpha = FUSION_ALPHA,
                 float rate_ema_alpha = RATE_EMA_ALPHA,
                 float min_accel_z_g = MIN_ACCEL_Z_G,
                 float kf_q_angle = KF_Q_ANGLE,
                 float kf_q_bias = KF_Q_BIAS,
                 float kf_r_accel = KF_R_ACCEL,
                 float imu_height_m = IMU_HEIGHT_M);

    // Yeni sensor verisiyle Kalman filtresini gunceller
    void update(float gyro_x_rads,
                float accel_y_mps2,
                float accel_z_mps2,
                float dt,
                float linear_accel_y_mps2 = 0.0f);

    float getPitchRad() const { return pitch_est_; }
    float getPitchDeg() const { return pitch_est_ * 57.2957795f; }
    float getFilteredRateRadS() const { return filtered_rate_; }
    float getGyroBiasRadS() const { return gyro_bias_; }
    bool isInitialized() const { return initialized_; }

    void reset();

private:
    float alpha_;
    float rate_ema_alpha_;
    float min_accel_z_g_;
    float q_angle_;
    float q_bias_;
    float r_accel_;
    float imu_height_m_;

    float pitch_est_;
    float filtered_rate_;
    float gyro_bias_;
    float prev_unbiased_gyro_;
    float alpha_est_;
    float p00_;
    float p01_;
    float p10_;
    float p11_;
    bool initialized_;
};

#endif // SENSOR_FUSION_H
