#include "../include/sensor_fusion.h"
#include <math.h>

SensorFusion::SensorFusion(float rate_ema_alpha,
                           float min_accel_z_g,
                           float kf_q_angle,
                           float kf_q_bias,
                           float kf_r_accel,
                           float imu_height_m)
    : rate_ema_alpha_(rate_ema_alpha),
      min_accel_z_g_(min_accel_z_g),
      q_angle_(kf_q_angle),
      q_bias_(kf_q_bias),
      r_accel_(kf_r_accel),
      imu_height_m_(imu_height_m),
      pitch_est_(0.0f),
      filtered_rate_(0.0f),
      gyro_bias_(0.0f),
      prev_unbiased_gyro_(0.0f),
      alpha_est_(0.0f),
      p00_(1.0e-3f),
      p01_(0.0f),
      p10_(0.0f),
      p11_(1.0e-4f),
      initialized_(false) {
}

void SensorFusion::update(float gyro_x_rads,
                          float accel_y_mps2,
                          float accel_z_mps2,
                          float dt,
                          float linear_accel_y_mps2) {
    float unbiased_gyro = gyro_x_rads - gyro_bias_;
    if (initialized_ && dt > 1.0e-4f) {
        float raw_alpha = (unbiased_gyro - prev_unbiased_gyro_) / dt;
        alpha_est_ = 0.90f * alpha_est_ + 0.10f * raw_alpha;
    } else {
        alpha_est_ = 0.0f;
    }
    prev_unbiased_gyro_ = unbiased_gyro;

    // Dogrusal tekerlek ivmesi + IMU kaldirac kolu tegetsel ivme telafisi
    // ESP32 (+pitch = one egim) cercevesinde ileri ivmelenme ay eksenini eksi ceker;
    // bu nedenle linear_accel_y telafisi (+) isaretli eklenir.
    float ay_corr = accel_y_mps2
                    + linear_accel_y_mps2 * cosf(pitch_est_)
                    + imu_height_m_ * alpha_est_;
    float accel_pitch = 0.0f;
    if (fabsf(accel_z_mps2) > min_accel_z_g_) {
        accel_pitch = atan2f(ay_corr, accel_z_mps2);
    }

    if (!initialized_) {
        pitch_est_ = accel_pitch;
        filtered_rate_ = gyro_x_rads;
        gyro_bias_ = 0.0f;
        prev_unbiased_gyro_ = gyro_x_rads;
        alpha_est_ = 0.0f;
        p00_ = 1.0e-3f;
        p01_ = 0.0f;
        p10_ = 0.0f;
        p11_ = 1.0e-4f;
        initialized_ = true;
        return;
    }

    // 1. Durum ve Kovaryans Onkestirimi (2-Durumlu Kalman: [pitch, gyro_bias])
    float pitch_pred = pitch_est_ + unbiased_gyro * dt;
    float dt_scale = dt / 0.01f;
    float p00_pred = p00_ - dt * (p01_ + p10_) + dt * dt * p11_ + q_angle_ * dt_scale;
    float p01_pred = p01_ - dt * p11_;
    float p10_pred = p10_ - dt * p11_;
    float p11_pred = p11_ + q_bias_ * dt_scale;

    // 2. Adaptif Olcum Varyansi (Darbe ve Yuksek Ivme Kapisi, ust tavanli)
    float innov = accel_pitch - pitch_pred;
    float innov_ratio = innov / 0.030f;
    float innov_term = innov_ratio * innov_ratio;
    if (innov_term > 25.0f) {
        innov_term = 25.0f;
    }
    float accel_ratio = linear_accel_y_mps2 / 0.25f;
    float r_eff = r_accel_ * (1.0f + accel_ratio * accel_ratio + innov_term);

    // 3. Kalman Kazanci ve Durum/Kovaryans Guncellemesi
    float s = p00_pred + r_eff;
    float k0 = p00_pred / s;
    float k1 = p10_pred / s;

    pitch_est_ = pitch_pred + k0 * innov;
    gyro_bias_ = gyro_bias_ + k1 * innov;
    if (gyro_bias_ > 0.05f) gyro_bias_ = 0.05f;
    if (gyro_bias_ < -0.05f) gyro_bias_ = -0.05f;

    p00_ = (1.0f - k0) * p00_pred;
    p01_ = (1.0f - k0) * p01_pred;
    p10_ = p10_pred - k1 * p00_pred;
    p11_ = p11_pred - k1 * p01_pred;
    if (p00_ < 1.0e-9f) p00_ = 1.0e-9f;
    if (p11_ < 1.0e-9f) p11_ = 1.0e-9f;

    // 4. Jiroskop Acisal Hiz Alcak Geciren Filtre (50 Hz titremeyi bastirir)
    float corr_gyro = gyro_x_rads - gyro_bias_;
    filtered_rate_ = (1.0f - rate_ema_alpha_) * filtered_rate_ + rate_ema_alpha_ * corr_gyro;
}

void SensorFusion::reset() {
    pitch_est_ = 0.0f;
    filtered_rate_ = 0.0f;
    gyro_bias_ = 0.0f;
    prev_unbiased_gyro_ = 0.0f;
    alpha_est_ = 0.0f;
    p00_ = 1.0e-3f;
    p01_ = 0.0f;
    p10_ = 0.0f;
    p11_ = 1.0e-4f;
    initialized_ = false;
}
