#include "sensor_fusion.h"
#include <math.h>

SensorFusion::SensorFusion(float alpha, float rate_ema_alpha, float min_accel_z_g)
    : alpha_(alpha),
      rate_ema_alpha_(rate_ema_alpha),
      min_accel_z_g_(min_accel_z_g),
      pitch_est_(0.0f),
      filtered_rate_(0.0f),
      gyro_bias_(0.0f),
      initialized_(false) {
}

void SensorFusion::update(float gyro_x_rads,
                          float accel_y_mps2,
                          float accel_z_mps2,
                          float dt,
                          float linear_accel_y_mps2) {
    // İvmeölçerden doğrusal ivme telafili eğim açısı kestirimi (atan2(y_corr, z))
    float ay_corr = accel_y_mps2 - linear_accel_y_mps2 * cosf(pitch_est_);
    float accel_pitch = 0.0f;
    if (fabsf(accel_z_mps2) > min_accel_z_g_) {
        accel_pitch = atan2f(ay_corr, accel_z_mps2);
    }

    if (!initialized_) {
        pitch_est_ = accel_pitch;
        filtered_rate_ = gyro_x_rads;
        gyro_bias_ = 0.0f;
        initialized_ = true;
        return;
    }

    // 2-Durumlu Tamamlayıcı Filtre ([pitch, gyro_bias] + darbe kapısı)
    float unbiased_gyro = gyro_x_rads - gyro_bias_;
    float gyro_pred = pitch_est_ + unbiased_gyro * dt;
    float innov = accel_pitch - gyro_pred;
    float accel_weight = 1.0f - alpha_;
    if (fabsf(unbiased_gyro) > 0.02f || fabsf(linear_accel_y_mps2) > 0.05f) {
        float ratio = fabsf(innov) / 0.025f;
        accel_weight /= (1.0f + ratio * ratio);
    } else {
        gyro_bias_ -= 0.005f * innov * dt;
        if (gyro_bias_ > 0.05f) gyro_bias_ = 0.05f;
        if (gyro_bias_ < -0.05f) gyro_bias_ = -0.05f;
    }
    pitch_est_ = gyro_pred + accel_weight * innov;

    // Jiroskop Açısal Hız Alçak Geçiren Filtre (EMA - 50 Hz Titremeleri Önler)
    filtered_rate_ = (1.0f - rate_ema_alpha_) * filtered_rate_ + rate_ema_alpha_ * unbiased_gyro;
}

void SensorFusion::reset() {
    pitch_est_ = 0.0f;
    filtered_rate_ = 0.0f;
    gyro_bias_ = 0.0f;
    initialized_ = false;
}

