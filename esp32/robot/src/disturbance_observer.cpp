#include "../include/disturbance_observer.h"

float DisturbanceObserver::clamp(float val, float min_val, float max_val) {
    if (val < min_val) return min_val;
    if (val > max_val) return max_val;
    return val;
}

DisturbanceObserver::DisturbanceObserver()
    : enabled_(ENABLE_DOB_DEFAULT),
      initialized_(false),
      v_ema_(0.0f),
      z_dob_(0.0f),
      d_theta_hat_(0.0f) {
}

void DisturbanceObserver::reset() {
    initialized_ = false;
    v_ema_ = 0.0f;
    z_dob_ = 0.0f;
    d_theta_hat_ = 0.0f;
}

void DisturbanceObserver::setEnabled(bool enabled, float v_raw, float pitch_rate_rads) {
    if (enabled && !enabled_) {
        v_ema_ = v_raw;
        float p_mom = (DOB_C_V * v_ema_) + (DOB_C_W * pitch_rate_rads);
        z_dob_ = -DOB_OMEGA * p_mom;
        d_theta_hat_ = 0.0f;
        initialized_ = true;
    } else if (!enabled) {
        v_ema_ = 0.0f;
        z_dob_ = 0.0f;
        d_theta_hat_ = 0.0f;
        initialized_ = false;
    }
    enabled_ = enabled;
}

void DisturbanceObserver::syncFrom(const DisturbanceObserver& other) {
    enabled_ = other.enabled_;
    initialized_ = other.initialized_;
    v_ema_ = other.v_ema_;
    z_dob_ = other.z_dob_;
    d_theta_hat_ = other.d_theta_hat_;
}

float DisturbanceObserver::update(float v_raw, float pitch_angle_rad, float pitch_rate_rads, float dt) {
    if (!enabled_) {
        d_theta_hat_ = 0.0f;
        return 0.0f;
    }

    // ESP32 dogal ileri-pozitif cercevesinde theta_fwd = +pitch_angle_rad,
    // theta_dot_fwd = +pitch_rate_rads oldugu icin dogrudan kullanilir.
    float p_mom = 0.0f;
    if (!initialized_) {
        v_ema_ = v_raw;
        p_mom = (DOB_C_V * v_ema_) + (DOB_C_W * pitch_rate_rads);
        z_dob_ = -DOB_OMEGA * p_mom;
        initialized_ = true;
    } else {
        v_ema_ = (1.0f - RATE_EMA_ALPHA) * v_ema_ + RATE_EMA_ALPHA * v_raw;
        p_mom = (DOB_C_V * v_ema_) + (DOB_C_W * pitch_rate_rads);
    }

    const float d_unclamped = z_dob_ + DOB_OMEGA * p_mom;
    const float d_raw = clamp(d_unclamped, -DOB_MAX_ANGLE_RAD, DOB_MAX_ANGLE_RAD);
    if (d_raw != d_unclamped) {
        // Doyum aninda gozlemleyici durumunun sinirsiz sarmalanmasini (windup) onle
        z_dob_ = d_raw - DOB_OMEGA * p_mom;
    }
    z_dob_ -= DOB_OMEGA * (d_raw + pitch_angle_rad) * dt;

    const float q_alpha = clamp(DOB_Q_OMEGA * dt, 0.0f, 1.0f);
    const float max_step = DOB_MAX_SLEW_RAD_S * dt;
    const float delta = clamp(q_alpha * (d_raw - d_theta_hat_), -max_step, max_step);
    d_theta_hat_ = clamp(d_theta_hat_ + delta, -DOB_MAX_ANGLE_RAD, DOB_MAX_ANGLE_RAD);
    return d_theta_hat_;
}
