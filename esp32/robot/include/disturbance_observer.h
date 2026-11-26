#ifndef DISTURBANCE_OBSERVER_H
#define DISTURBANCE_OBSERVER_H

#include "robot_config.h"
#include <stdbool.h>

/**
 * ================================================================================
 * PAYLASILAN ACISAL-MOMENTUM BOZUCU GOZLEMLEYICISI (DISTURBANCE OBSERVER - DOB)
 * ================================================================================
 * Tekerlek zemin temas noktasi etrafindaki acisal momentum korunumu uzerinden:
 *   d_t(c_v * v + c_w * theta_dot_fwd) = theta_fwd + d_theta
 *   - Kalici IMU montaj ofseti,
 *   - Ilac kutusu yuk / CoM kaymasi,
 *   - Yavas dis bozucu kuvvetler (zemin egimi/surtunme farki)
 * turev almaksizin (gyro gurultusunu buyutmeden) 1. derece Q-filtre + 1. derece
 * momentum gozlemleyicisi (kaskad 2. derece) ve slew-rate sinirli esdeger egim
 * ofseti (radyan) olarak kestirilir.
 *
 * Donanim eksen kurali (+pitch_angle = one egilme, +v = ileri):
 *   d_theta_hat isareti dogrudan (pitch_angle + d_theta_hat) toplanacak sekildedir.
 * ================================================================================
 */

class DisturbanceObserver {
public:
    DisturbanceObserver();

    void reset();
    void setEnabled(bool enabled, float v_raw = 0.0f, float pitch_rate_rads = 0.0f);
    void syncFrom(const DisturbanceObserver& other);

    float update(float v_raw, float pitch_angle_rad, float pitch_rate_rads, float dt);

    bool isEnabled() const { return enabled_; }
    float getEstimateRad() const { return d_theta_hat_; }

private:
    bool enabled_;
    bool initialized_;
    float v_ema_;
    float z_dob_;
    float d_theta_hat_;

    static float clamp(float val, float min_val, float max_val);
};

#endif // DISTURBANCE_OBSERVER_H
