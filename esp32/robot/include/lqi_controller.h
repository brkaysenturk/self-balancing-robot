#ifndef LQI_CONTROLLER_H
#define LQI_CONTROLLER_H

#include "robot_config.h"
#include "types.h"
#include "disturbance_observer.h"
#include <stdbool.h>

/**
 * ================================================================================
 * 5-DURUMLU AYRIK ZAMANLI LQI DENGE VE PI DONUS KONTROLCUSU
 * ================================================================================
 * DARE (Discrete Algebraic Riccati Equation - Trial #145) cozumuyle elde edilen
 * 5 durumlu [pos_err, vel, pitch, pitch_rate, z_int] tam durum geri beslemeli
 * kontrol yasasini, opsiyonel DOB (Trial #115), %85 ters EMK ileri beslemesi,
 * surtunme telafisi ve denge oncelikli diferansiyel PI donus katmaniyla birlestirir.
 *
 * Kaskad PID ile canli darbesiz gecisler icin `syncFromPID()` destekler.
 * ================================================================================
 */

class PIDController;

class LQIController {
public:
    LQIController();

    void compute(float pitch_angle_rad,
                 float filtered_rate_rads,
                 float target_velocity_mps,
                 float desired_v_mps,
                 float turn_command_rads,
                 const OdometryState_t& odometry,
                 float dt,
                 ControllerOutput_t* output,
                 float v_battery_meas = V_BATTERY_NOMINAL);

    void reset();

    // Canli kazanc guncelleme ve okuma (guvenli sinirlarla)
    void setGains(const LQIGains_t& gains);
    LQIGains_t getGains() const { return gains_; }
    void resetGainsToDefaults();

    // Kaskad PID'den darbesiz (bumpless) canli gecis devri
    void syncFromPID(const PIDController& pid);

    void setDobEnabled(bool enabled, float v_raw = 0.0f, float pitch_rate_rads = 0.0f) {
        dob_.setEnabled(enabled, v_raw, pitch_rate_rads);
    }
    bool isDobEnabled() const { return dob_.isEnabled(); }
    const DisturbanceObserver& getDob() const { return dob_; }

    bool isHoldingPosition() const { return is_holding_pos_; }
    float getTargetPos() const { return target_pos_; }
    float getZIntegral() const { return z_integral_; }
    float getHoldBlend() const { return hold_blend_; }
    float getTurnIntegral() const { return turn_integral_; }
    float getTargetYawDiff() const { return target_yaw_diff_; }
    bool wasTurning() const { return was_turning_; }
    int8_t lastTurnSign() const { return last_turn_sign_; }

private:
    float target_pos_;
    float z_integral_;
    float turn_integral_;
    float hold_blend_;
    float target_yaw_diff_;
    bool is_holding_pos_;
    bool last_ref_saturated_;
    bool was_turning_;
    int8_t last_turn_sign_;
    LQIGains_t gains_;
    DisturbanceObserver dob_;

    static float clamp(float val, float min_val, float max_val);
};

#endif // LQI_CONTROLLER_H
