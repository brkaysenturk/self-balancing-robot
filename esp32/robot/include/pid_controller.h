#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include "robot_config.h"
#include "types.h"
#include "disturbance_observer.h"
#include <stdbool.h>

/**
 * ================================================================================
 * KASKAD GERILIM/PWM PID VE PI DONUS KONTROLCUSU
 * ================================================================================
 * - Ic Dongu: 100 Hz Govde Acisi PD Denge Denetleyicisi (Optuna Trial #154)
 * - Dis Dongu: Histerezisli Konum/Hiz Kaskadi + IMU Ofset/Hiz Trim Integrali
 * - Opsiyonel DOB: Acisal-Momentum Bozucu Gozlemleyicisi (Trial #115, Varsayilan Kapali)
 * - Geri Beslemeli Donus: Enkoder diferansiyel hiz farkli PI denetimi
 * - Ileri Besleme: %85 Motor Ters EMK, Kalkis Surtunme Telafisi ve V_bat Olcekleme
 * ================================================================================
 */

class LQIController;

class PIDController {
public:
    PIDController();

    // 100 Hz cevrimde gerilim ve PWM ciktilarini hesaplar
    void compute(float pitch_angle_rad,
                 float filtered_rate_rads,
                 float target_velocity_mps,
                 float desired_v_mps,
                 float turn_command_rads,
                 const OdometryState_t& odometry,
                 float dt,
                 ControllerOutput_t* output,
                 float v_battery_meas = V_BATTERY_NOMINAL);

    // Kontrolcu durumunu, integralleri ve konum kilidini sifirla
    void reset();

    // Canli kazanc guncelleme ve okuma (guvenli sinirlarla)
    void setGains(const PIDGains_t& gains);
    PIDGains_t getGains() const { return gains_; }
    void resetGainsToDefaults();

    // 5-durumlu LQI'den darbesiz (bumpless) canli gecis devri
    void syncFromLQI(const LQIController& lqi);

    void setDobEnabled(bool enabled, float v_raw = 0.0f, float pitch_rate_rads = 0.0f) {
        dob_.setEnabled(enabled, v_raw, pitch_rate_rads);
    }
    bool isDobEnabled() const { return dob_.isEnabled(); }
    const DisturbanceObserver& getDob() const { return dob_; }

    bool isHoldingPosition() const { return is_holding_pos_; }
    float getTargetPos() const { return target_pos_; }
    float getTargetPitch() const { return target_pitch_; }
    float getPitchTrim() const { return pitch_trim_; }
    float getHoldBlend() const { return hold_blend_; }
    float getTurnIntegral() const { return turn_integral_; }
    float getTargetYawDiff() const { return target_yaw_diff_; }
    bool wasTurning() const { return was_turning_; }
    int8_t lastTurnSign() const { return last_turn_sign_; }

private:
    float target_pos_;
    float pitch_trim_;
    float turn_integral_;
    float target_pitch_;
    float hold_blend_;
    float target_yaw_diff_;
    bool is_holding_pos_;
    bool was_turning_;
    int8_t last_turn_sign_;
    PIDGains_t gains_;
    DisturbanceObserver dob_;

    static float clamp(float val, float min_val, float max_val);
};

#endif // PID_CONTROLLER_H
