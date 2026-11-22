#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include "robot_config.h"
#include "types.h"
#include <stdbool.h>

/**
 * ================================================================================
 * KASKAD GERILIM/PWM PID VE PI DONUS KONTROLCUSU
 * ================================================================================
 * - Ic Dongu: 100 Hz Govde Acisi PD Denge Denetleyicisi
 * - Dis Dongu: Histerezisli Konum/Hiz Kaskadi + IMU Ofset/Hiz Trim Integrali
 * - Geri Beslemeli Donus: Enkoder diferansiyel hiz farkli PI denetimi
 * - Ileri Besleme: %85 Motor Ters EMK, Kalkis Surtunme Telafisi ve V_bat Olcekleme
 * ================================================================================
 */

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

    bool isHoldingPosition() const { return is_holding_pos_; }
    float getTargetPitch() const { return target_pitch_; }
    float getPitchTrim() const { return pitch_trim_; }

private:
    float target_pos_;
    float pos_integral_;
    float pitch_trim_;
    float turn_integral_;
    float target_pitch_;
    float hold_blend_;
    bool is_holding_pos_;

    static float clamp(float val, float min_val, float max_val);
};

#endif // PID_CONTROLLER_H
