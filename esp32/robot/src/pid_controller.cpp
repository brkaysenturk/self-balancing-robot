#include "../include/pid_controller.h"
#include "../include/lqi_controller.h"
#include "../include/drive_base_helper.h"
#include <math.h>

float PIDController::clamp(float val, float min_val, float max_val) {
    return driveClamp(val, min_val, max_val);
}

PIDController::PIDController()
    : target_pos_(0.0f),
      pitch_trim_(0.0f),
      turn_integral_(0.0f),
      target_pitch_(0.0f),
      hold_blend_(1.0f),
      target_yaw_diff_(0.0f),
      is_holding_pos_(true),
      was_turning_(false),
      last_turn_sign_(0),
      gains_{KP_VOLT, KD_VOLT, KP_POS, KV_VEL, KP_VEL_DRIVE, KI_VEL_TRIM},
      dob_() {
}

void PIDController::setGains(const PIDGains_t& gains) {
    if (isfinite(gains.kp_volt))      gains_.kp_volt = clamp(gains.kp_volt, 0.0f, 150.0f);
    if (isfinite(gains.kd_volt))      gains_.kd_volt = clamp(gains.kd_volt, 0.0f, 15.0f);
    if (isfinite(gains.kp_pos))       gains_.kp_pos = clamp(gains.kp_pos, 0.0f, 5.0f);
    if (isfinite(gains.kv_vel))       gains_.kv_vel = clamp(gains.kv_vel, 0.0f, 5.0f);
    if (isfinite(gains.kp_vel_drive)) gains_.kp_vel_drive = clamp(gains.kp_vel_drive, 0.0f, 5.0f);
    if (isfinite(gains.ki_vel_trim))  gains_.ki_vel_trim = clamp(gains.ki_vel_trim, 0.0f, 2.0f);
}

void PIDController::resetGainsToDefaults() {
    gains_ = {KP_VOLT, KD_VOLT, KP_POS, KV_VEL, KP_VEL_DRIVE, KI_VEL_TRIM};
}

void PIDController::reset() {
    target_pos_ = 0.0f;
    pitch_trim_ = 0.0f;
    turn_integral_ = 0.0f;
    target_pitch_ = 0.0f;
    hold_blend_ = 1.0f;
    target_yaw_diff_ = 0.0f;
    is_holding_pos_ = true;
    was_turning_ = false;
    last_turn_sign_ = 0;
    dob_.reset();
}

void PIDController::syncFromLQI(const LQIController& lqi) {
    target_pos_ = lqi.getTargetPos();
    is_holding_pos_ = lqi.isHoldingPosition();
    hold_blend_ = lqi.getHoldBlend();
    turn_integral_ = lqi.getTurnIntegral();
    target_yaw_diff_ = lqi.getTargetYawDiff();
    was_turning_ = lqi.wasTurning();
    last_turn_sign_ = lqi.lastTurnSign();

    // LQI +k_i*z_int voltaji, k_theta*pitch_trim_ esdegerine karsilik gelir
    const LQIGains_t lg = lqi.getGains();
    const float eq_trim = (-lg.k_i * lqi.getZIntegral()) / fmaxf(lg.k_theta, 1e-6f);
    pitch_trim_ = clamp(eq_trim, -MAX_PITCH_TRIM_RAD, MAX_PITCH_TRIM_RAD);
    target_pitch_ = pitch_trim_;
    dob_.syncFrom(lqi.getDob());
}

void PIDController::compute(float pitch_angle_rad,
                            float filtered_rate_rads,
                            float target_velocity_mps,
                            float desired_v_mps,
                            float turn_command_rads,
                            const OdometryState_t& odometry,
                            float dt,
                            ControllerOutput_t* output,
                            float v_battery_meas) {
    if (!output) return;

    const float v_batt = (v_battery_meas > 0.5f) ? v_battery_meas : V_BATTERY_NOMINAL;
    const float vel = odometry.filtered_vel_mps;
    const float d_theta_hat = dob_.update(
        odometry.linear_velocity_mps, pitch_angle_rad, filtered_rate_rads, dt
    );

    // -------------------------------------------------------------------------
    // 1. DIS DONGU: Histerezisli Konum/Hiz Kaskadi + Surekli Trim Integrali
    //    Donanim eksen kurali: +pitch = one yatma, +v = ileri hareket.
    // -------------------------------------------------------------------------
    const bool cmd_is_zero = (fabsf(desired_v_mps) < HOLD_CMD_THRESHOLD_MPS &&
                              fabsf(target_velocity_mps) < HOLD_VEL_THRESHOLD_MPS);

    if (cmd_is_zero && (is_holding_pos_ || fabsf(vel) < HOLD_VEL_THRESHOLD_MPS)) {
        if (!is_holding_pos_) {
            is_holding_pos_ = true;
            target_pos_ = odometry.linear_position_m;
        }

        // Kayan cipa (sliding leash) ile basamak sicramasiz yumusak yeniden hizalama
        const float pos_err = applySlidingReanchor(
            odometry.linear_position_m, vel, dt, &target_pos_
        );

        hold_blend_ = fminf(1.0f, hold_blend_ + dt / 0.25f);

        // Ileri kaydiysa (pos_err > 0) geri donmek icin arkaya yat (-pitch)
        const float hold_pitch = -((gains_.kp_pos * pos_err) + (gains_.kv_vel * vel));
        // Ileri hizlanmak icin (target_v > vel) one yat (+pitch)
        const float drive_pitch = gains_.kp_vel_drive * (target_velocity_mps - vel);
        const float dyn_pitch = clamp(
            hold_blend_ * hold_pitch + (1.0f - hold_blend_) * drive_pitch,
            -MAX_PITCH_TARGET_RAD,
            MAX_PITCH_TARGET_RAD
        );

        // Ofset bagil quasi_steady (yuksek kalici ofsette trim kilitlenmesini onler)
        const float trim_err = -pos_err;
        const bool quasi_steady = (fabsf(pitch_angle_rad - pitch_trim_) < 0.045f &&
                                   fabsf(filtered_rate_rads) < 0.25f);
        if (quasi_steady &&
            (fabsf(target_pitch_) < MAX_TOTAL_PITCH_TARGET_RAD - 1e-4f ||
             trim_err * pitch_trim_ < 0.0f)) {
            const float trim_gain = dob_.isEnabled() ? (0.25f * gains_.ki_vel_trim) : gains_.ki_vel_trim;
            pitch_trim_ = clamp(
                pitch_trim_ + trim_gain * trim_err * dt,
                -MAX_PITCH_TRIM_RAD,
                MAX_PITCH_TRIM_RAD
            );
        }
        target_pitch_ = clamp(dyn_pitch + pitch_trim_, -MAX_TOTAL_PITCH_TARGET_RAD, MAX_TOTAL_PITCH_TARGET_RAD);
    } else {
        is_holding_pos_ = false;
        hold_blend_ = 0.0f;
        target_pos_ = odometry.linear_position_m;

        const float vel_err = target_velocity_mps - vel;
        const float dyn_pitch = clamp(gains_.kp_vel_drive * vel_err, -MAX_PITCH_TARGET_RAD, MAX_PITCH_TARGET_RAD);

        // Hiz rampasi oturduktan sonra kalici hiz hatasini sifirlamak icin trim integrali
        const bool ramp_settled = (fabsf(target_velocity_mps - desired_v_mps) < 0.005f);
        if (!dob_.isEnabled() && ramp_settled &&
            (fabsf(target_pitch_) < MAX_TOTAL_PITCH_TARGET_RAD - 1e-4f ||
             vel_err * pitch_trim_ < 0.0f)) {
            pitch_trim_ = clamp(
                pitch_trim_ + 2.0f * gains_.ki_vel_trim * vel_err * dt,
                -MAX_PITCH_TRIM_RAD,
                MAX_PITCH_TRIM_RAD
            );
        }
        target_pitch_ = clamp(dyn_pitch + pitch_trim_, -MAX_TOTAL_PITCH_TARGET_RAD, MAX_TOTAL_PITCH_TARGET_RAD);
    }

    // -------------------------------------------------------------------------
    // 2. IC DONGU: Gerilim PD Denge + DOB Telafisi + Hiz-Kapili Surtunme Telafisi
    // -------------------------------------------------------------------------
    const float pitch_eff = pitch_angle_rad + d_theta_hat;
    const float pitch_error = pitch_eff - target_pitch_;
    const float u_prop = gains_.kp_volt * pitch_error;
    const float u_balance = u_prop + (gains_.kd_volt * filtered_rate_rads);
    const float u_stiction = computeSpeedGatedStiction(
        u_balance, odometry.omega_left_rads, odometry.omega_right_rads
    );
    const float u_volts = u_balance + u_stiction;

    // -------------------------------------------------------------------------
    // 3. ENKODER GERI BESLEMELI PI DONUS + DUZ GIDIS YONELIM TUTMA + BACK-EMF FF
    // -------------------------------------------------------------------------
    float turn_volts = 0.0f;
    float v_left = 0.0f;
    float v_right = 0.0f;
    int16_t pwm_l = 0;
    int16_t pwm_r = 0;
    mixTurnAndBackEmf(
        u_volts,
        turn_command_rads,
        odometry,
        dt,
        v_batt,
        &turn_integral_,
        &target_yaw_diff_,
        &was_turning_,
        &last_turn_sign_,
        &turn_volts,
        &v_left,
        &v_right,
        &pwm_l,
        &pwm_r
    );

    output->pitch_target_rad = target_pitch_;
    output->pitch_trim_rad = pitch_trim_;
    output->dob_est_rad = d_theta_hat;
    output->u_balance_volts = u_balance;
    output->u_turn_volts = turn_volts;
    output->v_left_volts = v_left;
    output->v_right_volts = v_right;
    output->pwm_left = pwm_l;
    output->pwm_right = pwm_r;
    output->controller_type = CTRL_PID;
    output->dob_enabled = dob_.isEnabled();
    output->is_holding_position = is_holding_pos_;
}
