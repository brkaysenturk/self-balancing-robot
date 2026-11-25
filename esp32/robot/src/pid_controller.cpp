#include "pid_controller.h"
#include "lqi_controller.h"
#include <math.h>

float PIDController::clamp(float val, float min_val, float max_val) {
    if (val < min_val) return min_val;
    if (val > max_val) return max_val;
    return val;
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
      dob_() {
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
    dob_.reset();
}

void PIDController::syncFromLQI(const LQIController& lqi) {
    target_pos_ = lqi.getTargetPos();
    is_holding_pos_ = lqi.isHoldingPosition();
    hold_blend_ = lqi.getHoldBlend();
    turn_integral_ = lqi.getTurnIntegral();
    target_yaw_diff_ = lqi.getTargetYawDiff();
    was_turning_ = lqi.wasTurning();

    // LQI +LQI_K_I*z_int voltaji, LQI_K_THETA*pitch_trim_ esdegerine karsilik gelir
    const float eq_trim = (-LQI_K_I * lqi.getZIntegral()) / fmaxf(LQI_K_THETA, 1e-6f);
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
        if (fabsf(vel) > HOLD_REANCHOR_VEL_MPS) {
            float reanchor_alpha = fminf(1.0f, dt / 0.15f);
            target_pos_ += reanchor_alpha * (odometry.linear_position_m - target_pos_);
        }
        float pos_err = odometry.linear_position_m - target_pos_;
        if (pos_err > HOLD_MAX_POS_ERR_M) {
            target_pos_ = odometry.linear_position_m - HOLD_MAX_POS_ERR_M;
            pos_err = HOLD_MAX_POS_ERR_M;
        } else if (pos_err < -HOLD_MAX_POS_ERR_M) {
            target_pos_ = odometry.linear_position_m + HOLD_MAX_POS_ERR_M;
            pos_err = -HOLD_MAX_POS_ERR_M;
        }

        hold_blend_ = fminf(1.0f, hold_blend_ + dt / 0.25f);

        // Ileri kaydiysa (pos_err > 0) geri donmek icin arkaya yat (-pitch)
        float hold_pitch = -((KP_POS * pos_err) + (KV_VEL * vel));
        // Ileri hizlanmak icin (target_v > vel) one yat (+pitch)
        float drive_pitch = KP_VEL_DRIVE * (target_velocity_mps - vel);
        float dyn_pitch = clamp(
            hold_blend_ * hold_pitch + (1.0f - hold_blend_) * drive_pitch,
            -MAX_PITCH_TARGET_RAD,
            MAX_PITCH_TARGET_RAD
        );

        // Ofset bagil quasi_steady (yuksek kalici ofsette trim kilitlenmesini onler)
        float trim_err = -pos_err;
        bool quasi_steady = (fabsf(pitch_angle_rad - pitch_trim_) < 0.045f && fabsf(filtered_rate_rads) < 0.25f);
        if (quasi_steady &&
            (fabsf(target_pitch_) < MAX_TOTAL_PITCH_TARGET_RAD - 1e-4f ||
             trim_err * pitch_trim_ < 0.0f)) {
            float trim_gain = dob_.isEnabled() ? (0.25f * KI_VEL_TRIM) : KI_VEL_TRIM;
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

        float vel_err = target_velocity_mps - vel;
        float dyn_pitch = clamp(KP_VEL_DRIVE * vel_err, -MAX_PITCH_TARGET_RAD, MAX_PITCH_TARGET_RAD);

        // Hiz rampasi oturduktan sonra kalici hiz hatasini sifirlamak icin trim integrali
        bool ramp_settled = (fabsf(target_velocity_mps - desired_v_mps) < 0.005f);
        if (!dob_.isEnabled() && ramp_settled &&
            (fabsf(target_pitch_) < MAX_TOTAL_PITCH_TARGET_RAD - 1e-4f ||
             vel_err * pitch_trim_ < 0.0f)) {
            pitch_trim_ = clamp(
                pitch_trim_ + 2.0f * KI_VEL_TRIM * vel_err * dt,
                -MAX_PITCH_TRIM_RAD,
                MAX_PITCH_TRIM_RAD
            );
        }
        target_pitch_ = clamp(dyn_pitch + pitch_trim_, -MAX_TOTAL_PITCH_TARGET_RAD, MAX_TOTAL_PITCH_TARGET_RAD);
    }

    // -------------------------------------------------------------------------
    // 2. IC DONGU: Gerilim PD Denge + DOB Telafisi + Hiz-Kapili Surtunme Telafisi
    // -------------------------------------------------------------------------
    float pitch_eff = pitch_angle_rad + d_theta_hat;
    float pitch_error = pitch_eff - target_pitch_;
    float u_prop = KP_VOLT * pitch_error;
    float u_balance = u_prop + (KD_VOLT * filtered_rate_rads);
    float omega_mean = 0.5f * (odometry.omega_left_rads + odometry.omega_right_rads);
    float static_blend = clamp(
        1.0f - fabsf(omega_mean) / fmaxf(2.0f * BREAKAWAY_OMEGA_RADPS, 1e-6f),
        0.0f,
        1.0f
    );
    float u_stiction = static_blend * 0.65f * DEADBAND_VOLTS * tanhf(STICTION_TANH_GAIN * u_balance);
    float u_volts = u_balance + u_stiction;

    // -------------------------------------------------------------------------
    // 3. ENKODER GERI BESLEMELI PI DONUS + DUZ GIDIS YONELIM TUTMA + BACK-EMF FF
    //    +turn_command = saga donus -> sol teker ileri (+), sag teker geri (-)
    // -------------------------------------------------------------------------
    const float total_resistance = R_ARMATURE + DRIVER_RESISTANCE;
    const float v_emf_left = BACK_EMF_FF_RATIO * KE_WHEEL * odometry.omega_left_rads;
    const float v_emf_right = BACK_EMF_FF_RATIO * KE_WHEEL * odometry.omega_right_rads;
    const float v_emf_common = 0.5f * (v_emf_left + v_emf_right);

    float headroom = fminf(MAX_TURN_VOLTS, fmaxf(0.0f, v_batt - fabsf(u_volts + v_emf_common)));
    float target_turn = clamp(turn_command_rads, -TURN_SPEED_RADPS, TURN_SPEED_RADPS);
    float turn_volts = 0.0f;
    const bool is_turning = (fabsf(target_turn) >= 0.001f);
    if (is_turning != was_turning_) {
        turn_integral_ = 0.0f;
        target_yaw_diff_ = odometry.yaw_diff_rad;
        was_turning_ = is_turning;
    }

    if (!is_turning) {
        target_yaw_diff_ = clamp(
            target_yaw_diff_,
            odometry.yaw_diff_rad - YAW_HOLD_MAX_ERR_RAD,
            odometry.yaw_diff_rad + YAW_HOLD_MAX_ERR_RAD
        );
        float yaw_err = target_yaw_diff_ - odometry.yaw_diff_rad;
        turn_volts = KP_TURN * (0.0f - odometry.turn_omega_rads) + KP_YAW_HOLD * yaw_err;
        float trial_integral = clamp(
            turn_integral_ + 0.25f * KI_TURN * yaw_err * dt,
            -TURN_INTEGRAL_LIMIT,
            TURN_INTEGRAL_LIMIT
        );
        if (fabsf(turn_volts + trial_integral) <= headroom || yaw_err * (turn_volts + trial_integral) < 0.0f) {
            turn_integral_ = trial_integral;
        }
    } else {
        target_yaw_diff_ = odometry.yaw_diff_rad;
        float friction_ff = COULOMB_FRICTION_NM * total_resistance / KT_WHEEL;
        float damping_ff = (TURN_DAMPING_KE_RATIO * KE_WHEEL) +
                           (VISCOUS_FRICTION_NMS * total_resistance / KT_WHEEL);
        turn_volts = KP_TURN * (target_turn - odometry.turn_omega_rads) +
                     friction_ff * tanhf(TURN_FRICTION_TANH_GAIN * target_turn) +
                     damping_ff * target_turn;

        float error = target_turn - odometry.turn_omega_rads;
        float trial_integral = clamp(
            turn_integral_ + KI_TURN * error * dt,
            -TURN_INTEGRAL_LIMIT,
            TURN_INTEGRAL_LIMIT
        );
        if (fabsf(turn_volts + trial_integral) <= headroom || error * (turn_volts + trial_integral) < 0.0f) {
            turn_integral_ = trial_integral;
        }
    }

    turn_volts = clamp(turn_volts + turn_integral_, -headroom, headroom);

    // Diferansiyel sol/sag gerilim paylasimi + Tekerlek basina %85 ters EMK FF
    float v_left = clamp(u_volts + turn_volts + v_emf_left, -v_batt, v_batt);
    float v_right = clamp(u_volts - turn_volts + v_emf_right, -v_batt, v_batt);

    // -------------------------------------------------------------------------
    // 4. GERILIM -> 10-BIT PWM DONUSUMU (CANLI BATARYA GERILIMI OLCEKLEMELI)
    // -------------------------------------------------------------------------
    float duty_l = clamp(v_left / v_batt, -1.0f, 1.0f);
    float duty_r = clamp(v_right / v_batt, -1.0f, 1.0f);
    int16_t pwm_l = (int16_t)roundf(duty_l * (float)MAX_PWM_VALUE);
    int16_t pwm_r = (int16_t)roundf(duty_r * (float)MAX_PWM_VALUE);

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
