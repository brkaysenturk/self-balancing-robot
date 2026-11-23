#include "lqi_controller.h"
#include "pid_controller.h"
#include <math.h>

float LQIController::clamp(float val, float min_val, float max_val) {
    if (val < min_val) return min_val;
    if (val > max_val) return max_val;
    return val;
}

LQIController::LQIController()
    : target_pos_(0.0f),
      z_integral_(0.0f),
      turn_integral_(0.0f),
      hold_blend_(1.0f),
      is_holding_pos_(true),
      last_ref_saturated_(false),
      dob_() {
}

void LQIController::reset() {
    target_pos_ = 0.0f;
    z_integral_ = 0.0f;
    turn_integral_ = 0.0f;
    hold_blend_ = 1.0f;
    is_holding_pos_ = true;
    last_ref_saturated_ = false;
    dob_.reset();
}

void LQIController::syncFromPID(const PIDController& pid) {
    target_pos_ = pid.getTargetPos();
    is_holding_pos_ = pid.isHoldingPosition();
    hold_blend_ = pid.getHoldBlend();
    turn_integral_ = pid.getTurnIntegral();
    last_ref_saturated_ = false;

    const float z_int_max = (LQI_K_THETA * MAX_PITCH_TRIM_RAD) / fmaxf(LQI_K_I, 1e-6f);
    const float eq_volts = -KP_VOLT * pid.getPitchTrim();
    z_integral_ = clamp(eq_volts / fmaxf(LQI_K_I, 1e-6f), -z_int_max, z_int_max);
    dob_.syncFrom(pid.getDob());
}

void LQIController::compute(float pitch_angle_rad,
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

    const float u_outer_max = LQI_K_THETA * MAX_PITCH_TARGET_RAD;
    const float u_total_max = LQI_K_THETA * MAX_TOTAL_PITCH_TARGET_RAD;
    const float z_int_max = (LQI_K_THETA * MAX_PITCH_TRIM_RAD) / fmaxf(LQI_K_I, 1e-6f);

    // -------------------------------------------------------------------------
    // 1. DIS DURUMLAR (KONUM, HIZ, 5. INTEGRAL DURUMU z_int)
    //    Donanim eksen kurali: +pitch = one yatma, +v = ileri hareket.
    // -------------------------------------------------------------------------
    float u_outer = 0.0f;
    const bool cmd_is_zero = (fabsf(desired_v_mps) < HOLD_CMD_THRESHOLD_MPS &&
                              fabsf(target_velocity_mps) < HOLD_VEL_THRESHOLD_MPS);

    if (cmd_is_zero && (is_holding_pos_ || fabsf(vel) < HOLD_VEL_THRESHOLD_MPS)) {
        if (!is_holding_pos_) {
            is_holding_pos_ = true;
            target_pos_ = odometry.linear_position_m;
        }

        float pos_err = odometry.linear_position_m - target_pos_;
        if (fabsf(pos_err) > HOLD_MAX_POS_ERR_M || fabsf(vel) > HOLD_REANCHOR_VEL_MPS) {
            target_pos_ = odometry.linear_position_m;
            pos_err = 0.0f;
        }

        hold_blend_ = fminf(1.0f, hold_blend_ + dt / 0.25f);
        const float hold_u = (LQI_K_X * pos_err) + (LQI_K_V * vel);
        const float drive_u = LQI_K_V * (vel - target_velocity_mps);
        const float u_outer_raw = hold_blend_ * hold_u + (1.0f - hold_blend_) * drive_u;
        u_outer = clamp(u_outer_raw, -u_outer_max, u_outer_max);

        // Kosullu integral + anti-windup (yalniz yari-kararli durusta entegre edilir)
        const bool quasi_steady = (fabsf(pitch_angle_rad) < 0.045f && fabsf(filtered_rate_rads) < 0.25f);
        if (quasi_steady && (!last_ref_saturated_ || pos_err * z_integral_ < 0.0f)) {
            z_integral_ = clamp(z_integral_ + pos_err * dt, -z_int_max, z_int_max);
        }
    } else {
        is_holding_pos_ = false;
        hold_blend_ = 0.0f;
        target_pos_ = odometry.linear_position_m;

        const float v_err = vel - target_velocity_mps;
        u_outer = clamp(LQI_K_V * v_err, -u_outer_max, u_outer_max);
    }

    const float u_ref_raw = u_outer + LQI_K_I * z_integral_;
    const float u_ref_total = clamp(u_ref_raw, -u_total_max, u_total_max);
    last_ref_saturated_ = (fabsf(u_ref_raw) >= u_total_max - 1e-4f);

    // -------------------------------------------------------------------------
    // 2. TAM DURUM GERI BESLEMESI + DOB BOZUCU TELAFISI + SURTUNME TELAFISI
    // -------------------------------------------------------------------------
    const float pitch_eff = pitch_angle_rad + d_theta_hat;
    const float u_prop_fwd = (LQI_K_THETA * pitch_eff) + u_ref_total;
    const float u_stiction_fwd = 0.75f * DEADBAND_VOLTS * tanhf(STICTION_TANH_GAIN * u_prop_fwd);
    const float u_balance = u_prop_fwd + (LQI_K_THETA_DOT * filtered_rate_rads);
    const float u_volts = u_balance + u_stiction_fwd;

    // -------------------------------------------------------------------------
    // 3. ENKODER GERI BESLEMELI PI DONUS DENETIMI (DENGE ONCELIKLI)
    // -------------------------------------------------------------------------
    const float total_resistance = R_ARMATURE + DRIVER_RESISTANCE;
    const float headroom = fminf(MAX_TURN_VOLTS, fmaxf(0.0f, v_batt - fabsf(u_volts)));
    const float target_turn = clamp(turn_command_rads, -TURN_SPEED_RADPS, TURN_SPEED_RADPS);

    const float friction_ff = COULOMB_FRICTION_NM * total_resistance / KT_WHEEL;
    const float damping_ff = (TURN_DAMPING_KE_RATIO * KE_WHEEL) +
                             (VISCOUS_FRICTION_NMS * total_resistance / KT_WHEEL);

    float turn_volts = KP_TURN * (target_turn - odometry.turn_omega_rads) +
                       friction_ff * tanhf(TURN_FRICTION_TANH_GAIN * target_turn) +
                       damping_ff * target_turn;

    if (fabsf(target_turn) < 0.001f) {
        turn_integral_ = 0.0f;
    } else {
        const float error = target_turn - odometry.turn_omega_rads;
        const float trial_integral = clamp(turn_integral_ + KI_TURN * error * dt,
                                           -TURN_INTEGRAL_LIMIT,
                                           TURN_INTEGRAL_LIMIT);
        if (fabsf(turn_volts + trial_integral) <= headroom || error * (turn_volts + trial_integral) < 0.0f) {
            turn_integral_ = trial_integral;
        }
    }

    turn_volts += turn_integral_;
    turn_volts = clamp(turn_volts, -headroom, headroom);

    // Diferansiyel sol/sag gerilim paylasimi
    float v_left = clamp(u_volts + turn_volts, -v_batt, v_batt);
    float v_right = clamp(u_volts - turn_volts, -v_batt, v_batt);

    // -------------------------------------------------------------------------
    // 4. TEKERLEK BASINA %85 TERS EMK ILERI BESLEMESI
    // -------------------------------------------------------------------------
    v_left = clamp(v_left + BACK_EMF_FF_RATIO * KE_WHEEL * odometry.omega_left_rads,
                   -v_batt, v_batt);
    v_right = clamp(v_right + BACK_EMF_FF_RATIO * KE_WHEEL * odometry.omega_right_rads,
                    -v_batt, v_batt);

    // -------------------------------------------------------------------------
    // 5. GERILIM -> 8-BIT PWM DONUSUMU (CANLI BATARYA GERILIMI OLCEKLEMELI)
    // -------------------------------------------------------------------------
    const float duty_l = clamp(v_left / v_batt, -1.0f, 1.0f);
    const float duty_r = clamp(v_right / v_batt, -1.0f, 1.0f);
    const int16_t pwm_l = (int16_t)roundf(duty_l * (float)MAX_PWM_VALUE);
    const int16_t pwm_r = (int16_t)roundf(duty_r * (float)MAX_PWM_VALUE);

    const float eq_target_pitch = -u_ref_total / fmaxf(LQI_K_THETA, 1e-6f);
    const float eq_trim_pitch = (-LQI_K_I * z_integral_) / fmaxf(LQI_K_THETA, 1e-6f);

    output->pitch_target_rad = clamp(eq_target_pitch, -MAX_TOTAL_PITCH_TARGET_RAD, MAX_TOTAL_PITCH_TARGET_RAD);
    output->pitch_trim_rad = clamp(eq_trim_pitch, -MAX_PITCH_TRIM_RAD, MAX_PITCH_TRIM_RAD);
    output->dob_est_rad = d_theta_hat;
    output->u_balance_volts = u_balance;
    output->u_turn_volts = turn_volts;
    output->v_left_volts = v_left;
    output->v_right_volts = v_right;
    output->pwm_left = pwm_l;
    output->pwm_right = pwm_r;
    output->controller_type = CTRL_LQI;
    output->dob_enabled = dob_.isEnabled();
    output->is_holding_position = is_holding_pos_;
}
