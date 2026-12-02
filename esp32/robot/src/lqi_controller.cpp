#include "../include/lqi_controller.h"
#include "../include/pid_controller.h"
#include "../include/drive_base_helper.h"
#include <math.h>

float LQIController::clamp(float val, float min_val, float max_val) {
    return driveClamp(val, min_val, max_val);
}

LQIController::LQIController()
    : target_pos_(0.0f),
      z_integral_(0.0f),
      turn_integral_(0.0f),
      hold_blend_(1.0f),
      target_yaw_diff_(0.0f),
      is_holding_pos_(true),
      last_ref_saturated_(false),
      was_turning_(false),
      last_turn_sign_(0),
      dob_() {
}

void LQIController::reset() {
    target_pos_ = 0.0f;
    z_integral_ = 0.0f;
    turn_integral_ = 0.0f;
    hold_blend_ = 1.0f;
    target_yaw_diff_ = 0.0f;
    is_holding_pos_ = true;
    last_ref_saturated_ = false;
    was_turning_ = false;
    last_turn_sign_ = 0;
    dob_.reset();
}

void LQIController::syncFromPID(const PIDController& pid) {
    target_pos_ = pid.getTargetPos();
    is_holding_pos_ = pid.isHoldingPosition();
    hold_blend_ = pid.getHoldBlend();
    turn_integral_ = pid.getTurnIntegral();
    target_yaw_diff_ = pid.getTargetYawDiff();
    last_ref_saturated_ = false;
    was_turning_ = pid.wasTurning();
    last_turn_sign_ = pid.lastTurnSign();

    const float z_int_max = (LQI_K_THETA * MAX_PITCH_TRIM_RAD) / fmaxf(LQI_K_I, 1e-6f);
    const float eq_volts = -LQI_K_THETA * pid.getPitchTrim();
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

        // Kayan cipa (sliding leash) ile basamak sicramasiz yumusak yeniden hizalama
        const float pos_err = applySlidingReanchor(
            odometry.linear_position_m, vel, dt, &target_pos_
        );

        hold_blend_ = fminf(1.0f, hold_blend_ + dt / 0.25f);
        const float hold_u = (LQI_K_X * pos_err) + (LQI_K_V * vel);
        const float drive_u = LQI_K_V * (vel - target_velocity_mps);
        const float u_outer_raw = hold_blend_ * hold_u + (1.0f - hold_blend_) * drive_u;
        u_outer = clamp(u_outer_raw, -u_outer_max, u_outer_max);

        // Ofset-bagil yari-kararli kontrol + DOB koordinasyonlu anti-windup
        const float eq_trim_pitch = (-LQI_K_I * z_integral_) / fmaxf(LQI_K_THETA, 1e-6f);
        const bool quasi_steady = (fabsf(pitch_angle_rad - eq_trim_pitch) < 0.045f &&
                                   fabsf(filtered_rate_rads) < 0.25f);
        if (quasi_steady && (!last_ref_saturated_ || pos_err * z_integral_ < 0.0f)) {
            const float int_scale = dob_.isEnabled() ? 0.50f : 1.0f;
            z_integral_ = clamp(z_integral_ + int_scale * pos_err * dt, -z_int_max, z_int_max);
        }
    } else {
        is_holding_pos_ = false;
        hold_blend_ = 0.0f;
        target_pos_ = odometry.linear_position_m;

        const float v_err = vel - target_velocity_mps;
        u_outer = clamp(LQI_K_V * v_err, -u_outer_max, u_outer_max);

        // Suruste rampa oturduktan sonra kalici hiz hatasini sifirlamak icin integral trimi
        const bool ramp_settled = (fabsf(target_velocity_mps - desired_v_mps) < 0.005f);
        if (!dob_.isEnabled() && ramp_settled &&
            (!last_ref_saturated_ || v_err * z_integral_ < 0.0f)) {
            z_integral_ = clamp(z_integral_ + 0.22f * v_err * dt, -z_int_max, z_int_max);
        }
    }

    const float u_ref_raw = u_outer + LQI_K_I * z_integral_;
    const float u_ref_total = clamp(u_ref_raw, -u_total_max, u_total_max);
    last_ref_saturated_ = (fabsf(u_ref_raw) >= u_total_max - 1e-4f);

    // -------------------------------------------------------------------------
    // 2. TAM DURUM GERI BESLEMESI + DOB TELAFISI + HIZ-KAPILI SURTUNME TELAFISI
    // -------------------------------------------------------------------------
    const float pitch_eff = pitch_angle_rad + d_theta_hat;
    const float u_prop_fwd = (LQI_K_THETA * pitch_eff) + u_ref_total;
    const float u_balance = u_prop_fwd + (LQI_K_THETA_DOT * filtered_rate_rads);
    const float u_stiction_fwd = computeSpeedGatedStiction(
        u_balance, odometry.omega_left_rads, odometry.omega_right_rads
    );
    const float u_volts = u_balance + u_stiction_fwd;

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
