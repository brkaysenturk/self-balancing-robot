#ifndef DRIVE_BASE_HELPER_H
#define DRIVE_BASE_HELPER_H

#include "robot_config.h"
#include "types.h"
#include <math.h>
#include <stdbool.h>
#include <stdint.h>

/**
 * ================================================================================
 * ORTAK DIFERANSIYEL SURUS, SURTUNME VE DONUS YARDIMCILARI (C++ DRIVE BASE)
 * ================================================================================
 * Python tarafindaki `_DifferentialDriveBase` ile birebir esdeger:
 *   - Kayan cipa (sliding-leash) yumusak yeniden hizalama,
 *   - Hiz-kapili statik kalkis surtunme telafisi (u_stiction),
 *   - Tekerlek bazli Back-EMF farkindalikli headroom'lu PI donus & yonelim tutma.
 * Arduino basligi icermez; PlatformIO ve host-native g++ testleriyle uyumludur.
 * ================================================================================
 */

inline float driveClamp(float val, float min_val, float max_val) {
    if (val < min_val) return min_val;
    if (val > max_val) return max_val;
    return val;
}

inline float applySlidingReanchor(float robot_pos, float filtered_vel, float dt, float* target_pos) {
    if (fabsf(filtered_vel) > HOLD_REANCHOR_VEL_MPS) {
        const float reanchor_alpha = fminf(1.0f, dt / 0.15f);
        *target_pos += reanchor_alpha * (robot_pos - *target_pos);
    }
    float pos_err = robot_pos - *target_pos;
    if (pos_err > HOLD_MAX_POS_ERR_M) {
        *target_pos = robot_pos - HOLD_MAX_POS_ERR_M;
        pos_err = HOLD_MAX_POS_ERR_M;
    } else if (pos_err < -HOLD_MAX_POS_ERR_M) {
        *target_pos = robot_pos + HOLD_MAX_POS_ERR_M;
        pos_err = -HOLD_MAX_POS_ERR_M;
    }
    return pos_err;
}

inline float computeSpeedGatedStiction(float u_balance, float omega_left, float omega_right) {
    const float omega_mean = 0.5f * (omega_left + omega_right);
    const float static_blend = driveClamp(
        1.0f - fabsf(omega_mean) / fmaxf(2.0f * BREAKAWAY_OMEGA_RADPS, 1e-6f),
        0.0f,
        1.0f
    );
    return static_blend * 0.65f * DEADBAND_VOLTS * tanhf(STICTION_TANH_GAIN * u_balance);
}

inline void mixTurnAndBackEmf(float u_volts,
                              float turn_command_rads,
                              const OdometryState_t& odometry,
                              float dt,
                              float v_batt,
                              float* turn_integral,
                              float* target_yaw_diff,
                              bool* was_turning,
                              int8_t* last_turn_sign,
                              float* turn_volts_out,
                              float* v_left_out,
                              float* v_right_out,
                              int16_t* pwm_left_out,
                              int16_t* pwm_right_out) {
    const float total_resistance = R_ARMATURE + DRIVER_RESISTANCE;
    const float v_emf_left = BACK_EMF_FF_RATIO * KE_WHEEL * odometry.omega_left_rads;
    const float v_emf_right = BACK_EMF_FF_RATIO * KE_WHEEL * odometry.omega_right_rads;

    const float headroom_l = v_batt - fabsf(u_volts + v_emf_left);
    const float headroom_r = v_batt - fabsf(u_volts + v_emf_right);
    const float headroom = fminf(MAX_TURN_VOLTS, fmaxf(0.0f, fminf(headroom_l, headroom_r)));

    const float target_turn = driveClamp(turn_command_rads, -TURN_SPEED_RADPS, TURN_SPEED_RADPS);
    float turn_volts = 0.0f;
    const int8_t turn_sign = (target_turn >= 0.001f) ? 1 : ((target_turn <= -0.001f) ? -1 : 0);
    if (turn_sign != *last_turn_sign) {
        *turn_integral = 0.0f;
        *target_yaw_diff = odometry.yaw_diff_rad;
        *last_turn_sign = turn_sign;
        *was_turning = (turn_sign != 0);
    }
    const bool is_turning = (turn_sign != 0);

    if (!is_turning) {
        *target_yaw_diff = driveClamp(
            *target_yaw_diff,
            odometry.yaw_diff_rad - YAW_HOLD_MAX_ERR_RAD,
            odometry.yaw_diff_rad + YAW_HOLD_MAX_ERR_RAD
        );
        const float yaw_err = *target_yaw_diff - odometry.yaw_diff_rad;
        turn_volts = KP_TURN * (0.0f - odometry.turn_omega_rads) + KP_YAW_HOLD * yaw_err;
        const float trial_integral = driveClamp(
            *turn_integral + 0.25f * KI_TURN * yaw_err * dt,
            -TURN_INTEGRAL_LIMIT,
            TURN_INTEGRAL_LIMIT
        );
        if (fabsf(turn_volts + trial_integral) <= headroom || yaw_err * (turn_volts + trial_integral) < 0.0f) {
            *turn_integral = trial_integral;
        }
    } else {
        *target_yaw_diff = odometry.yaw_diff_rad;
        const float friction_ff = COULOMB_FRICTION_NM * total_resistance / KT_WHEEL;
        const float damping_ff = (TURN_DAMPING_KE_RATIO * KE_WHEEL) +
                                 (VISCOUS_FRICTION_NMS * total_resistance / KT_WHEEL);
        turn_volts = KP_TURN * (target_turn - odometry.turn_omega_rads) +
                     friction_ff * tanhf(TURN_FRICTION_TANH_GAIN * target_turn) +
                     damping_ff * target_turn;

        const float error = target_turn - odometry.turn_omega_rads;
        const float trial_integral = driveClamp(
            *turn_integral + KI_TURN * error * dt,
            -TURN_INTEGRAL_LIMIT,
            TURN_INTEGRAL_LIMIT
        );
        if (fabsf(turn_volts + trial_integral) <= headroom || error * (turn_volts + trial_integral) < 0.0f) {
            *turn_integral = trial_integral;
        }
    }

    turn_volts = driveClamp(turn_volts + *turn_integral, -headroom, headroom);

    const float v_left = driveClamp(u_volts + turn_volts + v_emf_left, -v_batt, v_batt);
    const float v_right = driveClamp(u_volts - turn_volts + v_emf_right, -v_batt, v_batt);

    const float duty_l = driveClamp(v_left / v_batt, -1.0f, 1.0f);
    const float duty_r = driveClamp(v_right / v_batt, -1.0f, 1.0f);

    *turn_volts_out = turn_volts;
    *v_left_out = v_left;
    *v_right_out = v_right;
    *pwm_left_out = (int16_t)roundf(duty_l * (float)MAX_PWM_VALUE);
    *pwm_right_out = (int16_t)roundf(duty_r * (float)MAX_PWM_VALUE);
}

#endif // DRIVE_BASE_HELPER_H
