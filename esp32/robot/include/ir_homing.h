#ifndef IR_HOMING_H
#define IR_HOMING_H

#include <Arduino.h>
#include "robot_config.h"
#include "types.h"

/**
 * ================================================================================
 * OTONOM 38 KHZ IR ISTASYON YANASMA DENETLEYICISI (MODUL C)
 * ================================================================================
 * 2x TSOP2238 alici uzerinden CHANGE donanim kesmesi ile mikrosaniye darbe
 * genisligini olcer (Sol LED: 400-900 us, Sag LED: 1100-1700 us). Son 2.5 cm
 * temassiz kilit TCRT5000 kizilotesi yakinlik sensoru (DO, aktif LOW) ile yapilir.
 * ================================================================================
 */

typedef enum {
    HOMING_STATE_INACTIVE = 0,
    HOMING_STATE_SCAN,
    HOMING_STATE_ALIGN,
    HOMING_STATE_APPROACH,
    HOMING_STATE_CREEP,
    HOMING_STATE_DOCK
} HomingInternalState_t;

class IRHomingController {
public:
    IRHomingController();

    void begin();
    void startHoming();
    void stopHoming();
    bool update(float* desired_v, float* desired_turn);

    bool isHomingActive() const { return state_ != HOMING_STATE_INACTIVE; }
    bool isDocked() const { return state_ == HOMING_STATE_DOCK; }
    bool isTimedOut() const { return timed_out_; }
    bool isDockProximityDetected() const { return digitalRead(PIN_TCRT5000) == LOW; }
    HomingInternalState_t getState() const { return state_; }

    static void IRAM_ATTR isrLeftTSOP();
    static void IRAM_ATTR isrRightTSOP();

private:
    static volatile uint32_t fall_us_left_;
    static volatile uint32_t fall_us_right_;
    static volatile uint32_t last_l_eye_l_led_ms_;
    static volatile uint32_t last_l_eye_r_led_ms_;
    static volatile uint32_t last_r_eye_l_led_ms_;
    static volatile uint32_t last_r_eye_r_led_ms_;
    static portMUX_TYPE ir_mux_;

    HomingInternalState_t state_;
    uint32_t start_time_ms_;
    uint32_t last_seen_ir_ms_;
    int search_direction_;
    float ir_left_filt_;
    float ir_right_filt_;
    float corridor_bias_filt_;
    bool aligning_in_place_;
    bool in_creep_;
    bool timed_out_;
    int straighten_steps_;
    int straighten_cooldown_steps_;
};

#endif // IR_HOMING_H
