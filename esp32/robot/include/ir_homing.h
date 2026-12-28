#ifndef IR_HOMING_H
#define IR_HOMING_H

#include <Arduino.h>
#include "robot_config.h"
#include "types.h"

/**
 * ================================================================================
 * OTONOM 38 KHZ IR ISTASYON YANASMA DENETLEYICISI (MODUL C)
 * ================================================================================
 * 2x 38 kHz IR alici (TSOP2238 / TSOP4838 / VS1838B) uzerinden CHANGE donanim
 * kesmesi ile cift-kisa-darbe baslangic araligini olcer (Sol LED: 1200 us pitch,
 * Sag LED: 2400 us pitch, her darbe 600 us). Son 2.5 cm temassiz kilit TCRT5000
 * kizilotesi yakinlik sensoru (DO, aktif LOW) ile yapilir.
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

typedef struct {
    uint16_t l_width_us;
    uint16_t l_dt_us;
    uint16_t l_cnt;
    uint16_t r_width_us;
    uint16_t r_dt_us;
    uint16_t r_cnt;
} IRDiag_t;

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
    bool isBeaconDetected() const;
    // Bit maskesi:
    //   bit 0 (0x01): Sol TSOP sol LED ciftini (~1200 us aralik) goruyor
    //   bit 1 (0x02): Sol TSOP sag LED ciftini (~2400 us aralik) goruyor
    //   bit 2 (0x04): Sag TSOP sol LED ciftini (~1200 us aralik) goruyor
    //   bit 3 (0x08): Sag TSOP sag LED ciftini (~2400 us aralik) goruyor
    //   bit 4 (0x10): TCRT5000 yakinlik aktif (LOW)
    uint8_t getLiveSensorMask() const;
    IRDiag_t getLiveDiag() const;
    void clearBeaconTimestamps();
    HomingInternalState_t getState() const { return state_; }

    static void IRAM_ATTR isrLeftTSOP();
    static void IRAM_ATTR isrRightTSOP();

private:
    static volatile uint32_t fall_us_left_;
    static volatile uint32_t fall_us_right_;
    static volatile uint32_t prev_fall_us_left_;
    static volatile uint32_t prev_fall_us_right_;
    static volatile uint32_t last_l_eye_l_led_ms_;
    static volatile uint32_t last_l_eye_r_led_ms_;
    static volatile uint32_t last_r_eye_l_led_ms_;
    static volatile uint32_t last_r_eye_r_led_ms_;
    static volatile uint16_t diag_l_width_us_;
    static volatile uint16_t diag_l_dt_us_;
    static volatile uint16_t diag_l_cnt_;
    static volatile uint32_t diag_l_pulse_ms_;
    static volatile uint32_t diag_l_dt_ms_;
    static volatile uint16_t diag_r_width_us_;
    static volatile uint16_t diag_r_dt_us_;
    static volatile uint16_t diag_r_cnt_;
    static volatile uint32_t diag_r_pulse_ms_;
    static volatile uint32_t diag_r_dt_ms_;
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
