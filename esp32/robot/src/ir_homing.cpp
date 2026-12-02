#include "../include/ir_homing.h"
#include <math.h>
#include <soc/gpio_struct.h>

volatile uint32_t IRHomingController::fall_us_left_ = 0;
volatile uint32_t IRHomingController::fall_us_right_ = 0;
volatile uint32_t IRHomingController::last_l_eye_l_led_ms_ = 0;
volatile uint32_t IRHomingController::last_l_eye_r_led_ms_ = 0;
volatile uint32_t IRHomingController::last_r_eye_l_led_ms_ = 0;
volatile uint32_t IRHomingController::last_r_eye_r_led_ms_ = 0;
portMUX_TYPE IRHomingController::ir_mux_ = portMUX_INITIALIZER_UNLOCKED;

namespace {
inline uint8_t IRAM_ATTR readIrPinFast(int pin) {
    if (pin >= 32) {
        return (uint8_t)((GPIO.in1.val >> (pin - 32)) & 1U);
    }
    return (uint8_t)((GPIO.in >> pin) & 1U);
}

inline void IRAM_ATTR handlePulseEdge(uint8_t level,
                                      uint32_t now_us,
                                      uint32_t now_ms,
                                      volatile uint32_t* fall_us,
                                      volatile uint32_t* last_l_led_ms,
                                      volatile uint32_t* last_r_led_ms) {
    if (level == 0U) {
        // Aktif-LOW darbe baslangici
        *fall_us = now_us;
        return;
    }
    if (*fall_us == 0U) return;
    uint32_t width_us = now_us - *fall_us;
    *fall_us = 0U;
    if (width_us >= IR_LEFT_MIN_US && width_us <= IR_LEFT_MAX_US) {
        *last_l_led_ms = now_ms;
    } else if (width_us >= IR_RIGHT_MIN_US && width_us <= IR_RIGHT_MAX_US) {
        *last_r_led_ms = now_ms;
    }
}
} // namespace

void IRAM_ATTR IRHomingController::isrLeftTSOP() {
    uint8_t level = readIrPinFast(PIN_TSOP_LEFT);
    int64_t now_us_64 = esp_timer_get_time();
    uint32_t now_us = (uint32_t)now_us_64;
    uint32_t now_ms = (uint32_t)((uint64_t)now_us_64 / 1000ULL);
    portENTER_CRITICAL_ISR(&ir_mux_);
    handlePulseEdge(level, now_us, now_ms, &fall_us_left_, &last_l_eye_l_led_ms_, &last_l_eye_r_led_ms_);
    portEXIT_CRITICAL_ISR(&ir_mux_);
}

void IRAM_ATTR IRHomingController::isrRightTSOP() {
    uint8_t level = readIrPinFast(PIN_TSOP_RIGHT);
    int64_t now_us_64 = esp_timer_get_time();
    uint32_t now_us = (uint32_t)now_us_64;
    uint32_t now_ms = (uint32_t)((uint64_t)now_us_64 / 1000ULL);
    portENTER_CRITICAL_ISR(&ir_mux_);
    handlePulseEdge(level, now_us, now_ms, &fall_us_right_, &last_r_eye_l_led_ms_, &last_r_eye_r_led_ms_);
    portEXIT_CRITICAL_ISR(&ir_mux_);
}

IRHomingController::IRHomingController()
    : state_(HOMING_STATE_INACTIVE),
      start_time_ms_(0),
      last_seen_ir_ms_(0),
      search_direction_(1),
      ir_left_filt_(0.0f),
      ir_right_filt_(0.0f),
      corridor_bias_filt_(0.0f),
      aligning_in_place_(false),
      in_creep_(false),
      timed_out_(false),
      straighten_steps_(0),
      straighten_cooldown_steps_(0) {
}

void IRHomingController::begin() {
    pinMode(PIN_TSOP_LEFT, INPUT_PULLUP);
    pinMode(PIN_TSOP_RIGHT, INPUT_PULLUP);
    pinMode(PIN_TCRT5000, INPUT_PULLUP);

    attachInterrupt(digitalPinToInterrupt(PIN_TSOP_LEFT), isrLeftTSOP, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_TSOP_RIGHT), isrRightTSOP, CHANGE);

    state_ = HOMING_STATE_INACTIVE;
    Serial.println("[IR_HOMING] 38 kHz TSOP2238 darbe genisligi kesmeleri ve TCRT5000 (2.5 cm) baslatildi");
}

void IRHomingController::startHoming() {
    uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
    portENTER_CRITICAL(&ir_mux_);
    fall_us_left_ = 0;
    fall_us_right_ = 0;
    last_l_eye_l_led_ms_ = 0;
    last_l_eye_r_led_ms_ = 0;
    last_r_eye_l_led_ms_ = 0;
    last_r_eye_r_led_ms_ = 0;
    portEXIT_CRITICAL(&ir_mux_);

    state_ = HOMING_STATE_SCAN;
    start_time_ms_ = now_ms;
    last_seen_ir_ms_ = now_ms;
    search_direction_ = 1;
    ir_left_filt_ = 0.0f;
    ir_right_filt_ = 0.0f;
    corridor_bias_filt_ = 0.0f;
    aligning_in_place_ = true;
    in_creep_ = false;
    timed_out_ = false;
    straighten_steps_ = 0;
    straighten_cooldown_steps_ = 0;
}

void IRHomingController::stopHoming() {
    state_ = HOMING_STATE_INACTIVE;
    ir_left_filt_ = 0.0f;
    ir_right_filt_ = 0.0f;
    corridor_bias_filt_ = 0.0f;
    aligning_in_place_ = false;
    in_creep_ = false;
    straighten_steps_ = 0;
    straighten_cooldown_steps_ = 0;
}

bool IRHomingController::update(float* desired_v, float* desired_turn) {
    if (!desired_v || !desired_turn || state_ == HOMING_STATE_INACTIVE) {
        return false;
    }

    uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);

    // 1. Emniyet Zaman Asimi Denetimi
    if (now_ms - start_time_ms_ > HOMING_DOCK_TIMEOUT_MS) {
        timed_out_ = true;
        stopHoming();
        *desired_v = 0.0f;
        *desired_turn = 0.0f;
        return false;
    }

    // 2. TCRT5000 Yakinlik Sensoru Denetimi (2.5 cm esigi, aktif LOW dijital DO)
    if (isDockProximityDetected() || state_ == HOMING_STATE_DOCK) {
        state_ = HOMING_STATE_DOCK;
        aligning_in_place_ = false;
        *desired_v = 0.0f;
        *desired_turn = 0.0f;
        return true;
    }

    // 3. Kesmeden Gelen Son Darbe Zaman Damgalarini Atomik Olarak Oku
    uint32_t ll_ms, lr_ms, rl_ms, rr_ms;
    portENTER_CRITICAL(&ir_mux_);
    ll_ms = last_l_eye_l_led_ms_;
    lr_ms = last_l_eye_r_led_ms_;
    rl_ms = last_r_eye_l_led_ms_;
    rr_ms = last_r_eye_r_led_ms_;
    portEXIT_CRITICAL(&ir_mux_);

    const bool l_eye_sees_l = (ll_ms != 0U) && ((now_ms - ll_ms) <= IR_SEEN_TIMEOUT_MS);
    const bool l_eye_sees_r = (lr_ms != 0U) && ((now_ms - lr_ms) <= IR_SEEN_TIMEOUT_MS);
    const bool r_eye_sees_l = (rl_ms != 0U) && ((now_ms - rl_ms) <= IR_SEEN_TIMEOUT_MS);
    const bool r_eye_sees_r = (rr_ms != 0U) && ((now_ms - rr_ms) <= IR_SEEN_TIMEOUT_MS);

    const bool left_eye_seen = l_eye_sees_l || l_eye_sees_r;
    const bool right_eye_seen = r_eye_sees_l || r_eye_sees_r;

    ir_left_filt_ = 0.65f * ir_left_filt_ + 0.35f * (left_eye_seen ? 1.0f : 0.0f);
    ir_right_filt_ = 0.65f * ir_right_filt_ + 0.35f * (right_eye_seen ? 1.0f : 0.0f);
    const float ir_sum = ir_left_filt_ + ir_right_filt_;

    // Durum 1 - Yakin alan 28 mm bolme golgesi korumasi ve SCAN geri donusu
    if (!left_eye_seen && !right_eye_seen && ir_sum < 0.05f) {
        if (in_creep_ && (now_ms - last_seen_ir_ms_) <= HOMING_CREEP_BLIND_MS) {
            // Son 5.5 cm yakin alanda 28 mm bolme iki gozu birden golgelese bile
            // SCAN'e dusup donmek yerine hold esigi ustunde duz son surunme ile kenetlen.
            state_ = HOMING_STATE_CREEP;
            *desired_v = HOMING_FINAL_CREEP_MPS;
            *desired_turn = 0.0f;
            return true;
        }
        aligning_in_place_ = true;
        in_creep_ = false;
        if (now_ms - last_seen_ir_ms_ > 250U) {
            state_ = HOMING_STATE_SCAN;
            *desired_v = 0.0f;
            *desired_turn = (float)search_direction_ * HOMING_SEARCH_TURN_RATE;
        } else {
            *desired_v = 0.0f;
            *desired_turn = (float)search_direction_ * HOMING_SEARCH_TURN_RATE * 0.5f;
        }
        return true;
    }

    last_seen_ir_ms_ = now_ms;
    const float ir_diff = (ir_right_filt_ - ir_left_filt_) / (ir_sum + 1.0e-4f);
    if (fabsf(ir_diff) > 0.05f) {
        search_direction_ = (ir_diff >= 0.0f) ? 1 : -1;
    }

    // Durum 2 - ALIGN: Tek goz goruyorsa veya tarama sonrasi cift goz merkezlenene dek hizalan
    if (!(left_eye_seen && right_eye_seen)) {
        if (!in_creep_ && ir_sum < 0.55f) {
            aligning_in_place_ = true;
        }
    }

    // Dual-Beam Septum 4-Bit Goz Bazli 5-Bolge S-Egrisi Rehberligi
    const int l_votes = (int)l_eye_sees_l + (int)r_eye_sees_l;
    const int r_votes = (int)l_eye_sees_r + (int)r_eye_sees_r;
    float target_bias = 0.0f;
    if (l_votes > r_votes) {
        target_bias = (r_votes == 0) ? 0.65f : 0.42f;
    } else if (r_votes > l_votes) {
        target_bias = (l_votes == 0) ? -0.65f : -0.42f;
    } else if (l_votes == 1 && r_votes == 1 && fabsf(ir_diff) >= 0.35f &&
               fabsf(corridor_bias_filt_) > 0.12f) {
        target_bias = corridor_bias_filt_;
    }
    corridor_bias_filt_ = 0.65f * corridor_bias_filt_ + 0.35f * target_bias;
    const bool in_overlap_corridor = (fabsf(corridor_bias_filt_) < 0.12f) &&
                                     left_eye_seen && right_eye_seen &&
                                     (fabsf(ir_diff) < 0.45f);

    const float align_exit_diff = fmaxf(0.06f, fminf(0.35f, HOMING_DOCK_ALIGN_TOL_RAD * 4.0f));
    if (in_overlap_corridor && left_eye_seen && right_eye_seen &&
        !aligning_in_place_ && fabsf(ir_diff) <= align_exit_diff) {
        in_creep_ = true;
        aligning_in_place_ = false;
    }

    const float turn_err = aligning_in_place_
        ? (1.20f * ir_diff)
        : (in_overlap_corridor
            ? (1.35f * ir_diff)
            : (0.55f * ir_diff + 1.00f * corridor_bias_filt_));
    if (aligning_in_place_ && left_eye_seen && right_eye_seen &&
        fabsf(ir_diff) <= align_exit_diff) {
        aligning_in_place_ = false;
    }

    const float turn_gain = (aligning_in_place_ || in_overlap_corridor)
        ? HOMING_KP_IR_TURN
        : HOMING_KP_BEARING_TURN;
    float raw_turn = turn_gain * turn_err;
    if (raw_turn > HOMING_MAX_TURN_RATE) {
        raw_turn = HOMING_MAX_TURN_RATE;
    } else if (raw_turn < -HOMING_MAX_TURN_RATE) {
        raw_turn = -HOMING_MAX_TURN_RATE;
    }

    if (straighten_cooldown_steps_ > 0) {
        straighten_cooldown_steps_--;
    }
    const bool rotate_first = (fabsf(turn_err) > 0.85f);
    const float straighten_enter = fmaxf(0.06f, fminf(0.14f, HOMING_DOCK_ALIGN_TOL_RAD * 2.5f));
    bool centerline_straighten = (in_overlap_corridor && in_creep_ && (straighten_cooldown_steps_ == 0) && fabsf(ir_diff) > straighten_enter);
    if (centerline_straighten) {
        straighten_steps_++;
        if (straighten_steps_ >= 120) {
            centerline_straighten = false;
            straighten_steps_ = 0;
            straighten_cooldown_steps_ = 120;
        }
    } else {
        straighten_steps_ = 0;
    }

    if (aligning_in_place_ || rotate_first) {
        state_ = HOMING_STATE_ALIGN;
        *desired_v = 0.0f;
        *desired_turn = raw_turn;
    } else if (centerline_straighten) {
        state_ = HOMING_STATE_CREEP;
        *desired_v = 0.0f;
        *desired_turn = raw_turn;
    } else if (in_creep_) {
        state_ = HOMING_STATE_CREEP;
        float corridor_gate = in_overlap_corridor ? 1.0f : (1.0f - 1.3f * fabsf(corridor_bias_filt_));
        if (corridor_gate < 0.32f) corridor_gate = 0.32f;
        if (corridor_gate > 1.0f) corridor_gate = 1.0f;

        const float v_cmd = HOMING_CREEP_SPEED_MPS * corridor_gate * fmaxf(0.35f, cosf(turn_err * 2.0f));
        *desired_v = fmaxf(0.020f, v_cmd);
        *desired_turn = raw_turn;
    } else {
        state_ = HOMING_STATE_APPROACH;
        float corridor_gate = in_overlap_corridor ? 1.0f : (1.0f - 1.1f * fabsf(corridor_bias_filt_));
        if (corridor_gate < 0.35f) corridor_gate = 0.35f;
        if (corridor_gate > 1.0f) corridor_gate = 1.0f;

        const float v_cmd = HOMING_CRUISE_SPEED_MPS * corridor_gate * fmaxf(0.35f, cosf(turn_err * 1.5f));
        *desired_v = fmaxf(0.024f, v_cmd);
        *desired_turn = raw_turn;
    }

    return true;
}
