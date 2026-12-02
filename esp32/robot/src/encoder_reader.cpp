#include "../include/encoder_reader.h"
#include <soc/gpio_struct.h>

// Statik ISR durum degiskenleri
volatile int32_t EncoderReader::count_left_ = 0;
volatile int32_t EncoderReader::count_right_ = 0;
volatile uint8_t EncoderReader::prev_state_left_ = 0;
volatile uint8_t EncoderReader::prev_state_right_ = 0;
volatile int8_t EncoderReader::last_dir_left_ = 0;
volatile int8_t EncoderReader::last_dir_right_ = 0;
volatile uint32_t EncoderReader::last_tick_us_left_ = 0;
volatile uint32_t EncoderReader::last_tick_us_right_ = 0;
volatile uint32_t EncoderReader::tick_dt_us_left_ = 0;
volatile uint32_t EncoderReader::tick_dt_us_right_ = 0;
portMUX_TYPE EncoderReader::isr_mux_ = portMUX_INITIALIZER_UNLOCKED;

namespace {
// Standart 4x kuadratur gecis tablosu: index = (prev_ab << 2) | curr_ab
const int8_t DRAM_ATTR kQuadTable[16] = {
     0, -1, +1,  0,
    +1,  0,  0, -1,
    -1,  0,  0, +1,
     0, +1, -1,  0
};

inline uint8_t IRAM_ATTR readPinInputFast(int pin) {
    if (pin >= 32) {
        return (uint8_t)((GPIO.in1.val >> (pin - 32)) & 1U);
    }
    return (uint8_t)((GPIO.in >> pin) & 1U);
}
} // namespace

void IRAM_ATTR EncoderReader::isrLeft() {
    uint8_t curr = (uint8_t)((readPinInputFast(PIN_ENC_L_A) << 1) | readPinInputFast(PIN_ENC_L_B));
    uint32_t now_us = (uint32_t)esp_timer_get_time();
    portENTER_CRITICAL_ISR(&isr_mux_);
    uint8_t idx = (uint8_t)((prev_state_left_ << 2) | curr);
    int8_t step = (int8_t)(kQuadTable[idx] * ENC_L_DIR);
    prev_state_left_ = curr;
    if (step != 0) {
        count_left_ += step;
        if (last_tick_us_left_ != 0U) {
            tick_dt_us_left_ = now_us - last_tick_us_left_;
        }
        last_tick_us_left_ = now_us;
        last_dir_left_ = step;
    }
    portEXIT_CRITICAL_ISR(&isr_mux_);
}

void IRAM_ATTR EncoderReader::isrRight() {
    uint8_t curr = (uint8_t)((readPinInputFast(PIN_ENC_R_A) << 1) | readPinInputFast(PIN_ENC_R_B));
    uint32_t now_us = (uint32_t)esp_timer_get_time();
    portENTER_CRITICAL_ISR(&isr_mux_);
    uint8_t idx = (uint8_t)((prev_state_right_ << 2) | curr);
    int8_t step = (int8_t)(kQuadTable[idx] * ENC_R_DIR);
    prev_state_right_ = curr;
    if (step != 0) {
        count_right_ += step;
        if (last_tick_us_right_ != 0U) {
            tick_dt_us_right_ = now_us - last_tick_us_right_;
        }
        last_tick_us_right_ = now_us;
        last_dir_right_ = step;
    }
    portEXIT_CRITICAL_ISR(&isr_mux_);
}

EncoderReader::EncoderReader()
    : prev_count_left_(0),
      prev_count_right_(0),
      filtered_vel_(0.0f),
      filtered_turn_omega_(0.0f),
      total_position_m_(0.0f),
      yaw_diff_rad_(0.0f) {
}

void EncoderReader::begin() {
    pinMode(PIN_ENC_L_A, INPUT);
    pinMode(PIN_ENC_L_B, INPUT);
    pinMode(PIN_ENC_R_A, INPUT);
    pinMode(PIN_ENC_R_B, INPUT);

    portENTER_CRITICAL(&isr_mux_);
    prev_state_left_ = (uint8_t)((readPinInputFast(PIN_ENC_L_A) << 1) | readPinInputFast(PIN_ENC_L_B));
    prev_state_right_ = (uint8_t)((readPinInputFast(PIN_ENC_R_A) << 1) | readPinInputFast(PIN_ENC_R_B));
    portEXIT_CRITICAL(&isr_mux_);

    attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), isrLeft, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_B), isrLeft, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), isrRight, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_B), isrRight, CHANGE);

    reset();
    Serial.println("[ENCODER] 4x kuadratur manyetik enkoder kesmeleri baslatildi (PPR: 1320)");
}

void EncoderReader::reset() {
    portENTER_CRITICAL(&isr_mux_);
    count_left_ = 0;
    count_right_ = 0;
    last_dir_left_ = 0;
    last_dir_right_ = 0;
    last_tick_us_left_ = 0;
    last_tick_us_right_ = 0;
    tick_dt_us_left_ = 0;
    tick_dt_us_right_ = 0;
    prev_state_left_ = (uint8_t)((readPinInputFast(PIN_ENC_L_A) << 1) | readPinInputFast(PIN_ENC_L_B));
    prev_state_right_ = (uint8_t)((readPinInputFast(PIN_ENC_R_A) << 1) | readPinInputFast(PIN_ENC_R_B));
    portEXIT_CRITICAL(&isr_mux_);

    prev_count_left_ = 0;
    prev_count_right_ = 0;
    filtered_vel_ = 0.0f;
    filtered_turn_omega_ = 0.0f;
    total_position_m_ = 0.0f;
    yaw_diff_rad_ = 0.0f;
}

int32_t EncoderReader::getTicksL() const {
    int32_t val;
    portENTER_CRITICAL(&isr_mux_);
    val = count_left_;
    portEXIT_CRITICAL(&isr_mux_);
    return val;
}

int32_t EncoderReader::getTicksR() const {
    int32_t val;
    portENTER_CRITICAL(&isr_mux_);
    val = count_right_;
    portEXIT_CRITICAL(&isr_mux_);
    return val;
}

void EncoderReader::updateOdometry(float dt, OdometryState_t* odo_state, float pitch_rate_rads) {
    if (!odo_state || dt <= 0.0001f) return;

    int32_t current_l, current_r;
    int8_t dir_l, dir_r;
    uint32_t last_us_l, last_us_r;
    uint32_t dt_us_l, dt_us_r;
    uint32_t now_us = 0;

    portENTER_CRITICAL(&isr_mux_);
    now_us = (uint32_t)esp_timer_get_time();
    current_l = count_left_;
    current_r = count_right_;
    dir_l = last_dir_left_;
    dir_r = last_dir_right_;
    last_us_l = last_tick_us_left_;
    last_us_r = last_tick_us_right_;
    dt_us_l = tick_dt_us_left_;
    dt_us_r = tick_dt_us_right_;
    portEXIT_CRITICAL(&isr_mux_);

    int32_t delta_l = current_l - prev_count_left_;
    int32_t delta_r = current_r - prev_count_right_;
    prev_count_left_ = current_l;
    prev_count_right_ = current_r;

    const float ticks_to_rad = (2.0f * 3.14159265f) / ENCODER_PPR;
    auto estimate_omega = [&](int32_t delta, int8_t dir, uint32_t last_us, uint32_t tick_dt_us) -> float {
        if (delta != 0) {
            return ((float)delta * ticks_to_rad) / dt;
        }
        // Dusuk hiz M/T kestirimi: son tikten beri <80 ms gectiyse hiz sifirlanmadan yumusak azalir
        if (last_us == 0U || dir == 0) {
            return 0.0f;
        }
        uint32_t age_us = now_us - last_us;
        if (age_us >= 80000U) {
            return 0.0f;
        }
        uint32_t eff_us = (tick_dt_us > age_us) ? tick_dt_us : age_us;
        float min_period_s = dt;
        float period_s = (float)eff_us * 1.0e-6f;
        if (period_s < min_period_s) period_s = min_period_s;
        return ((float)dir * ticks_to_rad) / period_s;
    };

    float omega_l = estimate_omega(delta_l, dir_l, last_us_l, dt_us_l);
    float omega_r = estimate_omega(delta_r, dir_r, last_us_r, dt_us_r);

    // Dogal ileri-pozitif eksen: +omega -> +v, +pitch_rate -> one yatma (v_world = v_enc + R * pitch_rate)
    float v_l = omega_l * WHEEL_RADIUS_M;
    float v_r = omega_r * WHEEL_RADIUS_M;
    float raw_vel = (v_l + v_r) * 0.5f + WHEEL_RADIUS_M * pitch_rate_rads;

    // Toplam mesafe tick farkindan ve govde acisal telafisinden entegre edilir
    float delta_pos = ((float)(delta_l + delta_r) * 0.5f) * ticks_to_rad * WHEEL_RADIUS_M
                      + WHEEL_RADIUS_M * pitch_rate_rads * dt;
    total_position_m_ += delta_pos;

    // Cizgisel hiz EMA filtresi
    filtered_vel_ = (1.0f - ODOMETRY_VEL_ALPHA) * filtered_vel_ + ODOMETRY_VEL_ALPHA * raw_vel;

    // Odometri durum yapisini doldur (+turn_omega = saga donus: sol +, sag -)
    float raw_turn_omega = (omega_l - omega_r) * 0.5f;
    yaw_diff_rad_ += raw_turn_omega * dt;
    filtered_turn_omega_ = (1.0f - TURN_OMEGA_ALPHA) * filtered_turn_omega_ +
                           TURN_OMEGA_ALPHA * raw_turn_omega;

    odo_state->enc_left_ticks = current_l;
    odo_state->enc_right_ticks = current_r;
    odo_state->omega_left_rads = omega_l;
    odo_state->omega_right_rads = omega_r;
    odo_state->linear_velocity_mps = raw_vel;
    odo_state->filtered_vel_mps = filtered_vel_;
    odo_state->linear_position_m = total_position_m_;
    odo_state->turn_omega_rads = filtered_turn_omega_;
    odo_state->yaw_diff_rad = yaw_diff_rad_;
}
