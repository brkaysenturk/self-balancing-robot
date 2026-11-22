#include "ir_homing.h"
#include <math.h>

IRHomingController::IRHomingController()
    : state_(HOMING_STATE_INACTIVE),
      start_time_ms_(0),
      last_seen_ir_ms_(0),
      search_direction_(1),
      ir_left_filt_(0.0f),
      ir_right_filt_(0.0f),
      aligning_in_place_(false),
      in_creep_(false) {
}

void IRHomingController::begin() {
    // TSOP2238 aktif-LOW dijital alicilar
    pinMode(PIN_TSOP_LEFT, INPUT_PULLUP);
    pinMode(PIN_TSOP_RIGHT, INPUT_PULLUP);

    // Fiziksel tampon temas butonu (Normalde acik, temas aninda GND'ye ceker)
    pinMode(PIN_DOCK_BUMPER, INPUT_PULLUP);

    // Durum ve sarj gosterge LED'i
    pinMode(PIN_STATUS_LED, OUTPUT);
    digitalWrite(PIN_STATUS_LED, LOW);

    state_ = HOMING_STATE_INACTIVE;
    Serial.println("[IR_HOMING] 38 kHz TSOP2238 alici ve tampon girisleri baslatildi");
}

void IRHomingController::startHoming() {
    state_ = HOMING_STATE_SCAN;
    start_time_ms_ = millis();
    last_seen_ir_ms_ = millis();
    search_direction_ = 1; // Varsayilan saga tarama
    ir_left_filt_ = 0.0f;
    ir_right_filt_ = 0.0f;
    aligning_in_place_ = true;
    in_creep_ = false;
    digitalWrite(PIN_STATUS_LED, LOW);
    Serial.println("[IR_HOMING] Otonom istasyon yanasma modu AKTIF!");
}

void IRHomingController::stopHoming() {
    state_ = HOMING_STATE_INACTIVE;
    ir_left_filt_ = 0.0f;
    ir_right_filt_ = 0.0f;
    aligning_in_place_ = false;
    in_creep_ = false;
    digitalWrite(PIN_STATUS_LED, LOW);
    Serial.println("[IR_HOMING] Otonom yanasma durduruldu.");
}

bool IRHomingController::update(float* desired_v, float* desired_turn) {
    if (!desired_v || !desired_turn || state_ == HOMING_STATE_INACTIVE) {
        return false;
    }

    uint32_t now = millis();

    // 1. Emniyet Zaman Asimi Denetimi
    if (now - start_time_ms_ > HOMING_DOCK_TIMEOUT_MS) {
        Serial.println("[IR_HOMING] Emniyet zaman asimi (12s doldu)! Yanasma iptal edildi.");
        stopHoming();
        *desired_v = 0.0f;
        *desired_turn = 0.0f;
        return false;
    }

    // 2. Tampon Temas Denetimi (Istasyon dayanak temas bolgesi)
    // LOW = Buton basildi / temas gerceklesti
    if (digitalRead(PIN_DOCK_BUMPER) == LOW || state_ == HOMING_STATE_DOCK) {
        state_ = HOMING_STATE_DOCK;
        aligning_in_place_ = false;
        *desired_v = 0.0f;
        *desired_turn = 0.0f;
        digitalWrite(PIN_STATUS_LED, HIGH); // Modul D: Sarj basladi LED'i yanar
        return true;
    }

    // 3. TSOP2238 Aktif-LOW Burst Duty EMA Filtrelemesi (100 Hz ornekleme)
    const float raw_left = (digitalRead(PIN_TSOP_LEFT) == LOW) ? 1.0f : 0.0f;
    const float raw_right = (digitalRead(PIN_TSOP_RIGHT) == LOW) ? 1.0f : 0.0f;
    ir_left_filt_ = 0.65f * ir_left_filt_ + 0.35f * raw_left;
    ir_right_filt_ = 0.65f * ir_right_filt_ + 0.35f * raw_right;

    const float ir_sum = ir_left_filt_ + ir_right_filt_;
    const float min_eye = fminf(ir_left_filt_, ir_right_filt_);

    // Durum 1 — SCAN: Her iki gozde de burst sinyali yoksa yerinde tarama
    if (ir_sum < 0.05f) {
        aligning_in_place_ = true;
        in_creep_ = false;
        if (now - last_seen_ir_ms_ > 250U) {
            state_ = HOMING_STATE_SCAN;
            *desired_v = 0.0f;
            *desired_turn = (float)search_direction_ * HOMING_SEARCH_TURN_RATE;
        } else {
            // Kisa burst bosluklarinda son tarama yonunde yumusak donusu koru
            *desired_v = 0.0f;
            *desired_turn = (float)search_direction_ * HOMING_SEARCH_TURN_RATE * 0.5f;
        }
        return true;
    }

    last_seen_ir_ms_ = now;
    const float ir_diff = (ir_right_filt_ - ir_left_filt_) / (ir_sum + 1e-4f);
    if (fabsf(ir_diff) > 0.05f) {
        search_direction_ = (ir_diff >= 0.0f) ? 1 : -1;
    }

    // Durum 2 — ALIGN: Tek goz goruyorsa veya tarama sonrasi hedef yonelime oturana dek
    // histerezisli yerinde hizalanma (CREEP yakin alaninda paralaks nedeniyle tek goz
    // golgelense bile yerinde donmeye kilitlenmez)
    if (min_eye < 0.05f) {
        if (!in_creep_ && ir_sum < 0.75f) {
            aligning_in_place_ = true;
        }
    }

    if (ir_sum >= 0.75f) {
        in_creep_ = true;
        aligning_in_place_ = false;
    }

    // Durum 3 & 4 — APPROACH / CREEP: 2x IR LED + 28 mm Siyah Bolme (Dual-Beam Septum) S-Egrisi Yonlendirmesi
    // - Sol Bolge (Yalniz Sol LED ~%12.5 duty -> ort. duty < 0.20): +HOMING_CORRIDOR_BIAS (+0.48, saga/ortaya kir)
    // - Sag Bolge (Yalniz Sag LED ~%27.5 duty -> ort. duty 0.20..0.34): -HOMING_CORRIDOR_BIAS (-0.48, sola/ortaya kir)
    // - Orta Koridor (Iki LED ust uste ~%40 duty -> ort. duty >= 0.34): corridor_bias -> 0.0 (duz iceri gir)
    const float mean_duty = 0.5f * ir_sum;
    float raw_bias = 0.0f;
    if (mean_duty < 0.20f) {
        raw_bias = +HOMING_CORRIDOR_BIAS;
    } else if (mean_duty < 0.34f) {
        raw_bias = -HOMING_CORRIDOR_BIAS;
    } else {
        raw_bias = 0.0f;
    }

    // Yakin alanda (mean_duty >= 0.34) koridor ofsetini yumusakca sonumleyerek
    // robotun huni agzina girmeden once tam diklesmesini (ir_diff -> 0) saglar.
    float near_straighten = (0.42f - mean_duty) / 0.12f;
    if (near_straighten < 0.0f) near_straighten = 0.0f;
    if (near_straighten > 1.0f) near_straighten = 1.0f;
    const float corridor_bias = raw_bias * near_straighten;
    const bool in_overlap_corridor = (fabsf(corridor_bias) < 0.14f);

    const float steering_err = ir_diff + corridor_bias;
    const float turn_err = 0.55f * steering_err;
    if (aligning_in_place_ && min_eye >= 0.05f && (fabsf(turn_err) <= 0.42f || fabsf(ir_diff) <= 0.28f)) {
        aligning_in_place_ = false;
    }

    const float turn_gain = in_overlap_corridor ? (HOMING_KP_IR_TURN + 2.10f) : (HOMING_KP_IR_TURN + 1.45f);
    float raw_turn = turn_gain * turn_err;
    if (raw_turn > HOMING_MAX_TURN_RATE) {
        raw_turn = HOMING_MAX_TURN_RATE;
    } else if (raw_turn < -HOMING_MAX_TURN_RATE) {
        raw_turn = -HOMING_MAX_TURN_RATE;
    }

    const bool rotate_first = (fabsf(turn_err) > 0.85f);

    if (aligning_in_place_ || rotate_first) {
        state_ = HOMING_STATE_ALIGN;
        *desired_v = 0.0f;
        *desired_turn = raw_turn;
    } else if (in_creep_) {
        state_ = HOMING_STATE_CREEP;
        float corridor_gate = in_overlap_corridor ? 1.0f : (1.0f - 1.3f * fabsf(corridor_bias));
        if (corridor_gate < 0.40f) corridor_gate = 0.40f;
        if (corridor_gate > 1.0f) corridor_gate = 1.0f;

        float optical_scale = 1.18f - 0.90f * mean_duty;
        if (optical_scale < 0.25f) optical_scale = 0.25f;
        if (optical_scale > 0.58f) optical_scale = 0.58f;

        const float v_cmd = HOMING_CREEP_SPEED_MPS * optical_scale * corridor_gate * fmaxf(0.35f, cosf(turn_err * 2.0f));
        *desired_v = fmaxf(0.021f, v_cmd);
        *desired_turn = raw_turn;
    } else {
        state_ = HOMING_STATE_APPROACH;
        float corridor_gate = in_overlap_corridor ? 1.0f : (1.0f - 1.1f * fabsf(corridor_bias));
        if (corridor_gate < 0.50f) corridor_gate = 0.50f;
        if (corridor_gate > 1.0f) corridor_gate = 1.0f;

        const float v_cmd = HOMING_CRUISE_SPEED_MPS * 0.72f * corridor_gate * fmaxf(0.35f, cosf(turn_err * 1.5f));
        *desired_v = fmaxf(0.028f, v_cmd);
        *desired_turn = raw_turn;
    }

    return true;
}

