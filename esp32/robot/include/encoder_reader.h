#ifndef ENCODER_READER_H
#define ENCODER_READER_H

#include <Arduino.h>
#include "robot_config.h"
#include "types.h"

/**
 * ================================================================================
 * MANYETIK ENKODER VE 4X KUADRATUR ODOMETRI HESAPLAYICI
 * ================================================================================
 * JGB37-520 arkasindaki Hall manyetik enkoderlerin A/B fazlarini dogrudan GPIO
 * register okuma + 4x kuadratur CHANGE kesmeleriyle (1320 PPR) sayar.
 * Dusuk hizlarda M/T zaman araligi kestirimi ile kuantizasyon sicramalarini azaltir.
 * ================================================================================
 */

class EncoderReader {
public:
    EncoderReader();

    // Enkoder GPIO kesmelerini baslatir
    void begin();

    // 100 Hz periyotta cagrilarak hiz, konum ve yonelim odometrisini gunceller
    void updateOdometry(float dt, OdometryState_t* odo_state, float pitch_rate_rads = 0.0f);

    // Konum ve tick sayaclarini sifirla
    void reset();

    // Ham tick degerleri
    int32_t getTicksL() const;
    int32_t getTicksR() const;

    // 4x kuadratur CHANGE kesme fonksiyonlari
    static void IRAM_ATTR isrLeft();
    static void IRAM_ATTR isrRight();

private:
    static volatile int32_t count_left_;
    static volatile int32_t count_right_;
    static volatile uint8_t prev_state_left_;
    static volatile uint8_t prev_state_right_;
    static volatile int8_t last_dir_left_;
    static volatile int8_t last_dir_right_;
    static volatile uint32_t last_tick_us_left_;
    static volatile uint32_t last_tick_us_right_;
    static volatile uint32_t tick_dt_us_left_;
    static volatile uint32_t tick_dt_us_right_;
    static portMUX_TYPE isr_mux_;

    int32_t prev_count_left_;
    int32_t prev_count_right_;
    float filtered_vel_;
    float filtered_turn_omega_;
    float total_position_m_;
    float yaw_diff_rad_;
};

#endif // ENCODER_READER_H
