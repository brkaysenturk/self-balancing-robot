#ifndef IR_HOMING_H
#define IR_HOMING_H

#include <Arduino.h>
#include "robot_config.h"
#include "types.h"

/**
 * ================================================================================
 * OTONOM 38 KHZ IR ISTASYON YANASMA DENETLEYICISI (MODUL C)
 * ================================================================================
 * Katman 3 on kenarindaki 85 mm aralikli 2x TSOP2238 IR alicilarindan gelen aktif-LOW
 * burst sinyallerini ve istasyondaki 2x 38 kHz IR LED + 28 mm mat siyah bolme
 * (Dual-Beam Septum) koridor duty oranini okur.
 * - Sinyal yoksa: Oldugu yerde 1.10 rad/s radar taramasi (Search Scan)
 * - Sinyal yakalanirsa: Kesintisiz S-egrisi (corridor_bias) ve diferansiyel nirengi ile istasyona yonelme
 * - Istasyon tamponuna temas edilirse: Motorlari aninda durdurur ve Sarj LED'ini yakar
 * ================================================================================
 */

typedef enum {
    HOMING_STATE_INACTIVE = 0,
    HOMING_STATE_SCAN,          // Istasyon fenerini yerinde tarama
    HOMING_STATE_ALIGN,         // Tek goz veya tarama sonrasi yerinde hizalanma
    HOMING_STATE_APPROACH,      // Uzak mesafe diferansiyel IR yaklasma
    HOMING_STATE_CREEP,         // Yakin mesafe hassas yaklasma
    HOMING_STATE_DOCK           // Istasyona kenetlendi, sarj basladi
} HomingInternalState_t;

class IRHomingController {
public:
    IRHomingController();

    // IR GPIO pinlerini ve tampon switch girisini baslatir
    void begin();

    // Otonom yanasma modunu baslat
    void startHoming();

    // Otonom modu iptal et
    void stopHoming();

    // 100 Hz periyotta yanasma mantigini isletir
    // Donus: desired_v (m/s) ve desired_turn (rad/s) komutlarini gunceller
    bool update(float* desired_v, float* desired_turn);

    bool isHomingActive() const { return state_ != HOMING_STATE_INACTIVE; }
    bool isDocked() const { return state_ == HOMING_STATE_DOCK; }
    HomingInternalState_t getState() const { return state_; }

private:
    HomingInternalState_t state_;
    uint32_t start_time_ms_;
    uint32_t last_seen_ir_ms_;
    int search_direction_;      // +1 Saga tarama, -1 Sola tarama
    float ir_left_filt_;        // Sol TSOP2238 EMA burst gorunurlugu [0.0 - 1.0]
    float ir_right_filt_;       // Sag TSOP2238 EMA burst gorunurlugu [0.0 - 1.0]
    bool aligning_in_place_;    // Cift goz merkezlenene dek yerinde hizalanma histerezisi
    bool in_creep_;             // Yakin alan (<30 cm) hassas yanasma kilidi
};

#endif // IR_HOMING_H

