#include <Arduino.h>

/**
 * ================================================================================
 * SARJ ISTASYONU: CIFT HUZMELI 38 KHZ IR VERICI (ESP32)
 * ================================================================================
 * Robotun IRHomingController (2x TSOP2238, AGC2) alicilariyla tam uyumlu verici.
 * Wi-Fi ve Bluetooth kullanilmaz (sifir zamanlama titremesi / jitter).
 *
 * BAGLANTI SEMASI:
 *   ESP32-C3 SuperMini (varsayilan):
 *     GPIO 4  ---> [ 4.7 kOhm ] ---> Sol IR LED (+) / (-) ---> GND
 *     GPIO 3  ---> [ 4.7 kOhm ] ---> Sag IR LED (+) / (-) ---> GND
 *     (Dahili mavi LED: GPIO 8)
 *   ESP32 DevKit V1 (alternatif: -e esp32doit-devkit-v1):
 *     GPIO 25 ---> [ 4.7 kOhm ] ---> Sol IR LED (+) / (-) ---> GND
 *     GPIO 26 ---> [ 4.7 kOhm ] ---> Sag IR LED (+) / (-) ---> GND
 *     (Dahili mavi LED: GPIO 2)
 *   (Sol/Sag tanimi: Robot istasyona karsidan bakarken kendi sol ve sagi.)
 *
 * MENZIL VE ACI SINIRLAMA:
 *   - 30-40 cm menzil icin seri direnc: 4.7 kOhm (gerekirse 2.2k - 10k).
 *   - 90 derece (+/- 45 deg) koni icin: iki LED arasina 28 mm mat siyah bolme
 *     ve dis yanlarina 45 derecelik mat siyah yan siperlikler yerlestirin.
 *   - Seri monitor (115200 baud) canli ince ayar:
 *       [+] / [-] : 38 kHz tasiyici duty cycle %5 artir/azalt (%5 - %50)
 *       [s]       : Sol/Sag LED mantiksal cikislarini yer degistir (yon testi)
 *       [p]       : Mevcut ayarlari yazdir
 * ================================================================================
 */

// ---------------- DONANIM PINLERI ----------------
#if defined(CONFIG_IDF_TARGET_ESP32C3)
#define PIN_IR_LEFT             4           // Robot istasyona bakarken sol LED (2x600 us @ 1.2 ms)
#define PIN_IR_RIGHT            3           // Robot istasyona bakarken sag LED (2x600 us @ 2.4 ms)
#define PIN_STATUS_LED          8           // ESP32-C3 SuperMini dahili mavi LED
#else
#define PIN_IR_LEFT             25          // Robot istasyona bakarken sol LED (2x600 us @ 1.2 ms)
#define PIN_IR_RIGHT            26          // Robot istasyona bakarken sag LED (2x600 us @ 2.4 ms)
#define PIN_STATUS_LED          2           // Dahili durum LED'i (1 Hz yanip soner)
#endif

// ---------------- 38 KHZ TASIYICI VE CIFT-DARBE ZAMANLAMASI ----------------
#define IR_CARRIER_HZ           38000
#define IR_PWM_BITS             8
#define IR_PWM_MAX              ((1U << IR_PWM_BITS) - 1U)
#define IR_DUTY_PERCENT_DEFAULT 35          // %35 tasiyici duty (%5 - %50 arasi ayarlanabilir)
#define IR_PWM_CH_LEFT          0
#define IR_PWM_CH_RIGHT         1

// VS1838B ve TSOP2238/4838 darbe-kirpma bagisikli cift-kisa-darbe araligi protokolu:
//   Her tekil darbe 600 us (tum 38 kHz alicilarin optimal NEC darbe suresi).
//   Sol LED : 600 us ON + 600 us OFF  + 600 us ON -> baslangic araligi = 1200 us
//   Sag LED : 600 us ON + 1800 us OFF + 600 us ON -> baslangic araligi = 2400 us
#define BURST_PULSE_US          600U
#define PAIR_GAP_LEFT_US        600U
#define PAIR_GAP_RIGHT_US       1800U
#define INTER_CHANNEL_REST_US   11500U      // Kanallar arasi tam AGC dinlenmesi (11.5 ms)
#define FRAME_REST_US           11500U      // Cerceve sonu dinlenme (~36 Hz, %8.6 burst duty)

static uint8_t g_duty_percent = IR_DUTY_PERCENT_DEFAULT;
static uint8_t g_duty_raw = 0;
static bool g_swap_lr = false;
static uint32_t g_last_blink_ms = 0;
static bool g_led_state = false;

static void updateDutyRaw() {
    g_duty_raw = (uint8_t)((g_duty_percent * IR_PWM_MAX) / 100U);
}

static void writeCarrier(uint8_t pin, uint8_t channel, uint8_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    (void)channel;
    ledcWrite(pin, duty);
#else
    (void)pin;
    ledcWrite(channel, duty);
#endif
}

static void setupCarrierPin(uint8_t pin, uint8_t channel) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    (void)channel;
    ledcAttach(pin, IR_CARRIER_HZ, IR_PWM_BITS);
    ledcWrite(pin, 0);
#else
    ledcSetup(channel, IR_CARRIER_HZ, IR_PWM_BITS);
    ledcAttachPin(pin, channel);
    ledcWrite(channel, 0);
#endif
}

static void emitPulsePair(uint8_t pin, uint8_t channel, uint32_t pair_gap_us) {
    writeCarrier(pin, channel, g_duty_raw);
    delayMicroseconds(BURST_PULSE_US);
    writeCarrier(pin, channel, 0);
    delayMicroseconds(pair_gap_us);
    writeCarrier(pin, channel, g_duty_raw);
    delayMicroseconds(BURST_PULSE_US);
    writeCarrier(pin, channel, 0);
}

static void printStatus() {
    const uint8_t left_pin = g_swap_lr ? PIN_IR_RIGHT : PIN_IR_LEFT;
    const uint8_t right_pin = g_swap_lr ? PIN_IR_LEFT : PIN_IR_RIGHT;
    Serial.printf("[ISTASYON-IR] %d Hz | Duty: %%%u (%u/%u) | Sol(2x600@1.2ms)=GPIO%u | Sag(2x600@2.4ms)=GPIO%u | Swap=%s\n",
                  IR_CARRIER_HZ,
                  (unsigned)g_duty_percent,
                  (unsigned)g_duty_raw,
                  (unsigned)IR_PWM_MAX,
                  (unsigned)left_pin,
                  (unsigned)right_pin,
                  g_swap_lr ? "ON" : "OFF");
}

static void handleSerial() {
    while (Serial.available() > 0) {
        const char ch = (char)Serial.read();
        if (ch == '+' || ch == '=') {
            if (g_duty_percent <= 45U) {
                g_duty_percent += 5U;
            } else {
                g_duty_percent = 50U;
            }
            updateDutyRaw();
            printStatus();
        } else if (ch == '-' || ch == '_') {
            if (g_duty_percent >= 10U) {
                g_duty_percent -= 5U;
            } else {
                g_duty_percent = 5U;
            }
            updateDutyRaw();
            printStatus();
        } else if (ch == 's' || ch == 'S') {
            g_swap_lr = !g_swap_lr;
            printStatus();
        } else if (ch == 'p' || ch == 'P') {
            printStatus();
        }
    }
}

void setup() {
    Serial.begin(115200);
    pinMode(PIN_STATUS_LED, OUTPUT);
    digitalWrite(PIN_STATUS_LED, LOW);

    updateDutyRaw();
    setupCarrierPin(PIN_IR_LEFT, IR_PWM_CH_LEFT);
    setupCarrierPin(PIN_IR_RIGHT, IR_PWM_CH_RIGHT);

    delay(50);
    Serial.println("\n========================================================");
    Serial.println("SARJ ISTASYONU 38 kHz CIFT HUZMELI IR VERICI BASLATILDI");
    Serial.println("Komutlar: [+/-] Duty (%5-%50) | [s] Sol/Sag Degistir | [p] Durum");
    Serial.println("========================================================");
    printStatus();
}

void loop() {
    const uint8_t l_pin = g_swap_lr ? PIN_IR_RIGHT : PIN_IR_LEFT;
    const uint8_t l_ch  = g_swap_lr ? IR_PWM_CH_RIGHT : IR_PWM_CH_LEFT;
    const uint8_t r_pin = g_swap_lr ? PIN_IR_LEFT : PIN_IR_RIGHT;
    const uint8_t r_ch  = g_swap_lr ? IR_PWM_CH_LEFT : IR_PWM_CH_RIGHT;

    // 1. Sol IR LED cift-kisa-darbe (600 us ON + 600 us OFF + 600 us ON -> 1200 us aralik)
    emitPulsePair(l_pin, l_ch, PAIR_GAP_LEFT_US);

    // 2. Kanallar arasi tam AGC dinlenmesi (11.5 ms)
    delayMicroseconds(INTER_CHANNEL_REST_US);

    // 3. Sag IR LED cift-kisa-darbe (600 us ON + 1800 us OFF + 600 us ON -> 2400 us aralik)
    emitPulsePair(r_pin, r_ch, PAIR_GAP_RIGHT_US);

    // 4. Dinlenme penceresinde seri komut & LED guncelleme (11.5 ms)
    handleSerial();
    const uint32_t now_ms = millis();
    if (now_ms - g_last_blink_ms >= 500U) {
        g_last_blink_ms = now_ms;
        g_led_state = !g_led_state;
        digitalWrite(PIN_STATUS_LED, g_led_state ? HIGH : LOW);
    }

    delayMicroseconds(FRAME_REST_US);
}
