#include "bench_motor_enc.h"
#include "bench_config.h"
#include <soc/gpio_struct.h>

static volatile int32_t g_enc_l = 0;
static volatile int32_t g_enc_r = 0;
static volatile uint8_t g_prev_ab_l = 0;
static volatile uint8_t g_prev_ab_r = 0;
static portMUX_TYPE g_enc_mux = portMUX_INITIALIZER_UNLOCKED;

static const int8_t DRAM_ATTR kQuadTable[16] = {
     0, -1, +1,  0,
    +1,  0,  0, -1,
    -1,  0,  0, +1,
     0, +1, -1,  0
};

static inline uint8_t IRAM_ATTR readPinInputFast(int pin) {
    if (pin >= 32) {
        return (uint8_t)((GPIO.in1.val >> (pin - 32)) & 1U);
    }
    return (uint8_t)((GPIO.in >> pin) & 1U);
}

static void IRAM_ATTR isrEncL() {
    uint8_t curr = (uint8_t)((readPinInputFast(PIN_ENC_L_A) << 1) | readPinInputFast(PIN_ENC_L_B));
    portENTER_CRITICAL_ISR(&g_enc_mux);
    uint8_t idx = (uint8_t)((g_prev_ab_l << 2) | curr);
    int8_t step = (int8_t)(kQuadTable[idx] * ENC_L_DIR);
    g_prev_ab_l = curr;
    g_enc_l += step;
    portEXIT_CRITICAL_ISR(&g_enc_mux);
}

static void IRAM_ATTR isrEncR() {
    uint8_t curr = (uint8_t)((readPinInputFast(PIN_ENC_R_A) << 1) | readPinInputFast(PIN_ENC_R_B));
    portENTER_CRITICAL_ISR(&g_enc_mux);
    uint8_t idx = (uint8_t)((g_prev_ab_r << 2) | curr);
    int8_t step = (int8_t)(kQuadTable[idx] * ENC_R_DIR);
    g_prev_ab_r = curr;
    g_enc_r += step;
    portEXIT_CRITICAL_ISR(&g_enc_mux);
}

void initEncoders() {
    pinMode(PIN_ENC_L_A, INPUT);
    pinMode(PIN_ENC_L_B, INPUT);
    pinMode(PIN_ENC_R_A, INPUT);
    pinMode(PIN_ENC_R_B, INPUT);

    portENTER_CRITICAL(&g_enc_mux);
    g_prev_ab_l = (uint8_t)((readPinInputFast(PIN_ENC_L_A) << 1) | readPinInputFast(PIN_ENC_L_B));
    g_prev_ab_r = (uint8_t)((readPinInputFast(PIN_ENC_R_A) << 1) | readPinInputFast(PIN_ENC_R_B));
    portEXIT_CRITICAL(&g_enc_mux);

    attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), isrEncL, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_B), isrEncL, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), isrEncR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_B), isrEncR, CHANGE);
}

int32_t getEncL() {
    int32_t val;
    portENTER_CRITICAL(&g_enc_mux);
    val = g_enc_l;
    portEXIT_CRITICAL(&g_enc_mux);
    return val;
}

int32_t getEncR() {
    int32_t val;
    portENTER_CRITICAL(&g_enc_mux);
    val = g_enc_r;
    portEXIT_CRITICAL(&g_enc_mux);
    return val;
}

void resetEncoders() {
    portENTER_CRITICAL(&g_enc_mux);
    g_enc_l = 0;
    g_enc_r = 0;
    g_prev_ab_l = (uint8_t)((readPinInputFast(PIN_ENC_L_A) << 1) | readPinInputFast(PIN_ENC_L_B));
    g_prev_ab_r = (uint8_t)((readPinInputFast(PIN_ENC_R_A) << 1) | readPinInputFast(PIN_ENC_R_B));
    portEXIT_CRITICAL(&g_enc_mux);
}

static void pwmInitPin(int pin, int channel) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(pin, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcWrite(pin, 0);
#else
    ledcSetup(channel, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcAttachPin(pin, channel);
    ledcWrite(channel, 0);
#endif
}

static void pwmSet(int pin, int channel, uint32_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(pin, duty);
#else
    ledcWrite(channel, duty);
#endif
}

void initMotors() {
    pinMode(PIN_TB6612_STBY, OUTPUT);
    pinMode(PIN_MOTOR_L_IN1, OUTPUT);
    pinMode(PIN_MOTOR_L_IN2, OUTPUT);
    pinMode(PIN_MOTOR_R_IN1, OUTPUT);
    pinMode(PIN_MOTOR_R_IN2, OUTPUT);
    pwmInitPin(PIN_MOTOR_L_PWM, PWM_CH_L);
    pwmInitPin(PIN_MOTOR_R_PWM, PWM_CH_R);
    stopAllMotors();
}

void stopAllMotors() {
    g_cmd_l = 0;
    g_cmd_r = 0;
    digitalWrite(PIN_TB6612_STBY, LOW);
    pwmSet(PIN_MOTOR_L_PWM, PWM_CH_L, 0);
    pwmSet(PIN_MOTOR_R_PWM, PWM_CH_R, 0);
    digitalWrite(PIN_MOTOR_L_IN1, LOW);
    digitalWrite(PIN_MOTOR_L_IN2, LOW);
    digitalWrite(PIN_MOTOR_R_IN1, LOW);
    digitalWrite(PIN_MOTOR_R_IN2, LOW);
}

static void applyMotor(int in1, int in2, int pwm_pin, int ch, int speed) {
    if (speed > MAX_TEST_PWM) speed = MAX_TEST_PWM;
    if (speed < -MAX_TEST_PWM) speed = -MAX_TEST_PWM;

    if (speed > 0) {
        digitalWrite(in1, HIGH);
        digitalWrite(in2, LOW);
        pwmSet(pwm_pin, ch, (uint32_t)speed);
    } else if (speed < 0) {
        digitalWrite(in1, LOW);
        digitalWrite(in2, HIGH);
        pwmSet(pwm_pin, ch, (uint32_t)(-speed));
    } else {
        digitalWrite(in1, HIGH);
        digitalWrite(in2, HIGH);
        pwmSet(pwm_pin, ch, 0);
    }
}

void setRawMotors(int left_pwm, int right_pwm) {
    g_cmd_l = left_pwm;
    g_cmd_r = right_pwm;
    digitalWrite(PIN_TB6612_STBY, HIGH);
    applyMotor(PIN_MOTOR_L_IN1, PIN_MOTOR_L_IN2, PIN_MOTOR_L_PWM, PWM_CH_L, left_pwm);
    applyMotor(PIN_MOTOR_R_IN1, PIN_MOTOR_R_IN2, PIN_MOTOR_R_PWM, PWM_CH_R, right_pwm);
}

bool waitOrAbortMs(uint32_t duration_ms) {
    uint32_t start = millis();
    do {
        while (Serial.available() > 0) {
            char c = (char)Serial.read();
            if (c == ' ' || c == 's' || c == 'S') {
                stopAllMotors();
                g_mode = MODE_IDLE;
                Serial.println("[IPTAL] Test kullanici tarafindan durduruldu.");
                return false;
            }
        }
        uint32_t elapsed = millis() - start;
        if (elapsed >= duration_ms) break;
        uint32_t rem = duration_ms - elapsed;
        delay(rem < 5 ? rem : 5);
    } while (true);
    return true;
}

void driveTestMotors(int left_pwm, int right_pwm, const char* label) {
    g_mode = MODE_IDLE;
    g_manual_start_l = getEncL();
    g_manual_start_r = getEncR();
    g_manual_start_ms = millis();
    g_motor_timeout_ms = g_manual_start_ms;

    setRawMotors(left_pwm, right_pwm);

    Serial.printf("[MOTOR] %s -> Sol PWM: %+d, Sag PWM: %+d (4 sn sonra otomatik durur, Space ile hemen durdur)\n",
                  label, left_pwm, right_pwm);
}
