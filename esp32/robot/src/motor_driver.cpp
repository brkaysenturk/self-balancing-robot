#include "../include/motor_driver.h"

namespace {
void pwmInitChannel(int pin, int channel) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    (void)channel;
    ledcAttach(pin, PWM_FREQUENCY_HZ, PWM_TIMER_BITS);
    ledcWrite(pin, 0);
#else
    ledcSetup(channel, PWM_FREQUENCY_HZ, PWM_TIMER_BITS);
    ledcAttachPin(pin, channel);
    ledcWrite(channel, 0);
#endif
}

void pwmWriteChannel(int pin, int channel, uint32_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    (void)channel;
    ledcWrite(pin, duty);
#else
    ledcWrite(channel, duty);
#endif
}
} // namespace

MotorDriver::MotorDriver() : enabled_(false) {
}

void MotorDriver::begin() {
    // Yon pinleri cikis olarak ayarlanir
    pinMode(PIN_TB6612_STBY, OUTPUT);
    pinMode(PIN_MOTOR_L_IN1, OUTPUT);
    pinMode(PIN_MOTOR_L_IN2, OUTPUT);
    pinMode(PIN_MOTOR_R_IN1, OUTPUT);
    pinMode(PIN_MOTOR_R_IN2, OUTPUT);

    // Baslangicta surucu guvenlik icin pasif kalir (STBY = LOW).
    // Gyro kalibrasyonu bitip denge guvenligi teyit edilmeden enable() cagrilmaz.
    digitalWrite(PIN_TB6612_STBY, LOW);
    digitalWrite(PIN_MOTOR_L_IN1, LOW);
    digitalWrite(PIN_MOTOR_L_IN2, LOW);
    digitalWrite(PIN_MOTOR_R_IN1, LOW);
    digitalWrite(PIN_MOTOR_R_IN2, LOW);
    enabled_ = false;

    // ESP32 LEDC Donanimsal PWM Ayarlari (20 kHz, 10-bit cozunurluk; v2 & v3 uyumlu)
    pwmInitChannel(PIN_MOTOR_L_PWM, PWM_CHANNEL_L);
    pwmInitChannel(PIN_MOTOR_R_PWM, PWM_CHANNEL_R);

    Serial.println("[TB6612] Motor surucu baslatildi (20 kHz PWM, STBY baslangicta pasif)");
}

void MotorDriver::enable() {
    digitalWrite(PIN_TB6612_STBY, HIGH);
    enabled_ = true;
}

void MotorDriver::emergencyStop() {
    digitalWrite(PIN_TB6612_STBY, LOW);
    pwmWriteChannel(PIN_MOTOR_L_PWM, PWM_CHANNEL_L, 0);
    pwmWriteChannel(PIN_MOTOR_R_PWM, PWM_CHANNEL_R, 0);
    digitalWrite(PIN_MOTOR_L_IN1, LOW);
    digitalWrite(PIN_MOTOR_L_IN2, LOW);
    digitalWrite(PIN_MOTOR_R_IN1, LOW);
    digitalWrite(PIN_MOTOR_R_IN2, LOW);
    enabled_ = false;
}

void MotorDriver::coast() {
    pwmWriteChannel(PIN_MOTOR_L_PWM, PWM_CHANNEL_L, 0);
    pwmWriteChannel(PIN_MOTOR_R_PWM, PWM_CHANNEL_R, 0);
    digitalWrite(PIN_MOTOR_L_IN1, LOW);
    digitalWrite(PIN_MOTOR_L_IN2, LOW);
    digitalWrite(PIN_MOTOR_R_IN1, LOW);
    digitalWrite(PIN_MOTOR_R_IN2, LOW);
}

void MotorDriver::brake() {
    pwmWriteChannel(PIN_MOTOR_L_PWM, PWM_CHANNEL_L, MAX_PWM_VALUE);
    pwmWriteChannel(PIN_MOTOR_R_PWM, PWM_CHANNEL_R, MAX_PWM_VALUE);
    digitalWrite(PIN_MOTOR_L_IN1, HIGH);
    digitalWrite(PIN_MOTOR_L_IN2, HIGH);
    digitalWrite(PIN_MOTOR_R_IN1, HIGH);
    digitalWrite(PIN_MOTOR_R_IN2, HIGH);
}

void MotorDriver::setPWM(int16_t pwm_left, int16_t pwm_right) {
    // E-Stop veya baslangic beklemesi sirasinda motorlar zorla aktif edilmez
    if (!enabled_) {
        return;
    }
    setMotorL(pwm_left);
    setMotorR(pwm_right);
}

void MotorDriver::setMotorL(int16_t speed) {
    int32_t signed_cmd = (int32_t)speed * MOTOR_L_DIR;
    if (signed_cmd > MAX_PWM_VALUE) signed_cmd = MAX_PWM_VALUE;
    if (signed_cmd < -MAX_PWM_VALUE) signed_cmd = -MAX_PWM_VALUE;

    if (signed_cmd > 0) {
        digitalWrite(PIN_MOTOR_L_IN1, HIGH);
        digitalWrite(PIN_MOTOR_L_IN2, LOW);
        pwmWriteChannel(PIN_MOTOR_L_PWM, PWM_CHANNEL_L, (uint32_t)signed_cmd);
    } else if (signed_cmd < 0) {
        digitalWrite(PIN_MOTOR_L_IN1, LOW);
        digitalWrite(PIN_MOTOR_L_IN2, HIGH);
        pwmWriteChannel(PIN_MOTOR_L_PWM, PWM_CHANNEL_L, (uint32_t)(-signed_cmd));
    } else {
        digitalWrite(PIN_MOTOR_L_IN1, HIGH);
        digitalWrite(PIN_MOTOR_L_IN2, HIGH);
        pwmWriteChannel(PIN_MOTOR_L_PWM, PWM_CHANNEL_L, 0);
    }
}

void MotorDriver::setMotorR(int16_t speed) {
    int32_t signed_cmd = (int32_t)speed * MOTOR_R_DIR;
    if (signed_cmd > MAX_PWM_VALUE) signed_cmd = MAX_PWM_VALUE;
    if (signed_cmd < -MAX_PWM_VALUE) signed_cmd = -MAX_PWM_VALUE;

    if (signed_cmd > 0) {
        digitalWrite(PIN_MOTOR_R_IN1, HIGH);
        digitalWrite(PIN_MOTOR_R_IN2, LOW);
        pwmWriteChannel(PIN_MOTOR_R_PWM, PWM_CHANNEL_R, (uint32_t)signed_cmd);
    } else if (signed_cmd < 0) {
        digitalWrite(PIN_MOTOR_R_IN1, LOW);
        digitalWrite(PIN_MOTOR_R_IN2, HIGH);
        pwmWriteChannel(PIN_MOTOR_R_PWM, PWM_CHANNEL_R, (uint32_t)(-signed_cmd));
    } else {
        digitalWrite(PIN_MOTOR_R_IN1, HIGH);
        digitalWrite(PIN_MOTOR_R_IN2, HIGH);
        pwmWriteChannel(PIN_MOTOR_R_PWM, PWM_CHANNEL_R, 0);
    }
}
