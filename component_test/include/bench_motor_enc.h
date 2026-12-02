#ifndef BENCH_MOTOR_ENC_H
#define BENCH_MOTOR_ENC_H

#include <Arduino.h>

void initEncoders();
int32_t getEncL();
int32_t getEncR();
void resetEncoders();

void initMotors();
void stopAllMotors();
void setRawMotors(int left_pwm, int right_pwm);
bool waitOrAbortMs(uint32_t duration_ms);
void driveTestMotors(int left_pwm, int right_pwm, const char* label);

#endif // BENCH_MOTOR_ENC_H
