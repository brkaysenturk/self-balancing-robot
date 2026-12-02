#ifndef BENCH_IMU_H
#define BENCH_IMU_H

#include <Arduino.h>

void scanI2C();
bool initMPU6050();
void calibrateGyro(int samples = 300);
bool readRawIMU(float* ax, float* ay, float* az, float* gx_dps, float* gy_dps, float* gz_dps);
bool updateIMU(float* ax_out,
               float* ay_out,
               float* az_out,
               float* gx_out,
               float* gy_out,
               float* gz_out);
void readAndPrintIMU();

#endif // BENCH_IMU_H
