#ifndef IMU_H
#define IMU_H

#include "Arduino.h"  // uint16_t is declared in the Arduino.h file
#include <MPU6050.h>
#include <I2Cdev.h>

#define rad_to_deg 57.3
#define deg_to_rad 0.0175
#define alpha_lpf 0.05  
#define alpha_hpf 0.05
#define alpha_cf 0.5  

extern volatile int16_t ax_raw, ay_raw, az_raw;
extern volatile int16_t gx_raw, gy_raw, gz_raw;
extern float ax, ay, az, gx, gy, gz;   // scales values after reading
extern volatile float prev_psi, psi;

void initMPU6050(int XAccelOffset, int YAccelOffset, int ZAccelOffset, int XGyroOffset, int YGyroOffset, int ZGyroOffset);

void readMPU6050();

void scaleMPU6050();

void lpf(int16_t* ax_addr, int16_t* ay_addr, int16_t* az_addr);

void hpf(float* gx, float* gy);

#endif