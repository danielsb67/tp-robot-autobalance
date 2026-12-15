#ifndef IMU_H
#define IMU_H

#include "Arduino.h"  // uint16_t is declared in the Arduino.h file
#include <MPU6050.h>
#include <I2Cdev.h>

#define rad_to_deg 57.3
#define deg_to_rad 0.0175
#define alpha_lpf 0.05  
#define alpha_hpf 0.05
#define alpha_cf 0.98   // valeur par defaut du filtre complementaire (0.5 a l'origine : trop de bruit accelero)

// --- Choix des axes selon le montage de l'IMU sur le robot (a verifier au test 3.2) ---
// Module debout sur D16-D21 : robot droit, l axe X du capteur est vertical (ax = +1 g)
// Angle accelero : psi_acc = atan2(ACC_AXE, ACC_VERT) ; vitesse gyro : GYRO_SIGNE * GYRO_AXE
// Tangage autour de Y : penche vers l avant -> az augmente -> psi > 0 (convention du schema du sujet)
#define ACC_VERT   ax
#define ACC_AXE    az
#define GYRO_AXE   gy
#define GYRO_SIGNE (1)    // verifie au test 3.2 : avec -1, gyro variait a l oppose de acc

extern volatile int16_t ax_raw, ay_raw, az_raw;
extern volatile int16_t gx_raw, gy_raw, gz_raw;
extern float ax, ay, az, gx, gy, gz;   // scales values after reading
extern volatile float prev_psi, psi;
extern float psi_acc, psi_gyro;
extern float psi_rate;                 // vitesse de tangage [deg/s] (gyro, biais retire) -> action D        // angles accelero seul / gyro seul (validation 3.2)
extern float alphaCF;                  // coefficient du filtre complementaire (reglable)

bool initMPU6050(int XAccelOffset, int YAccelOffset, int ZAccelOffset, int XGyroOffset, int YGyroOffset, int ZGyroOffset);

void readMPU6050();

void scaleMPU6050();

void lpf(float* ax_addr, float* ay_addr, float* az_addr);

void hpf(float* gx, float* gy);

void calibGyroBias(uint16_t n);   // moyenne de la vitesse gyro au repos (robot immobile)

float getAngle();                  // angle d'inclinaison psi en degres (filtre complementaire)

#endif
