#ifndef IMU_H
#define IMU_H

#include "Arduino.h"
#include <MPU6050.h>
#include <I2Cdev.h>

#define rad_to_deg 57.3
#define deg_to_rad 0.0175
#define alpha_lpf 0.05
#define alpha_hpf 0.05
#define alpha_cf 0.98   // alpha du filtre complémentaire au démarrage (0.5 à l'origine : trop de bruit)

// Offsets du MPU6050, trouvés avec calibration.ino (module monté debout, axe X vertical)
#define OFF_AX 2100     // valeur ajustée à la main : 2421 donnait ax = 1,17 g
#define OFF_AY -1668
#define OFF_AZ 1693     // 3741 - 2048 : on retire le +1 g que calibration.ino impose sur Z
#define OFF_GX 38
#define OFF_GY -68
#define OFF_GZ 58

// Choix des axes selon le montage de l'IMU : robot droit, ax = +1 g.
// Quand le robot penche vers l'avant, az augmente et psi devient positif.
#define ACC_VERT   ax
#define ACC_AXE    az
#define GYRO_AXE   gy
#define GYRO_SIGNE (1)  // vérifié en 3.2 : avec -1 le gyro tournait à l'opposé de l'accéléro

extern volatile int16_t ax_raw, ay_raw, az_raw;
extern volatile int16_t gx_raw, gy_raw, gz_raw;
extern float ax, ay, az, gx, gy, gz;   // mesures en g et en deg/s
extern volatile float prev_psi, psi;
extern float psi_acc, psi_gyro;        // angle par l'accéléro seul et par le gyro seul [deg]
extern float psi_rate;                 // vitesse de tangage sans le biais [deg/s]
extern float alphaCF;                  // alpha du filtre complémentaire (réglable avec 'a')

// Démarre l'I2C et le MPU6050 avec ses offsets. Renvoie false si le capteur ne répond pas.
bool initMPU6050(int XAccelOffset, int YAccelOffset, int ZAccelOffset, int XGyroOffset, int YGyroOffset, int ZGyroOffset);

// Lit les 6 axes bruts du capteur.
void readMPU6050();

// Convertit les valeurs brutes en g et en deg/s.
void scaleMPU6050();

// Filtres passe-bas (accéléro) et passe-haut (gyro) du sujet, non utilisés ici.
void lpf(float* ax_addr, float* ay_addr, float* az_addr);
void hpf(float* gx, float* gy);

// Mesure le biais du gyro sur n lectures. Le robot doit rester immobile.
void calibGyroBias(uint16_t n);

// Lit le capteur et renvoie l'angle donné par l'accéléromètre seul [deg].
float readAccAngle();

// Lit le capteur et renvoie l'angle psi par filtre complémentaire [deg].
// Met aussi à jour psi_acc, psi_gyro et psi_rate.
float getAngle();

#endif
