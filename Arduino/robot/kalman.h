#ifndef KALMAN_H
#define KALMAN_H

#include <Arduino.h>

class Kalman {
public:
    // Q_angle  : bruit de process sur l'angle      [deg^2]   (confiance dans le modèle/gyro)
    // Q_bias   : bruit de process sur le biais     [(deg/s)^2]
    // R_measure: bruit de mesure de l'accéléro     [deg^2]   (confiance dans l'accéléro)
    Kalman(float q_angle = 0.001f, float q_bias = 0.003f, float r_measure = 0.03f);

    // angle_meas : angle mesuré par l'accéléromètre [deg]
    // rate_meas  : vitesse angulaire du gyroscope, MÊME convention de signe que l'angle [deg/s]
    // dt         : période d'échantillonnage [s]
    // retour     : angle estimé [deg]
    float update(float angle_meas, float rate_meas, float dt);

private:
    float Q_angle, Q_bias, R_measure;
    float angle, bias, rate;
    float P[2][2];                                     // covariance de l'erreur d'estimation
};

#endif
