#ifndef KALMAN_H
#define KALMAN_H

#include <Arduino.h>

// Filtre de Kalman à 2 états pour l'angle de tangage (partie 4.2).
//   état x = [angle ; biais du gyro], entrée u = vitesse du gyro, mesure z = angle de l'accéléro
//   F = [1 -Ts ; 0 1]   B = [Ts ; 0]   H = [1 0]
// On peut créer un objet par angle à filtrer (tangage, lacet...).
class Kalman {
public:
    // Q_angle : confiance dans le gyro [deg^2/s], Q_bias : vitesse de dérive du biais [(deg/s)^2/s],
    // R_measure : bruit de l'angle accéléro [deg^2], mesuré en 4.1.
    Kalman(float q_angle = 0.001f, float q_bias = 0.003f, float r_measure = 0.03f);

    // Un pas du filtre : prend l'angle accéléro [deg], la vitesse gyro [deg/s] et la période [s],
    // renvoie l'angle estimé [deg].
    float update(float angle_meas, float rate_meas, float dt);

    // Fixe l'angle de départ (sinon le filtre part de 0).
    void setAngle(float a) { angle = a; }

    // Réglage des bruits en direct
    void setQangle(float q)   { Q_angle = q; }
    void setQbias(float q)    { Q_bias = q; }
    void setRmeasure(float r) { R_measure = r; }
    float getQangle() const   { return Q_angle; }
    float getQbias() const    { return Q_bias; }
    float getRmeasure() const { return R_measure; }

    // Lecture de l'état et des gains
    float getAngle() const { return angle; }
    float getBias() const  { return bias; }
    float getRate() const  { return rate; }   // vitesse gyro sans le biais estimé
    float getK0() const    { return K[0]; }   // gain sur l'angle, à comparer à 1 - alpha_cf
    float getK1() const    { return K[1]; }   // gain sur le biais
    float getP00() const   { return P[0][0]; }

private:
    float Q_angle, Q_bias, R_measure;
    float angle, bias, rate;
    float P[2][2];   // covariance de l'erreur
    float K[2];      // gain de Kalman
};

#endif
