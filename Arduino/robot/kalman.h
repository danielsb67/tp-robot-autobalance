#ifndef KALMAN_H
#define KALMAN_H

#include <Arduino.h>

// Partie 4 : filtre de Kalman a 2 etats pour l'angle de tangage
//   etat     x = [angle ; biais gyro]      (angle en deg, biais en deg/s)
//   entree   u = vitesse gyro (bloquee sur Ts, ZOH)
//   mesure   z = angle accelero
//   x_k = F x_{k-1} + B u_k   avec F = [1 -Ts ; 0 1], B = [Ts ; 0]
//   z_k = H x_k               avec H = [1 0]
class Kalman {
public:
    // Q_angle  : bruit de process sur l'angle      [deg^2/s]     (confiance dans le modele/gyro)
    // Q_bias   : bruit de process sur le biais     [(deg/s)^2/s] (vitesse de derive du biais)
    // R_measure: bruit de mesure de l'accelero     [deg^2]       (variance de psi_acc, mesuree en 4.1)
    Kalman(float q_angle = 0.001f, float q_bias = 0.003f, float r_measure = 0.03f);

    // angle_meas : angle mesure par l'accelerometre [deg]
    // rate_meas  : vitesse angulaire du gyroscope, MEME convention de signe que l'angle [deg/s]
    // dt         : periode d'echantillonnage [s]
    // retour     : angle estime [deg]
    float update(float angle_meas, float rate_meas, float dt);

    // Initialisation de l'angle (1re mesure accelero) : evite le transitoire depuis 0
    void setAngle(float a) { angle = a; }

    // Reglage en direct (moniteur serie)
    void setQangle(float q)   { Q_angle = q; }
    void setQbias(float q)    { Q_bias = q; }
    void setRmeasure(float r) { R_measure = r; }
    float getQangle() const   { return Q_angle; }
    float getQbias() const    { return Q_bias; }
    float getRmeasure() const { return R_measure; }

    // Lecture de l'etat et du gain (comparaison avec le filtre complementaire)
    float getAngle() const { return angle; }
    float getBias() const  { return bias; }
    float getRate() const  { return rate; }   // vitesse sans biais = u - biais estime
    float getK0() const    { return K[0]; }   // gain sur l'angle  (equivalent a 1 - alpha_cf)
    float getK1() const    { return K[1]; }   // gain sur le biais
    float getP00() const   { return P[0][0]; }

private:
    float Q_angle, Q_bias, R_measure;
    float angle, bias, rate;
    float P[2][2];                                     // covariance de l'erreur d'estimation
    float K[2];                                        // gain de Kalman (memorise pour l'affichage)
};

#endif
