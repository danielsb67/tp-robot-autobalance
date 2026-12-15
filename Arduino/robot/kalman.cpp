// kalman.cpp - Partie 4.2 : filtre de Kalman angle + biais gyro
//
// Modele (Q1 a Q4) :
//   x = [angle ; bias]       u = vitesse gyro mesuree (ZOH sur dt)     z = angle accelero
//   angle_k = angle_{k-1} + dt * (u_k - bias_{k-1})
//   bias_k  = bias_{k-1}                       (biais quasi constant, marche aleatoire)
//   => F = [1 -dt ; 0 1]    B = [dt ; 0]    H = [1 0]
//   Q = [Q_angle 0 ; 0 Q_bias] * dt   (bruit de process)    R = R_measure (bruit accelero)
//
// Toutes les matrices sont 2x2 ou 2x1 : les produits sont ecrits a la main
// (pas de bibliotheque matricielle sur l'ATmega2560, et c'est plus rapide).
#include "kalman.h"

// Q5 : constructeur
Kalman::Kalman(float q_angle, float q_bias, float r_measure) {
    Q_angle   = q_angle;
    Q_bias    = q_bias;
    R_measure = r_measure;

    angle = 0.0f;      // remis a la 1re mesure accelero par setAngle() (voir robot.ino)
    bias  = 0.0f;
    rate  = 0.0f;

    // P = 0 : on suppose l'etat initial connu (sujet). P grossit ensuite avec Q a chaque prediction.
    P[0][0] = 0.0f; P[0][1] = 0.0f;
    P[1][0] = 0.0f; P[1][1] = 0.0f;

    K[0] = 0.0f; K[1] = 0.0f;
}

float Kalman::update(float angle_meas, float rate_meas, float dt) {
    // ================= 1) PREDICTION =================

    // Q6 : x^-_k = F x_{k-1} + B u_k
    //   angle^- = angle + dt*(u - bias)      bias^- = bias
    rate   = rate_meas - bias;          // vitesse gyro corrigee du biais estime
    angle += dt * rate;

    // Q7 : P^-_k = F P_{k-1} F^T + Q      avec F = [1 -dt ; 0 1], Q = diag(Q_angle, Q_bias)*dt
    //   F P F^T = [ P00 - dt(P01+P10) + dt^2 P11 ,  P01 - dt P11 ]
    //             [ P10 - dt P11                 ,  P11          ]
    P[0][0] += dt * (dt * P[1][1] - P[0][1] - P[1][0] + Q_angle);
    P[0][1] -= dt * P[1][1];
    P[1][0] -= dt * P[1][1];
    P[1][1] += Q_bias * dt;

    // ================= 2) CORRECTION =================

    // Q8 : K = P^- H^T (H P^- H^T + R)^-1   en 2 etapes
    //   a) covariance de l'innovation S = H P^- H^T + R = P00 + R   (scalaire car 1 seule mesure)
    float S = P[0][0] + R_measure;
    //   b) K = P^- H^T / S = [P00 ; P10] / S   (l'inverse d'un scalaire = une division)
    K[0] = P[0][0] / S;
    K[1] = P[1][0] / S;

    // Q9 : innovation y = z - H x^- = angle accelero - angle predit
    float y = angle_meas - angle;
    //   x_k = x^-_k + K y
    angle += K[0] * y;
    bias  += K[1] * y;

    // Q10 : P_k = (I - K H) P^-_k     avec I - K H = [1-K0 0 ; -K1 1]
    //   on garde P00 et P01 avant modification (ils servent dans les 4 lignes)
    float P00_tmp = P[0][0];
    float P01_tmp = P[0][1];
    P[0][0] -= K[0] * P00_tmp;
    P[0][1] -= K[0] * P01_tmp;
    P[1][0] -= K[1] * P00_tmp;
    P[1][1] -= K[1] * P01_tmp;

    return angle;
}
