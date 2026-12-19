#include "kalman.h"

// Les matrices font au plus 2x2 : les produits sont développés à la main,
// c'est plus rapide sur l'ATmega2560 qu'une bibliothèque matricielle.

// Q5 : on stocke les bruits, l'état part de 0 et P = 0 (état initial supposé connu)
Kalman::Kalman(float q_angle, float q_bias, float r_measure) {
    Q_angle   = q_angle;
    Q_bias    = q_bias;
    R_measure = r_measure;

    angle = 0.0f;
    bias  = 0.0f;
    rate  = 0.0f;

    P[0][0] = 0.0f; P[0][1] = 0.0f;
    P[1][0] = 0.0f; P[1][1] = 0.0f;

    K[0] = 0.0f; K[1] = 0.0f;
}

float Kalman::update(float angle_meas, float rate_meas, float dt) {
    // Q6 : prédiction de l'état, x = F x + B u (le biais prédit ne change pas)
    rate   = rate_meas - bias;
    angle += dt * rate;

    // Q7 : prédiction de la covariance, P = F P F^T + Q
    P[0][0] += dt * (dt * P[1][1] - P[0][1] - P[1][0] + Q_angle);
    P[0][1] -= dt * P[1][1];
    P[1][0] -= dt * P[1][1];
    P[1][1] += Q_bias * dt;

    // Q8 : gain, d'abord S = H P H^T + R, puis K = P H^T / S (une seule mesure, donc S est un nombre)
    float S = P[0][0] + R_measure;
    K[0] = P[0][0] / S;
    K[1] = P[1][0] / S;

    // Q9 : innovation (écart entre l'accéléro et l'angle prédit), qui corrige l'angle et le biais
    float y = angle_meas - angle;
    angle += K[0] * y;
    bias  += K[1] * y;

    // Q10 : mise à jour de la covariance, P = (I - K H) P
    // On garde P00 et P01 avant de les modifier car les 4 lignes en ont besoin.
    float P00_tmp = P[0][0];
    float P01_tmp = P[0][1];
    P[0][0] -= K[0] * P00_tmp;
    P[0][1] -= K[0] * P01_tmp;
    P[1][0] -= K[1] * P00_tmp;
    P[1][1] -= K[1] * P01_tmp;

    return angle;
}
