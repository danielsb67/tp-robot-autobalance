#ifndef PID_H
#define PID_H

#include <Arduino.h>

// Correcteur PID avec anti-windup et sortie bornée entre min_val et max_val.
class PID {
private:
    float kp, ki, kd;
    float integral;
    float prev_measurement;
    float output_min, output_max;
    bool first;

public:
    PID(float p, float i, float d, float min_val, float max_val);

    // Calcule la commande. La dérivée est prise sur la mesure (différence entre deux appels).
    float compute(float setpoint, float measurement);

    // Même calcul, mais la dérivée de la mesure est donnée directement (vitesse du gyro, moins bruitée).
    float compute(float setpoint, float measurement, float rate);

    void setGains(float p, float i, float d);

    // Vide l'intégrale. À appeler quand on relance les moteurs ou qu'on change un réglage.
    void reset();

    float getKp() { return kp; }
    float getKi() { return ki; }
    float getKd() { return kd; }
};

#endif
