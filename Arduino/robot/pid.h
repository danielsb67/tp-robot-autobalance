// pid.h
#ifndef PID_H
#define PID_H

#include <Arduino.h>

class PID {
private:
    float kp, ki, kd;
    float integral;
    float prev_measurement;
    float output_min, output_max;
    bool first;

public:
    // Constructeur pour initialiser les gains
    PID(float p, float i, float d, float min_val, float max_val);
    // Méthode de calcul
    float compute(float setpoint, float measurement);
    // Variante : derivee donnee directement par le gyro (pas de derivation numerique bruitee)
    float compute(float setpoint, float measurement, float rate);
    void setGains(float p, float i, float d);
    void reset();
    float getKp() { return kp; }
    float getKi() { return ki; }
    float getKd() { return kd; }
};

#endif
