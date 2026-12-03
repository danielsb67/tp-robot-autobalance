// pid.h
#ifndef PID_H
#define PID_H

#include <Arduino.h>

class PID {
private:
    float kp, ki, kd;
    float integral;
    float prev_error;
    float output_min, output_max;

public:
    // Constructeur pour initialiser les gains
    PID(float p, float i, float d, float min_val, float max_val);
    // Méthode de calcul
    float compute(float setpoint, float measurement);
};

#endif