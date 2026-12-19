#include "pid.h"
#include "timer.h"

PID::PID(float p, float i, float d, float min_val, float max_val)
    : kp(p), ki(i), kd(d), integral(0.0f), prev_measurement(0.0f),
      output_min(min_val), output_max(max_val), first(true) {}

void PID::setGains(float p, float i, float d) { kp = p; ki = i; kd = d; }

void PID::reset() { integral = 0.0f; first = true; }

float PID::compute(float setpoint, float measurement)
{
    // Dérivée sur la mesure et non sur l'erreur : pas de pic quand la consigne change
    float rate = first ? 0.0f : (measurement - prev_measurement) / Ts;
    prev_measurement = measurement;
    first = false;
    return compute(setpoint, measurement, rate);
}

// u = kp*e + ki*somme(e*Ts) + kd*de/dt, avec e = consigne - mesure
float PID::compute(float setpoint, float measurement, float rate)
{
    float error = setpoint - measurement;
    float deriv = -rate;                     // de/dt = -d(mesure)/dt quand la consigne est fixe

    // Anti-windup : si la sortie sature, on n'accumule pas l'intégrale
    float u_sans_i = kp * error + kd * deriv;
    float integral_new = integral + error * Ts;
    float u = u_sans_i + ki * integral_new;
    if ((u < output_max && u > output_min) || ki == 0.0f) integral = integral_new;
    else u = u_sans_i + ki * integral;

    return constrain(u, output_min, output_max);
}
