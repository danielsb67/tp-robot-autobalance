#ifndef DRIVE_MOTORS_H
#define DRIVE_MOTORS_H

#include <Arduino.h>

#define EN1 10  // PIN LEFT MOTOR  (PWM, TIMER2)
#define IN1 31  // PIN LEFT MOTOR
#define IN2 36  // PIN LEFT MOTOR
#define EN2 6   // PIN RIGHT MOTOR (PWM, TIMER4)
#define IN3 32  // PIN RIGHT MOTOR
#define IN4 34  // PIN RIGHT MOTOR

void driveMotors(int16_t V_motor_left, int16_t V_motor_right);

float deadZone(float COMMAND, int8_t THRESHOLD_DEADBAND, float THRESHOLD_COMMAND);

#endif