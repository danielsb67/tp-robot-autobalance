#ifndef DRIVE_MOTORS_H
#define DRIVE_MOTORS_H

#include <Arduino.h>

#define EN1 // PIN LEFT MOTOR
#define IN1 // PIN LEFT MOTOR
#define IN2 // PIN LEFT MOTOR
#define EN2 // PIN RIGHT MOTOR
#define IN3 // PIN RIGHT MOTOR
#define IN4 // PIN RIGHT MOTOR

void driveMotors(int16_t V_motor_left, int16_t V_motor_right);

float deadZone(float COMMAND, int8_t THRESHOLD_DEADBAND, float THRESHOLD_COMMAND);

#endif