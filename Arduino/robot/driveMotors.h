#ifndef DRIVE_MOTORS_H
#define DRIVE_MOTORS_H

#include <Arduino.h>

#define EN1 D8
#define IN1 D5
#define IN2 D37
#define EN2 D7
#define IN3 D33
#define IN4 D39

void driveMotors(int16_t V_motor_left, int16_t V_motor_right);

float deadZone(float COMMAND, int8_t THRESHOLD_DEADBAND, float THRESHOLD_COMMAND);

#endif
