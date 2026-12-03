#include "driveMotors.h"

void driveMotors(int16_t V_motor_left, int16_t V_motor_right) {
    // LEFT MOTOR
    int16_t V_left = constrain(V_motor_left, -255, 255);
    int PWM_left = abs(V_left);
    analogWrite(EN1, PWM_left);
    if (V_left >= 0) {        
        digitalWrite(IN1, HIGH);
        digitalWrite(IN2, LOW);

    } else {
        digitalWrite(IN1, LOW);
        digitalWrite(IN2, HIGH);
    }

    // RIGHT MOTOR
    int16_t V_right = constrain(V_motor_right, -255, 255);
    int PWM_right = abs(V_right);
    analogWrite(EN2, PWM_right);
    if (V_right >= 0) {
        digitalWrite(IN3, HIGH);
        digitalWrite(IN4, LOW);

    } else {
        digitalWrite(IN3, LOW);
        digitalWrite(IN4, HIGH);
    }
}


float deadZone(float CMD_in, int8_t DEADBAND, float CMD_THRESHOLD){
    float CMD_out = 0;
    if (fabs(CMD_in) >= CMD_THRESHOLD) CMD_out = copysign(DEADBAND + (255.0f-DEADBAND)*fabs(CMD_in)/255.0f, CMD_in);
    else CMD_out = CMD_in/CMD_THRESHOLD*DEADBAND;   
    return CMD_out;
}