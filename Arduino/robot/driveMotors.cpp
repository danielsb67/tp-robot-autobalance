#include "driveMotors.h"

void motorsInit() {
    pinMode(EN1, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
    pinMode(EN2, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
    driveMotors(0, 0);
}

void driveMotors(int16_t V_motor_left, int16_t V_motor_right) {
    // Moteur gauche
    int16_t V_left = constrain(V_motor_left, -255, 255);
    analogWrite(EN1, abs(V_left));
    if (V_left >= 0) {
        digitalWrite(IN1, HIGH);
        digitalWrite(IN2, LOW);
    } else {
        digitalWrite(IN1, LOW);
        digitalWrite(IN2, HIGH);
    }

    // Moteur droit
    int16_t V_right = constrain(V_motor_right, -255, 255);
    analogWrite(EN2, abs(V_right));
    if (V_right >= 0) {
        digitalWrite(IN3, HIGH);
        digitalWrite(IN4, LOW);
    } else {
        digitalWrite(IN3, LOW);
        digitalWrite(IN4, HIGH);
    }
}

float deadZone(float CMD_in, int8_t DEADBAND_PWM, float CMD_THRESHOLD){
    float CMD_out = 0;
    if (fabs(CMD_in) >= CMD_THRESHOLD) CMD_out = copysign(DEADBAND_PWM + (255.0f-DEADBAND_PWM)*fabs(CMD_in)/255.0f, CMD_in);
    else CMD_out = CMD_in/CMD_THRESHOLD*DEADBAND_PWM;
    return CMD_out;
}

void motorsCommand(float u, uint8_t dzLeft, uint8_t dzRight, float gainRight) {
    int16_t cmdG = (int16_t)(SENS_MOTEUR * deadZone(u, dzLeft, 1.0f));
    int16_t cmdD = (int16_t)(SENS_MOTEUR * deadZone(u, dzRight, 1.0f) * gainRight);
    driveMotors(cmdG, cmdD);
}
