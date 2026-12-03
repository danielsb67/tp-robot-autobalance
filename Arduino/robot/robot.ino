#include "Arduino.h"
#include "timer.h"
#include "driveMotors.h"

volatile bool isrSampleTime_imu = false;
volatile bool isrSampleTime_mot = false;

void setup()
{
    // Configuration des broches du moteur gauche
    pinMode(EN1, OUTPUT);
    pinMode(IN1, OUTPUT);
    pinMode(IN2, OUTPUT);

    // Configuration des broches du moteur droit
    pinMode(EN2, OUTPUT);
    pinMode(IN3, OUTPUT);
    pinMode(IN4, OUTPUT);

    // Initialisation du Timer1
    timer1Start();
}

void loop()
{
    if (isrSampleTime_imu == true) {
        isrSampleTime_imu = false;
        // Traitement de l'IMU
    }

    if (isrSampleTime_mot == true) {
        isrSampleTime_mot = false;
        // Mise à jour des commandes des moteurs toutes les 10 ms
        driveMotors(0, 0);  // Left motor PWM = 50
    }
}

// Interruption du Timer1
ISR(TIMER1_OVF_vect) {
    TCNT1 = TCNT1_offset;
    isrSampleTime_mot = true;
}

// Interruption du Timer5
ISR(TIMER5_OVF_vect) {
    TCNT5 = TCNT5_offset;
    isrSampleTime_imu = true;
}
