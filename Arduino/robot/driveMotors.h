#ifndef DRIVE_MOTORS_H
#define DRIVE_MOTORS_H

#include <Arduino.h>

#define EN1 10  // moteur gauche : PWM (TIMER2)
#define IN1 31  // moteur gauche : sens
#define IN2 36  // moteur gauche : sens
#define EN2 6   // moteur droit : PWM (TIMER4)
#define IN3 32  // moteur droit : sens
#define IN4 34  // moteur droit : sens

#define DEADBAND    34    // PWM minimale pour que les roues démarrent (mesurée en 3.1.5)
#define SENS_MOTEUR (-1)  // à inverser si les roues accélèrent la chute au lieu de la rattraper

// Met les broches du L293D en sortie et arrête les moteurs.
void motorsInit();

// Envoie une PWM signée à chaque moteur, de -255 à 255 (le signe donne le sens).
void driveMotors(int16_t V_motor_left, int16_t V_motor_right);

// Compense la zone morte : une petite commande saute directement au seuil de démarrage.
float deadZone(float CMD_in, int8_t DEADBAND_PWM, float CMD_THRESHOLD);

// Applique la commande u du PID aux deux moteurs, avec la zone morte de chacun
// et un gain sur le moteur droit, plus lent que le gauche.
void motorsCommand(float u, uint8_t dzLeft, uint8_t dzRight, float gainRight);

#endif
