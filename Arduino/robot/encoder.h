#ifndef ENCODER_H
#define ENCODER_H

#include <Arduino.h>

#define EncAL 3   // roue gauche, voie A (INT1)
#define EncBL 23  // roue gauche, voie B
#define EncAR 2   // roue droite, voie A (INT0)
#define EncBR 25  // roue droite, voie B

// Constantes du sujet (210 impulsions par tour), non utilisées ici
const float ToRPM = 114.28f;
const float theta_Step = 0.030;

// Impulsions par tour de roue utilisées par la cascade. À vérifier en faisant un tour à la main :
// le sujet annonce 210, les gains de la cascade ont été réglés avec 700.
#define TICKS_TOUR 700.0f

extern volatile int32_t encoderLeft_ticks, encoderRight_ticks;   // comptées par les interruptions
extern volatile float   wheel_left_velocity, wheel_right_velocity; // squelette du sujet, non utilisé
extern volatile float   theta_wheel;                              // squelette du sujet, non utilisé

extern float wheelLeftPos;    // position de la roue gauche depuis le dernier reset [tours]
extern float wheelLeftSpeed;  // vitesse filtrée de la roue gauche [tours/s]

// Branche les interruptions des deux codeurs.
void encoderInit();

// Interruptions : comptent les impulsions de chaque roue, avec le sens de rotation.
void encoderLeft();
void encoderRight();

// Lit le compteur de la roue gauche sans risquer qu'une interruption le modifie pendant la lecture.
int32_t encoderLeftRead();

// Prend la position actuelle de la roue gauche comme nouvelle origine.
void wheelLeftReset();

// Met à jour la position et la vitesse de la roue gauche. À appeler toutes les dt secondes.
// Seule la roue gauche sert : le codeur droit est défaillant.
void wheelLeftUpdate(float dt);

#endif
