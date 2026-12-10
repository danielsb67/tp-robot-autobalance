#ifndef ENCODER_H
#define ENCODER_H

#include <Arduino.h>

#define EncAL 3   // LEFT  A - INT1/D3 (serigraphie carte)
#define EncBL 23  // LEFT  B
#define EncAR 2   // RIGHT A - INT0/D2 (serigraphie carte)
#define EncBR 25  // RIGHT B - D25 (serigraphie carte)

const float ToRPM = 114.28f;      // N_ticks = 7x30 = 210 ticks/revolution Interrupt on change -> 60x2/210x5ms = 114.28 if sampling time = 5ms
const float theta_Step = 0.030; // Angular step per tick = 2 x Pi / Ticks_Per_Revolution  with Ticks_Per_Revolution = 7x30 = 210

// --- Variables globales : DÉCLARATIONS (la définition est dans encoder.cpp) ---
extern volatile int32_t encoderLeft_ticks, encoderRight_ticks;   // écrites par les ISR des encodeurs
extern volatile float   wheel_left_velocity, wheel_right_velocity; // [rpm]  écrites par l'ISR du timer (20 ms)
extern volatile float   theta_wheel;                        // [rad]  écrite par l'ISR du timer (20 ms)

void encoderInit();
void encoderLeft();
void encoderRight();

#endif
