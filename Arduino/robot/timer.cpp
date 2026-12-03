
#include "Arduino.h"
#include "timer.h"
/*
TCCR1A :
  Bit 7:6 – COM1A1  COM1A0
            0       0
            Normal port operation, OC1A disconnected
  Bit 5:4 – COM1B1  COM1B0
            0       0
            Normal port operation, OC1B disconnected
  Bit 3:2 – COM1C1  COM1C0
            0       0
            Normal port operation, OC1C disconnected
  Bit 1:0 – WGM11 WGM10
            0     0
            Mode normal (WGM13:10 = 0000, avec WGM13:12 dans TCCR1B)
  -> TCCR1A = 0b00000000 = 0x00

TCCR1B :
  Bit 7:6 – ICNC1 ICES1   0 0   capture d'entrée non utilisée
  Bit 5   – réservé        0
  Bit 4:3 – WGM13 WGM12   0 0   mode normal
  Bit 2:0 – CS12 CS11 CS10  0 1 0   prescaler N = 8 -> 1 tick = 0,5 µs
  -> TCCR1B = 0b00000010 = 0x02

TIMSK1 :
  Bit 0   – TOIE1          1     interruption de débordement autorisée
  autres bits              0     interruptions de comparaison/capture non utilisées
  -> TIMSK1 = 0b00000001 = 0x01

Période : (65536 - TCNT1_offset) x 8 / 16 MHz = 20000 x 0,5 µs = 10 ms
*/



void timer1Start()
{
  TCNT1  = TCNT1_offset;
  OCR1A  = 0x0000;  // Output Compare Register (OCR) - Not used
  OCR1B  = 0x0000;  // Output Compare Register (OCR) - Not used
  OCR1C  = 0x0000;  // Output Compare Register (OCR) - Not used
  ICR1   = 0x0000;  // Input Capture Register (ICR)  - Not used
  TCCR1A = 0x00;
  TCCR1C = 0x00;
  TCCR1B = 0x02;    // Mode normal, prescaler N = 8 (CS12:10 = 010) : démarre le comptage
  TIMSK1 = 0x01;    // TOIE1 = 1 : Enable Timer Overflow Interrupt
}

void timer5Start()
{
  TCNT5  = TCNT5_offset;
  OCR5A  = 0x0000;  // Output Compare Register (OCR) - Not used
  OCR5B  = 0x0000;  // Output Compare Register (OCR) - Not used
  OCR5C  = 0x0000;  // Output Compare Register (OCR) - Not used
  ICR5   = 0x0000;  // Input Capture Register (ICR)  - Not used
  TCCR5A = 0x00;
  TCCR5C = 0x00;
  TCCR5B = 0x00;    // Prescaler
  TIMSK5 = 0x01;    // Enable Timer Overflow Interrupt
}