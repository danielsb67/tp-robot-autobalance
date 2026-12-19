#include "Arduino.h"
#include "timer.h"

// Réglage de TIMER1 (question 3.1.2)
//   TCCR1A = 0x00 : sorties OC1A/B/C déconnectées, WGM11:10 = 00
//   TCCR1B = 0x02 : WGM13:12 = 00 (mode normal), CS12:10 = 010 (prescaler 8, 1 tick = 0,5 µs)
//   TIMSK1 = 0x01 : TOIE1 = 1, interruption au débordement
// Le compteur part de 45536 et déborde à 65536 : 20000 ticks x 0,5 µs = 10 ms.
// L'ISR recharge TCNT1 à chaque débordement.

void timer1Start()
{
  TCNT1  = TCNT1_offset;
  OCR1A  = 0x0000;  // comparaison non utilisée
  OCR1B  = 0x0000;
  OCR1C  = 0x0000;
  ICR1   = 0x0000;  // capture non utilisée
  TCCR1A = 0x00;
  TCCR1C = 0x00;
  TCCR1B = 0x02;    // mode normal, prescaler 8 : le comptage démarre ici
  TIMSK1 = 0x01;    // interruption au débordement
}

void timer5Start()
{
  TCNT5  = TCNT5_offset;
  OCR5A  = 0x0000;
  OCR5B  = 0x0000;
  OCR5C  = 0x0000;
  ICR5   = 0x0000;
  TCCR5A = 0x00;
  TCCR5C = 0x00;
  TCCR5B = 0x00;    // prescaler à 0 : timer arrêté
  TIMSK5 = 0x01;
}
