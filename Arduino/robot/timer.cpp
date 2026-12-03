
#include "Arduino.h"
#include "timer.h"
/*
TCCR1B :
  Bit 7:6 – COM1A1  COM1A0
            0       0
            Normal port operation, OC1A disconnected
  Bit 5:4 – COM1B1  COM1B0
            0       0
            Normal port operation, OC1B disconnected
  Bit 3:2 – COM1C1  COM1C0
            0       1
            OC1C output overrides the normal port functionality of the I/O pin it is connected to
  Bit 1:0 – WGM11 WGM10
            0     0
            Normal port operation, OC1B disconnected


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
  TCCR1B = 0x00;    // Prescaler 
  TIMSK1 = 0x01;    // Enable Timer Overflow Interrupt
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