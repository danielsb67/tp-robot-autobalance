#include "encoder.h"

volatile int32_t encoderLeft_ticks = 0;
volatile int32_t encoderRight_ticks = 0;
volatile float wheel_left_velocity = 0.0f;
volatile float wheel_right_velocity = 0.0f;
volatile float theta_wheel      = 0.0f;

void encoderInit()
{
  pinMode(EncAL, INPUT_PULLUP); // Left  - Channel A
  pinMode(EncAR, INPUT_PULLUP); // Right - Channel A
  pinMode(EncBL, INPUT_PULLUP); // Left  - Channel B
  pinMode(EncBR, INPUT_PULLUP); // Right - Channel B
  // Attach interrupts for the encoder input pins
  attachInterrupt(digitalPinToInterrupt(EncAL), encoderLeft, CHANGE);
  attachInterrupt(digitalPinToInterrupt(EncAR), encoderRight, CHANGE);
}

void encoderLeft(){
  int state = digitalRead(EncAL);
  if(digitalRead(EncBL)) 
  state ? encoderLeft_ticks-- : encoderLeft_ticks++;
  else 
  state ? encoderLeft_ticks++ : encoderLeft_ticks--;
}

void encoderRight(){
  int state = digitalRead(EncAR);
  if(digitalRead(EncBR)) 
  state ? encoderRight_ticks++ : encoderRight_ticks--;
  else 
  state ? encoderRight_ticks-- : encoderRight_ticks++;
}
