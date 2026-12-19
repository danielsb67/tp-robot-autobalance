#include "encoder.h"

volatile int32_t encoderLeft_ticks = 0;
volatile int32_t encoderRight_ticks = 0;
volatile float wheel_left_velocity = 0.0f;
volatile float wheel_right_velocity = 0.0f;
volatile float theta_wheel = 0.0f;

float wheelLeftPos = 0.0f;
float wheelLeftSpeed = 0.0f;
static int32_t ticksOrigine = 0, ticksPrec = 0;

void encoderInit()
{
  pinMode(EncAL, INPUT_PULLUP);
  pinMode(EncAR, INPUT_PULLUP);
  pinMode(EncBL, INPUT_PULLUP);
  pinMode(EncBR, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(EncAL), encoderLeft, CHANGE);
  attachInterrupt(digitalPinToInterrupt(EncAR), encoderRight, CHANGE);
}

// À chaque front de la voie A, la voie B donne le sens de rotation.
void encoderLeft(){
  int state = digitalRead(EncAL);
  if (digitalRead(EncBL))
    state ? encoderLeft_ticks-- : encoderLeft_ticks++;
  else
    state ? encoderLeft_ticks++ : encoderLeft_ticks--;
}

void encoderRight(){
  int state = digitalRead(EncAR);
  if (digitalRead(EncBR))
    state ? encoderRight_ticks++ : encoderRight_ticks--;
  else
    state ? encoderRight_ticks-- : encoderRight_ticks++;
}

int32_t encoderLeftRead()
{
  noInterrupts();               // un int32_t se lit en 4 octets : on bloque l'interruption le temps de la copie
  int32_t t = encoderLeft_ticks;
  interrupts();
  return t;
}

void wheelLeftReset()
{
  ticksOrigine = ticksPrec = encoderLeftRead();
  wheelLeftPos = wheelLeftSpeed = 0.0f;
}

void wheelLeftUpdate(float dt)
{
  int32_t t = encoderLeftRead();
  wheelLeftPos = (t - ticksOrigine) / TICKS_TOUR;
  float vInst = (t - ticksPrec) / TICKS_TOUR / dt;
  ticksPrec = t;
  wheelLeftSpeed += 0.3f * (vInst - wheelLeftSpeed);   // passe-bas : le codeur donne une vitesse en escalier
}
