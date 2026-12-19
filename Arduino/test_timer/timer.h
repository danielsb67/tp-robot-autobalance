#ifndef TIMER_H
#define TIMER_H

#define Ts 0.01               // période d'échantillonnage : 10 ms
#define fs 100                // fs = 1/Ts
#define TCNT1_offset 45536    // (65536 - 45536) x 0,5 µs = 10 ms
#define TCNT5_offset 45536

// Lance TIMER1 : une interruption toutes les 10 ms.
void timer1Start();

// Configure TIMER5 sans le démarrer (prescaler à 0), non utilisé.
void timer5Start();

#endif
