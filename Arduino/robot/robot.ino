#include "timer.h"
#include "driveMotors.h"
#include "encoder.h"

// TIMER1 (Ts = 10 ms) -> commande des moteurs (sujet 3.1) ; TIMER5 -> reserve (IMU, plus tard)
volatile bool isrSampleTime_imu = false;
volatile bool isrSampleTime_mot = false;

// --- Variables du banc d'essai 3.1.4 / 3.1.5 ---
int16_t pwmTest = 0;            // commande PWM appliquee aux 2 moteurs [-255..255]
bool modeDeadZone = false;      // true : on teste deadZone(2.0, pwmTest, 1.0)
unsigned long t_prev = 0, sumDt = 0;
uint8_t nbEch = 0;

void setup()
{
    Serial.begin(115200);

    // Broches du driver L293D en sortie (sinon analogWrite/digitalWrite sans effet fiable)
    pinMode(EN1, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
    pinMode(EN2, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
    driveMotors(0, 0);

    encoderInit();          // broches codeurs + interruptions sur fronts (INT0/D2, INT1/D3)
    timer1Start();          // Ts = 10 ms
    sei();

    t_prev = micros();
    Serial.println(F("Commandes : '+' / '-' = PWM +/-1, 'p' / 'm' = +/-10, '0' = stop, 'd' = test deadZone(2.0)"));
}

void loop()
{
    // --- Pilotage manuel depuis le moniteur serie ---
    if (Serial.available()) {
        char c = Serial.read();
        if (c == '+')      pwmTest = min(pwmTest + 1, 255);
        else if (c == '-') pwmTest = max(pwmTest - 1, -255);
        else if (c == 'p') pwmTest = min(pwmTest + 10, 255);
        else if (c == 'm') pwmTest = max(pwmTest - 10, -255);
        else if (c == '0') { pwmTest = 0; modeDeadZone = false; }
        else if (c == 'd') modeDeadZone = !modeDeadZone;
        else return;
        Serial.print(F("PWM = ")); Serial.print(pwmTest);
        Serial.println(modeDeadZone ? F("  [deadZone ON, cmd 2.0]") : F(""));
    }

    if (isrSampleTime_imu == true) {
        isrSampleTime_imu = false;
        // IMU : partie 3.2
    }

    if (isrSampleTime_mot == true) {
        isrSampleTime_mot = false;

        // 3.1.4 : la commande PWM est mise a jour a chaque Ts
        int16_t cmd = pwmTest;
        if (modeDeadZone) {
            int8_t deadband = (int8_t)constrain(abs(pwmTest), 0, 127);
            cmd = (int16_t)deadZone(2.0f, deadband, 1.0f);   // commande 2.0, seuil 1.0
        }
        driveMotors(cmd, cmd);

        // Validation : periode moyenne mesuree + ticks codeurs, affichage 1 fois par seconde
        unsigned long t = micros();
        sumDt += t - t_prev;
        t_prev = t;
        if (++nbEch >= 100) {
            noInterrupts();                       // lecture atomique des compteurs 32 bits
            int32_t tl = encoderLeft_ticks, tr = encoderRight_ticks;
            interrupts();
            Serial.print(F("Tmot moyen = ")); Serial.print(sumDt / 100);
            Serial.print(F(" us | ticks L = ")); Serial.print(tl);
            Serial.print(F(" R = ")); Serial.println(tr);
            nbEch = 0; sumDt = 0;
        }
    }
}

ISR(TIMER1_OVF_vect) {
    TCNT1 = TCNT1_offset;       // rechargement en premier
    isrSampleTime_mot = true;   // TIMER1 = commande moteurs (coherent avec le sujet 3.1)
}

ISR(TIMER5_OVF_vect) {
    TCNT5 = TCNT5_offset;
    isrSampleTime_imu = true;
}
