// Question 3.1.2 : vérifie que TIMER1 interrompt bien toutes les 10 ms.
// Le moniteur série affiche l'écart en µs entre deux interruptions (attendu : 10000).
#include "timer.h"

// Drapeaux levés par les ISR et lus dans loop() : volatile obligatoire
volatile bool isrSampleTime_imu = false;
volatile bool isrSampleTime_mot = false;

// Instant de la précédente interruption [µs]
unsigned long t_prev = 0;

void setup()
{
    Serial.begin(115200);   // Moniteur série : régler aussi 115200 bauds dans la fenêtre
    timer1Start();          // TIMER1 : mode normal, prescaler 8, offset 45536 -> 10 ms
    sei();                  // Autorise les interruptions globalement (bit I de SREG)
}

void loop()
{
    if (isrSampleTime_imu == true) {
        isrSampleTime_imu = false;          // On baisse le drapeau : une exécution par période

        unsigned long t = micros();         // Résolution 4 µs (TIMER0, pas de conflit avec TIMER1)
        Serial.println(t - t_prev);         // Attendu : ~10000 µs (la 1re valeur est fausse)
        t_prev = t;
    }

    if (isrSampleTime_mot == true) {
        isrSampleTime_mot = false;
        // TIMER5 non démarré pour l'instant (timer5Start() non appelé)
    }
}

ISR(TIMER1_OVF_vect) {
    TCNT1 = TCNT1_offset;       // Rechargement EN PREMIER (le compteur repart de 0 après débordement)
    isrSampleTime_imu = true;   // ISR courte : on lève juste le drapeau
}

ISR(TIMER5_OVF_vect) {
    TCNT5 = TCNT5_offset;
    isrSampleTime_mot = true;
}
