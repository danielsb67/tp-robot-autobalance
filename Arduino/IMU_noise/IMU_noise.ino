// Partie 4.1 : caracterisation du bruit de l'IMU (robot IMMOBILE, moteurs non alimentes)
//
// - acquisition de NB_POINTS mesures a Ts = 10 ms (30000 points = 5 min)
// - LED broche 13 : clignote pendant l'acquisition, reste allumee a la fin
// - sortie serie 115200 bauds, une ligne par echantillon : "psi_acc psi_gyro"
//     psi_acc  = angle accelero = atan2(ACC_AXE, ACC_VERT) [deg]
//     psi_gyro = vitesse de tangage du gyro (GYRO_SIGNE * GYRO_AXE) [deg/s], SANS retrait du biais
//                -> sa moyenne sur l'enregistrement = biais de derive, son ecart-type = bruit du gyro
// - les lignes d'information commencent par '#' (ignorees par tools/capture_serial.py)
// - format compatible read_file.m / kalman_analyse.m (valeurs separees par des espaces, alternance acc gyro)
//
// Demarrage : envoyer un caractere (le script de capture envoie 's'), ou taper s dans le moniteur serie.
#include "I2Cdev.h"
#include "MPU6050.h"
#include "Wire.h"

// ---- Memes reglages que Arduino/robot (module joy-it monte debout, axe X vertical) ----
#define OFF_AX 2100
#define OFF_AY -1668
#define OFF_AZ 1693
#define OFF_GX 38
#define OFF_GY -68
#define OFF_GZ 58

#define ACC_VERT   ax
#define ACC_AXE    az
#define GYRO_AXE   gy
#define GYRO_SIGNE (1)

#define rad_to_deg 57.2958f

// ---- Acquisition ----
#define TS_US       10000UL   // periode d'echantillonnage : 10 ms (comme TIMER1 du robot)
#define NB_POINTS   30000UL   // 30000 x 10 ms = 5 min (minimum demande : 1000 points)
#define NB_IGNORES  100       // 1 s de mise en route ignoree (filtres internes du capteur)
#define LED         13

MPU6050 imu;

void setup()
{
    Serial.begin(115200);
    pinMode(LED, OUTPUT);
    digitalWrite(LED, LOW);

    Wire.begin();
    Wire.setClock(400000);
    imu.initialize();                // +/- 2 g (16384 LSB/g), +/- 250 deg/s (131 LSB/(deg/s)), DLPF par defaut
    imu.setXAccelOffset(OFF_AX);
    imu.setYAccelOffset(OFF_AY);
    imu.setZAccelOffset(OFF_AZ);
    imu.setXGyroOffset(OFF_GX);
    imu.setYGyroOffset(OFF_GY);
    imu.setZGyroOffset(OFF_GZ);

    Serial.println(imu.testConnection() ? F("# MPU6050 OK") : F("# ERREUR : MPU6050 absent"));
    Serial.print(F("# Acquisition de ")); Serial.print(NB_POINTS);
    Serial.print(F(" points a Ts = ")); Serial.print(TS_US / 1000); Serial.println(F(" ms"));
    Serial.println(F("# Colonnes : psi_acc[deg] psi_gyro[deg/s]"));

    // attente d'un caractere (le robot doit etre pose et immobile)
    while (Serial.available()) Serial.read();
    while (!Serial.available()) {
        Serial.println(F("# Envoie un caractere (s) pour demarrer"));
        digitalWrite(LED, !digitalRead(LED));
        delay(1000);
    }
    while (Serial.available()) Serial.read();
    digitalWrite(LED, LOW);
    Serial.println(F("# DEBUT"));
}

void loop()
{
    static uint32_t k = 0;
    static uint32_t tPrec = micros();
    static bool fini = false;

    if (fini) return;

    // cadencement a Ts : attente active (pas d'interruption, pas de moteur ici)
    if ((uint32_t)(micros() - tPrec) < TS_US) return;
    tPrec += TS_US;

    int16_t ax_raw, ay_raw, az_raw, gx_raw, gy_raw, gz_raw;
    imu.getMotion6(&ax_raw, &ay_raw, &az_raw, &gx_raw, &gy_raw, &gz_raw);
    float ax = ax_raw / 16384.0f, ay = ay_raw / 16384.0f, az = az_raw / 16384.0f;
    float gx = gx_raw / 131.0f,   gy = gy_raw / 131.0f,   gz = gz_raw / 131.0f;
    (void)ay; (void)gx; (void)gz;

    float psi_acc  = atan2(ACC_AXE, ACC_VERT) * rad_to_deg;   // [deg]
    float psi_gyro = GYRO_SIGNE * GYRO_AXE;                   // [deg/s]

    k++;
    if (k <= NB_IGNORES) return;

    Serial.print(psi_acc, 4);
    Serial.print(' ');
    Serial.println(psi_gyro, 4);

    // LED : clignote a 2 Hz pendant l'acquisition
    if (((k - NB_IGNORES) % 25) == 0) digitalWrite(LED, !digitalRead(LED));

    if (k - NB_IGNORES >= NB_POINTS) {
        fini = true;
        digitalWrite(LED, HIGH);      // acquisition terminee : LED fixe
        Serial.println(F("# FIN"));
    }
}
