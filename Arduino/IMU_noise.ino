#include <Wire.h>
#include <MPU6050.h>

MPU6050 imu;

int16_t ax, ay, az, gx, gy, gz;

float psi_acc = 0.0;
float psi_gyro = 0.0;
float omega = 0.0;

const unsigned long Ts_ms = 10;
const unsigned long duree = 300000UL; // 5 minutes

unsigned long debut;
unsigned long derniereMesure;
unsigned long compteur = 0;

void setup() {
    Serial.begin(115200);
    Wire.begin();
    imu.initialize();

    pinMode(13, OUTPUT);

    debut = millis();
    derniereMesure = debut;
}

void loop() {
    unsigned long maintenant = millis();

    if (maintenant - debut < duree) {

        if (maintenant - derniereMesure >= Ts_ms) {

            float dt = (maintenant - derniereMesure) / 1000.0;
            derniereMesure = maintenant;

            imu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

            // Angle accéléromètre
            psi_acc = atan2(ay, az) * 180.0 / PI;

            // Vitesse angulaire gyroscope
            omega = gx / 131.0;

            // Angle gyroscope
            psi_gyro += omega * dt;

            // Envoi des deux angles au PC (CSV)
            Serial.print(psi_acc, 3);
            Serial.print(",");
            Serial.println(psi_gyro, 3);

            compteur++;

            if (compteur % 25 == 0) {
                digitalWrite(13, !digitalRead(13));
            }
        }

    } else {
        digitalWrite(13, HIGH);
        while (true);
    }
}
