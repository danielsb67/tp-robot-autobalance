#include <Wire.h>
#include <MPU6050.h>

MPU6050 imu;

// Composantes de l'accéléromètre et du gyroscope
int16_t ax, ay, az, gx, gy, gz;

// Angles calculés
float psi_acc = 0.0;
float psi_gyro = 0.0;
float omega = 0.0;

// Paramètres d'acquisition
const unsigned long Ts_ms = 10;       // Période = 10 ms
const unsigned long duree = 300000UL; // 5 minutes

unsigned long debut;
unsigned long derniereMesure;
unsigned long compteur = 0;

void setup() {
  Serial.begin(115200);
  Wire.begin();
  imu.initialize();

  pinMode(13, OUTPUT);
  digitalWrite(13, LOW);

  debut = millis();
  derniereMesure = debut;
}

void loop() {

  unsigned long maintenant = millis();

  // Acquisition pendant 5 minutes
  if (maintenant - debut < duree) {

    // Une mesure toutes les 10 ms
    if (maintenant - derniereMesure >= Ts_ms) {

      float dt = (maintenant - derniereMesure) / 1000.0;
      derniereMesure = maintenant;

      // Lecture du MPU6050
      imu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

      // Angle calculé avec l'accéléromètre (degrés)
      psi_acc = atan2(ay, az) * 180.0 / PI;

      // Vitesse angulaire du gyroscope (degrés/seconde)
      omega = gx / 131.0;

      // Intégration de la vitesse angulaire
      psi_gyro = psi_gyro + omega * dt;

      // Affichage CSV : psi_acc,psi_gyro
      Serial.print(psi_acc, 3);
      Serial.print(",");
      Serial.println(psi_gyro, 3);

      compteur++;

      // Changement d'état de la LED toutes les 25 mesures
      if (compteur % 25 == 0) {
        digitalWrite(13, !digitalRead(13));
      }
    }

  } else {

    // Fin de l'acquisition
    digitalWrite(13, HIGH);

    // Arrêt
    while (true);
  }
}
