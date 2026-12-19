// Liste toutes les 2 s les adresses des composants branchés sur le bus I2C (SDA D20, SCL D21).
// Sert à vérifier que le MPU6050 répond bien à 0x68.
#include <Wire.h>

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setWireTimeout(3000, true);   // evite de bloquer si le bus est coince
}

void loop() {
  uint8_t n = 0;
  Serial.println(F("Scan I2C..."));
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    uint8_t err = Wire.endTransmission();
    if (err == 0) { Serial.print(F("  Trouve : 0x")); Serial.println(addr, HEX); n++; }
    else if (err == 5) { Serial.println(F("  Timeout : bus bloque (SDA/SCL mal branches ?)")); break; }
  }
  Serial.println(n ? F("Fin du scan.\n") : F("Aucun composant trouve.\n"));
  delay(2000);
}
