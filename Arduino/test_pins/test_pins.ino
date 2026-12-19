// Retrouve les broches des codeurs : on tourne une roue à la main et le moniteur série
// affiche chaque seconde les broches qui ont changé d'état.
// Broches exclues : 0/1 (série), 20/21 (I2C), 6, 10, 31, 32, 34, 36 (moteurs).
const uint8_t pins[] = {2,3,4,5,7,8,9,11,12,13,14,15,16,17,18,19,
                        22,23,24,25,26,27,28,29,30,33,35,37,38,39,40,41,42,43,44,45,46,47,48,49,50,51,52,53,
                        54,55,56,57,58,59,60,61,62,63,64,65,66,67,68,69};
const uint8_t N = sizeof(pins);
uint16_t cnt[sizeof(pins)];
uint8_t last[sizeof(pins)];
unsigned long t0;

void setup() {
  Serial.begin(115200);
  for (uint8_t i = 0; i < N; i++) { pinMode(pins[i], INPUT_PULLUP); last[i] = digitalRead(pins[i]); }
  Serial.println(F("Tourne une roue a la main (moteurs coupes)..."));
  t0 = millis();
}

void loop() {
  for (uint8_t i = 0; i < N; i++) {
    uint8_t v = digitalRead(pins[i]);
    if (v != last[i]) { cnt[i]++; last[i] = v; }
  }
  if (millis() - t0 >= 1000) {
    t0 = millis();
    bool any = false;
    for (uint8_t i = 0; i < N; i++) {
      if (cnt[i] > 0) { Serial.print(F("D")); Serial.print(pins[i]); Serial.print(F(" : ")); Serial.print(cnt[i]); Serial.print(F("  ")); any = true; cnt[i] = 0; }
    }
    Serial.println(any ? F("") : F("(rien)"));
  }
}
