void setup() {
  Serial.begin(115200);
  pinMode(A0, INPUT);
}

void loop() {
  uint32_t Vbatt = 0;
  for(int i = 0; i < 16; i++) {
    Vbatt = Vbatt + analogReadMilliVolts(A0);
  }
  float Vbattf = 2 * Vbatt / 16 / 1000.0;
  Serial.println(Vbattf, 3);
  delay(1000);
}
