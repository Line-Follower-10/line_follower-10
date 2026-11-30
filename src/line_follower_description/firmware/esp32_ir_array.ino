/*
 * Contoh firmware ESP32 DevKit + 5 modul reflektansi TCRT5000.
 * Urutan serial: left_outer,left_inner,center,right_inner,right_outer\n
 * Pastikan tegangan analog yang masuk ke ADC ESP32 tidak pernah melebihi 3.3 V.
 */
const int IR_PINS[5] = {36, 39, 34, 35, 32};

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);  // ESP32: nilai ADC umumnya 0..4095
  for (int i = 0; i < 5; ++i) {
    pinMode(IR_PINS[i], INPUT);
  }
}

void loop() {
  for (int i = 0; i < 5; ++i) {
    if (i > 0) Serial.print(',');
    Serial.print(analogRead(IR_PINS[i]));
  }
  Serial.println();
  delay(20);  // sekitar 50 Hz
}
