#include <Wire.h>

void setup() {
  Wire.begin();
  Wire.setWireTimeout(3000, true); // nu se blocheaza daca pierde contactul
  Serial.begin(9600);
}

void loop() {
  bool gasit = false;
  for (byte adr = 1; adr < 127; adr++) {
    Wire.beginTransmission(adr);
    if (Wire.endTransmission() == 0) {
      Serial.print("Gasit la 0x");
      Serial.println(adr, HEX);
      gasit = true;
    }
  }
  if (!gasit) Serial.println("Nimic...");
  delay(1000);
}
