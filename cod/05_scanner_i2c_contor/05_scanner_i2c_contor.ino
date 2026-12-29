#include <Wire.h>

unsigned long total = 0, reusite = 0;

void setup() {
  Wire.begin();
  Wire.setWireTimeout(3000, true);   // nu se blocheaza daca pierde contactul
  Serial.begin(9600);
  Serial.println("Scanner I2C pornit");
}

void loop() {
  bool gasit = false;
  for (byte adr = 1; adr < 127; adr++) {
    Wire.beginTransmission(adr);
    if (Wire.endTransmission() == 0) {
      Serial.print("Gasit la 0x");
      Serial.print(adr, HEX);
      gasit = true;
    }
  }
  total++;
  if (gasit) reusite++;
  else Serial.print("Nimic...");

  Serial.print("   (");
  Serial.print(reusite);
  Serial.print("/");
  Serial.print(total);
  Serial.println(")");
  delay(1000);
}
