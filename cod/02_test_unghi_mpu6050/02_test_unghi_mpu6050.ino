#include <Wire.h>
const int MPU = 0x68;
float unghi = 0;
unsigned long tPrec;

void trezeste() {                    // scoate senzorul din sleep
  Wire.beginTransmission(MPU);
  Wire.write(0x6B); Wire.write(0);
  Wire.endTransmission();
}

int16_t citeste16() { return Wire.read() << 8 | Wire.read(); }

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setWireTimeout(3000, true);
  trezeste();
  tPrec = micros();
}

void loop() {
  trezeste();                        // il retrezeste daca s-a pierdut contactul
  Wire.beginTransmission(MPU);
  Wire.write(0x3B);                  // primul registru cu date
  Wire.endTransmission(false);
  Wire.requestFrom(MPU, 14);
  if (Wire.available() < 14) { Serial.println("contact pierdut"); delay(200); return; }

  int16_t ax = citeste16(), ay = citeste16(), az = citeste16();
  citeste16();                       // temperatura, nu o folosim
  int16_t gx = citeste16(), gy = citeste16(), gz = citeste16();

  float dt = (micros() - tPrec) / 1e6; tPrec = micros();
  float unghiAcc = atan2(ay, az) * 180 / PI;            // unghi din accelerometru
  unghi = 0.98 * (unghi + gx / 131.0 * dt) + 0.02 * unghiAcc;  // filtru complementar

  Serial.print("acc:"); Serial.print(unghiAcc);
  Serial.print(" filtru:"); Serial.println(unghi);
  delay(20);
}
