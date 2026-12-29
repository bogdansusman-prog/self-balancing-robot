const int ENA = 5, IN1 = 4, IN2 = 7;   // motor stanga (OUT1/OUT2)
const int ENB = 6, IN3 = 8, IN4 = 9;   // motor dreapta (OUT3/OUT4)

// viteza: -255..255 (negativ = inapoi, 0 = oprit)
void motor(int en, int a, int b, int viteza) {
  digitalWrite(a, viteza > 0);
  digitalWrite(b, viteza < 0);
  analogWrite(en, abs(viteza));
}

void setup() {
  Serial.begin(115200);
  int pini[] = {ENA, IN1, IN2, ENB, IN3, IN4};
  for (int p : pini) pinMode(p, OUTPUT);
  Serial.println("Test motoare pornit");
}

void loop() {
  Serial.println("Stanga inainte");  motor(ENA, IN1, IN2, 150);  delay(1500);
  Serial.println("Stanga inapoi");   motor(ENA, IN1, IN2, -150); delay(1500);
  motor(ENA, IN1, IN2, 0);

  Serial.println("Dreapta inainte"); motor(ENB, IN3, IN4, 150);  delay(1500);
  Serial.println("Dreapta inapoi");  motor(ENB, IN3, IN4, -150); delay(1500);
  motor(ENB, IN3, IN4, 0);

  Serial.println("Pauza");           delay(2000);
}
