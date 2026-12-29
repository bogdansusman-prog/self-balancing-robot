const int ENA = 5, IN1 = 7, IN2 = 4;   // motor stanga (OUT1/OUT2)
const int ENB = 6, IN3 = 8, IN4 = 9;   // motor dreapta (OUT3/OUT4)

// viteza: -255..255 (negativ = inapoi, 0 = oprit)
void motor(int en, int a, int b, int viteza) {
  digitalWrite(a, viteza > 0);
  digitalWrite(b, viteza < 0);
  analogWrite(en, abs(viteza));
}

void stop() {
  motor(ENA, IN1, IN2, 0);
  motor(ENB, IN3, IN4, 0);
}

void setup() {
  Serial.begin(115200);
  int pini[] = {ENA, IN1, IN2, ENB, IN3, IN4};
  for (int p : pini) pinMode(p, OUTPUT);
  Serial.println("Test motoare pornit");
}

void loop() {
  Serial.println("Stanga inainte");  motor(ENA, IN1, IN2, 200);  delay(1500);
  Serial.println("Stanga inapoi");   motor(ENA, IN1, IN2, -200); delay(1500);
  stop(); delay(500);

  Serial.println("Dreapta inainte"); motor(ENB, IN3, IN4, 200);  delay(1500);
  Serial.println("Dreapta inapoi");  motor(ENB, IN3, IN4, -200); delay(1500);
  stop(); delay(500);

  Serial.println("AMBELE inainte");
  motor(ENA, IN1, IN2, 200); motor(ENB, IN3, IN4, 200); delay(2000);
  stop();

  Serial.println("Pauza");           delay(2500);
}
