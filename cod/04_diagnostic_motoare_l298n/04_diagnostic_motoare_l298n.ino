const int ENA = 5, IN1 = 4, IN2 = 7;   // motor stanga (OUT1/OUT2)
const int ENB = 6, IN3 = 8, IN4 = 9;   // motor dreapta (OUT3/OUT4)

void setup() {
  Serial.begin(115200);
  int pini[] = {ENA, IN1, IN2, ENB, IN3, IN4};
  for (int p : pini) pinMode(p, OUTPUT);
  pinMode(LED_BUILTIN, OUTPUT);
  Serial.println("Diagnostic motoare");
}

void loop() {
  Serial.println("AMBELE inainte, viteza maxima");
  digitalWrite(LED_BUILTIN, HIGH);         // LED-ul L de pe Nano = motoarele ar trebui sa mearga
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  digitalWrite(ENA, HIGH); digitalWrite(ENB, HIGH);
  delay(3000);

  Serial.println("STOP");
  digitalWrite(LED_BUILTIN, LOW);
  digitalWrite(ENA, LOW); digitalWrite(ENB, LOW);
  delay(2000);
}
