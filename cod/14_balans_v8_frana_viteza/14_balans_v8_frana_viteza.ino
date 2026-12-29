// Robot cu auto-echilibrare - Arduino Nano + MPU6050 + L298N + 2 motoare TT
// Filtru complementar + PID, fara biblioteci externe.
// Merge cu MPU-ul montat in ORICE pozitie (culcat sau vertical): axele se detecteaza la pornire.
// Serial Monitor: 115200 baud.
//
// La pornire (urmareste mesajele din Serial Monitor si LED-ul "L" de pe Nano):
//   1) LED aprins      -> tine robotul DREPT si NEMISCAT
//   2) LED clipeste    -> inclina robotul in FATA si in SPATE de cateva ori (doar daca AXA_ROTI = -1)
//   3) LED aprins iar  -> tine-l DREPT, NEMISCAT, in punctul de echilibru
//
// Comenzi (scrii in Serial Monitor si apesi Enter):
//   p25   -> Kp = 25          i1   -> Ki = 1          d0.8 -> Kd = 0.8
//   m60   -> PWM minim = 60   r    -> inverseaza sensul motoarelor
//   g     -> inverseaza semnul giroscopului (daca unghiul o ia intai in directia gresita)
//   s     -> unghiul de acum devine punctul de echilibru (setpoint)
//   +  /  -  -> muta setpoint-ul cu 0.5 grade
//   v0.02 -> frana de viteza (cat se apleaca invers ca sa nu fuga); v0 = oprita

#include <Wire.h>

// ===================== PINI =====================
const int ENA = 5, IN1 = 7, IN2 = 4;   // motor stang (IN1/IN2 inversate: montaj in oglinda)
const int ENB = 6, IN3 = 8, IN4 = 9;   // motor drept

// ===================== REGLAJE =====================
float Kp = 75.0;               // reglat pe robot, 29.12.2026
float Ki = 0.0;
float Kd = 1.5;
int   DIR = 1;              // daca robotul fuge de cadere in loc sa o prinda: comanda "r"
int   PWM_MIN = 60;         // sub valoarea asta motoarele TT doar bazaie
const float UNGHI_MAX = 25.0;   // peste atat robotul e considerat cazut -> motoare oprite
const float ALFA = 0.98;        // filtrul complementar

// Frana de viteza: robotul nu are senzori pe roti, asa ca viteza se estimeaza din comanda motoarelor.
// Daca o ia constant intr-o parte, se apleaca singur putin in sens invers ca sa franeze.
float KV = 0.02;                // grade de inclinare pe unitate de viteza; 0 = oprit
const float KV_MAX = 6.0;       // inclinarea maxima adaugata (grade)
const float TAU_VITEZA = 0.5;   // cat de "lunga" e memoria vitezei (secunde)
float viteza = 0;               // viteza estimata (-255..255)

// Axa giroscopului paralela cu axul rotilor: -1 = detectare automata la fiecare pornire.
// Dupa primul test, scrie aici ce afiseaza ("Axul rotilor = X/Y/Z" -> 0/1/2)
// si nu mai trebuie sa inclini robotul la pornire.
int AXA_ROTI = 1;

// ===================== STARE =====================
const char NUME[3] = {'X', 'Y', 'Z'};
int   axaV, axaA, axaF;      // verticala, axul rotilor, fata-spate
int   semnV;                 // +1 sau -1
int   semnRata;              // semnul giroscopului fata de unghi
float a[3], g[3];            // accelerometru (brut), giroscop (grade/s, fara offset)
float biasG[3] = {0, 0, 0};
float setpoint = 0, unghi = 0, integrala = 0;
bool  cazut = true;
unsigned long tAnterior, tAfisare;

// ---------- MPU6050 ----------
void scrieReg(byte reg, byte val) {
  Wire.beginTransmission(0x68);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

int16_t citeste16() {
  int16_t h = Wire.read();
  int16_t l = Wire.read();
  return (h << 8) | l;
}

void citeste() {
  Wire.beginTransmission(0x68);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(0x68, 14, true);
  for (int i = 0; i < 3; i++) a[i] = citeste16();
  citeste16();                                         // temperatura
  for (int i = 0; i < 3; i++) g[i] = citeste16() / 131.0 - biasG[i];
}

void masoara(float &unghiAcc, float &rata) {
  citeste();
  unghiAcc = atan2(a[axaF], semnV * a[axaV]) * 180.0 / PI;
  rata     = semnRata * g[axaA];
}

// ---------- Motoare ----------
void motor(int en, int x, int y, int viteza) {
  digitalWrite(x, viteza > 0);
  digitalWrite(y, viteza < 0);
  analogWrite(en, abs(viteza));
}

void motoare(int viteza) {
  motor(ENA, IN1, IN2, viteza);
  motor(ENB, IN3, IN4, viteza);
}

// ---------- Comenzi din Serial Monitor ----------
void comenziSerial() {
  if (!Serial.available()) return;
  char c = Serial.read();
  if      (c == 'p') Kp = Serial.parseFloat();
  else if (c == 'i') Ki = Serial.parseFloat();
  else if (c == 'd') Kd = Serial.parseFloat();
  else if (c == 'm') PWM_MIN = Serial.parseInt();
  else if (c == 'r') DIR = -DIR;
  else if (c == 'g') semnRata = -semnRata;   // inverseaza semnul giroscopului
  else if (c == 's') setpoint = unghi;
  else if (c == '+') setpoint += 0.5;
  else if (c == '-') setpoint -= 0.5;
  else if (c == 'v') KV = Serial.parseFloat();
  else return;                         // Enter, spatii etc.
  integrala = 0;
  Serial.print(F(">> Kp=")); Serial.print(Kp);
  Serial.print(F(" Ki="));   Serial.print(Ki);
  Serial.print(F(" Kd="));   Serial.print(Kd);
  Serial.print(F(" PWM_MIN=")); Serial.print(PWM_MIN);
  Serial.print(F(" DIR="));  Serial.print(DIR);
  Serial.print(F(" gyro="));  Serial.print(semnRata);
  Serial.print(F(" KV="));  Serial.print(KV, 3);
  Serial.print(F(" setpoint=")); Serial.println(setpoint);
}

// ===================== SETUP =====================
void setup() {
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(LED_BUILTIN, OUTPUT);
  motoare(0);

  Serial.begin(115200);
  Serial.setTimeout(20);
  Wire.begin();
  Wire.setClock(400000);
  Wire.setWireTimeout(3000, true);

  scrieReg(0x6B, 0);      // trezeste MPU-ul
  scrieReg(0x1A, 3);      // filtru intern ~44 Hz (mai putin zgomot de la vibratii)

  // ---- Pasul 1: robot drept, nemiscat -> axa verticala + offset giroscop ----
  Serial.println(F("1) Tine robotul DREPT si NEMISCAT..."));
  delay(2000);
  digitalWrite(LED_BUILTIN, HIGH);
  float sa[3] = {0, 0, 0}, sg[3] = {0, 0, 0};
  for (int k = 0; k < 300; k++) {
    citeste();
    for (int i = 0; i < 3; i++) { sa[i] += a[i]; sg[i] += g[i]; }
    delay(3);
  }
  for (int i = 0; i < 3; i++) biasG[i] = sg[i] / 300;
  axaV = 0;
  for (int i = 1; i < 3; i++) if (abs(sa[i]) > abs(sa[axaV])) axaV = i;
  semnV = sa[axaV] > 0 ? 1 : -1;
  digitalWrite(LED_BUILTIN, LOW);

  // ---- Pasul 2: axul rotilor (axa in jurul careia se inclina robotul) ----
  if (AXA_ROTI >= 0 && AXA_ROTI <= 2 && AXA_ROTI != axaV) {
    axaA = AXA_ROTI;
  } else {
    Serial.println(F("2) INCLINA robotul in FATA si in SPATE de cateva ori (5 secunde)..."));
    float energie[3] = {0, 0, 0};
    unsigned long start = millis();
    while (millis() - start < 5000) {
      citeste();
      for (int i = 0; i < 3; i++) energie[i] += abs(g[i]);
      digitalWrite(LED_BUILTIN, (millis() / 200) % 2);   // clipeste
      delay(5);
    }
    digitalWrite(LED_BUILTIN, LOW);
    axaA = -1;
    for (int i = 0; i < 3; i++)
      if (i != axaV && (axaA < 0 || energie[i] > energie[axaA])) axaA = i;
  }
  axaF = 3 - axaV - axaA;

  // semnul giroscopului: din geometrie (regula mainii drepte)
  int eps = ((axaA - axaV) * (axaV - axaF) * (axaF - axaA)) / 2;   // +1 sau -1
  semnRata = -semnV * eps;

  // ---- Pasul 3: punctul de echilibru ----
  Serial.println(F("3) Tine-l DREPT, NEMISCAT, in punctul de echilibru..."));
  delay(2000);
  digitalWrite(LED_BUILTIN, HIGH);
  float suma = 0, uAcc, rata;
  for (int k = 0; k < 300; k++) {
    masoara(uAcc, rata);
    suma += uAcc;
    delay(3);
  }
  setpoint = suma / 300;
  unghi = setpoint;
  digitalWrite(LED_BUILTIN, LOW);

  Serial.print(F("Verticala = ")); Serial.print(NUME[axaV]); Serial.print(semnV > 0 ? "+" : "-");
  Serial.print(F("   Axul rotilor = ")); Serial.print(NUME[axaA]);
  Serial.print(F(" (AXA_ROTI = ")); Serial.print(axaA); Serial.print(F(")"));
  Serial.print(F("   setpoint=")); Serial.println(setpoint);
  Serial.println(F("Gata. Comenzi: p i d m r g s + -"));

  tAnterior = micros();
}

// ===================== LOOP (200 Hz) =====================
void loop() {
  comenziSerial();

  unsigned long acum = micros();
  if (acum - tAnterior < 5000) return;
  float dt = (acum - tAnterior) / 1000000.0;
  tAnterior = acum;

  float uAcc, rata;
  masoara(uAcc, rata);
  unghi = ALFA * (unghi + rata * dt) + (1 - ALFA) * uAcc;
  float eroare = unghi - setpoint;

  int pwm = 0;
  float corectie = 0;
  if (abs(eroare) > UNGHI_MAX) {                // a cazut: stop
    cazut = true;
    integrala = 0;
    viteza = 0;
  } else if (cazut && abs(eroare) < 5) {        // l-ai ridicat inapoi: porneste
    cazut = false;
    integrala = 0;
    viteza = 0;
  }

  if (!cazut) {
    // frana de viteza: daca a mers mult intr-o parte, tinta se muta invers,
    // robotul se apleaca putin in sens opus si incetineste
    corectie = constrain(KV * viteza, -KV_MAX, KV_MAX);
    float e = eroare + corectie;

    integrala += e * dt;
    integrala = constrain(integrala, -100, 100);
    float iesire = Kp * e + Ki * integrala + Kd * rata;
    iesire = constrain(iesire, -255, 255);
    viteza += (iesire - viteza) * dt / TAU_VITEZA;   // viteza estimata din comanda motoarelor
    if (abs(iesire) > 1) {
      int marime = PWM_MIN + (int)min(abs(iesire), (float)(255 - PWM_MIN));
      pwm = (iesire > 0 ? marime : -marime) * DIR;
    }
  }
  motoare(pwm);

  if (millis() - tAfisare > 100) {
    tAfisare = millis();
    Serial.print(F("unghi:")); Serial.print(unghi, 1);
    Serial.print(F(" acc:")); Serial.print(uAcc, 1);
    Serial.print(F(" eroare:")); Serial.print(eroare, 1);
    Serial.print(F(" pwm:")); Serial.print(pwm);
    Serial.print(F(" viteza:")); Serial.print(viteza, 0);
    Serial.print(F(" frana:")); Serial.println(corectie, 1);
  }
}
