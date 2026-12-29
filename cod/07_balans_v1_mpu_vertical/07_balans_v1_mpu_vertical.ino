// Robot cu auto-echilibrare - Arduino Nano + MPU6050 + L298N + 2 motoare TT
// Filtru complementar + PID, fara biblioteci externe.
// Serial Monitor: 115200 baud, "No line ending" sau "Newline" (ambele merg).
//
// Comenzi (scrii in Serial Monitor si apesi Enter):
//   p25   -> Kp = 25          i1   -> Ki = 1          d0.8 -> Kd = 0.8
//   m60   -> PWM minim = 60   r    -> inverseaza sensul motoarelor
//   s     -> unghiul de acum devine punctul de echilibru (setpoint)
//   +  /  -  -> muta setpoint-ul cu 0.5 grade

#include <Wire.h>

// ===================== PINI =====================
const int ENA = 5, IN1 = 7, IN2 = 4;   // motor stang (IN1/IN2 inversate: montaj in oglinda)
const int ENB = 6, IN3 = 8, IN4 = 9;   // motor drept

// ===================== REGLAJE =====================
float Kp = 25.0;
float Ki = 0.0;
float Kd = 0.8;
int   DIR = 1;              // daca robotul fuge de cadere in loc sa o prinda: comanda "r"
int   PWM_MIN = 60;         // sub valoarea asta motoarele TT doar bazaie
const float UNGHI_MAX = 40.0;   // peste atat robotul e considerat cazut -> motoare oprite
const float ALFA = 0.98;        // filtrul complementar

// ===================== STARE =====================
int   axaVerticala;          // 0 = X, 1 = Y
int   semnVertical;          // +1 sau -1
float biasGyro = 0, setpoint = 0, unghi = 0, integrala = 0;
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

void citesteBrut(float &ax, float &ay, float &az, float &gx, float &gy) {
  Wire.beginTransmission(0x68);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(0x68, 14, true);
  ax = citeste16(); ay = citeste16(); az = citeste16();
  citeste16();                         // temperatura
  gx = citeste16(); gy = citeste16();
  citeste16();                         // gz, nu ne trebuie
}

// MPU-ul e montat vertical, cu fata spre fata robotului:
// Z = fata-spate, axa verticala = X sau Y (detectata la pornire), axul rotilor = cealalta.
void masoara(float &unghiAcc, float &rata) {
  float ax, ay, az, gx, gy;
  citesteBrut(ax, ay, az, gx, gy);
  if (axaVerticala == 1) {             // Y vertical, axul rotilor = X
    unghiAcc = atan2(az, semnVertical * ay) * 180.0 / PI;
    rata     = -semnVertical * gx / 131.0;
  } else {                             // X vertical, axul rotilor = Y
    unghiAcc = atan2(az, semnVertical * ax) * 180.0 / PI;
    rata     =  semnVertical * gy / 131.0;
  }
}

// ---------- Motoare ----------
void motor(int en, int a, int b, int viteza) {
  digitalWrite(a, viteza > 0);
  digitalWrite(b, viteza < 0);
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
  else if (c == 's') setpoint = unghi;
  else if (c == '+') setpoint += 0.5;
  else if (c == '-') setpoint -= 0.5;
  else return;                         // Enter, spatii etc.
  integrala = 0;
  Serial.print(F(">> Kp=")); Serial.print(Kp);
  Serial.print(F(" Ki="));   Serial.print(Ki);
  Serial.print(F(" Kd="));   Serial.print(Kd);
  Serial.print(F(" PWM_MIN=")); Serial.print(PWM_MIN);
  Serial.print(F(" DIR="));  Serial.print(DIR);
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

  Serial.println(F("Tine robotul DREPT, nemiscat, in punctul de echilibru..."));
  delay(2000);
  digitalWrite(LED_BUILTIN, HIGH);     // LED aprins = calibrare, nu misca robotul

  // 1) Care axa e verticala?
  float sx = 0, sy = 0, sz = 0, gx, gy, ax, ay, az;
  for (int k = 0; k < 100; k++) {
    citesteBrut(ax, ay, az, gx, gy);
    sx += ax; sy += ay; sz += az;
    delay(3);
  }
  if (abs(sz) > abs(sx) && abs(sz) > abs(sy)) {
    Serial.println(F("EROARE: MPU-ul pare culcat (Z vertical). Codul asta e pentru MPU montat vertical."));
    while (true) { digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN)); delay(150); }
  }
  if (abs(sy) > abs(sx)) { axaVerticala = 1; semnVertical = sy > 0 ? 1 : -1; }
  else                   { axaVerticala = 0; semnVertical = sx > 0 ? 1 : -1; }

  // 2) Offset giroscop + punctul de echilibru
  float sumaUnghi = 0, sumaRata = 0, uAcc, rata;
  for (int k = 0; k < 500; k++) {
    masoara(uAcc, rata);
    sumaUnghi += uAcc;
    sumaRata  += rata;
    delay(3);
  }
  setpoint = sumaUnghi / 500;
  biasGyro = sumaRata / 500;
  unghi = setpoint;
  digitalWrite(LED_BUILTIN, LOW);

  Serial.print(F("Axa verticala: ")); Serial.print(axaVerticala == 1 ? "Y" : "X");
  Serial.print(semnVertical > 0 ? "+" : "-");
  Serial.print(F("  setpoint=")); Serial.print(setpoint);
  Serial.print(F("  biasGyro=")); Serial.println(biasGyro);
  Serial.println(F("Gata. Comenzi: p i d m r s + -"));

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
  rata -= biasGyro;
  unghi = ALFA * (unghi + rata * dt) + (1 - ALFA) * uAcc;
  float eroare = unghi - setpoint;

  int pwm = 0;
  if (abs(eroare) > UNGHI_MAX) {                // a cazut: stop
    cazut = true;
    integrala = 0;
  } else if (cazut && abs(eroare) < 5) {        // l-ai ridicat inapoi: porneste
    cazut = false;
    integrala = 0;
  }

  if (!cazut) {
    integrala += eroare * dt;
    integrala = constrain(integrala, -100, 100);
    float iesire = Kp * eroare + Ki * integrala + Kd * rata;
    if (abs(iesire) > 1) {
      int marime = PWM_MIN + (int)min(abs(iesire), (float)(255 - PWM_MIN));
      pwm = (iesire > 0 ? marime : -marime) * DIR;
    }
  }
  motoare(pwm);

  if (millis() - tAfisare > 100) {
    tAfisare = millis();
    Serial.print(F("unghi:")); Serial.print(unghi, 1);
    Serial.print(F(" eroare:")); Serial.print(eroare, 1);
    Serial.print(F(" pwm:")); Serial.println(pwm);
  }
}
