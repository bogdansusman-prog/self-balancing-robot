# Robot cu auto-echilibrare (Arduino Nano + MPU6050)

Un robot pe două roți care se ține singur în echilibru, ca un pendul inversat. Record: **~20 de secunde** de echilibru (18,4 s înregistrat de „cutia neagră” din cod).

[![Robotul în acțiune](https://img.youtube.com/vi/VIDEO_ID/0.jpg)](https://www.youtube.com/watch?v=VIDEO_ID)

**Autor:** Susman Bogdan, grupa 30234 · 🇬🇧 [English version](README.md)

> Proiect pentru disciplina PMP, Facultatea de Calculatoare. Pornește de la ideea [Arduino Two-Wheel Self-Balancing Robot](https://projecthub.arduino.cc/mircemk/arduino-two-weel-self-balancing-robot-edef61) (mircemk); șasiul și codul sunt proprii.

## Cum funcționează

De 200 de ori pe secundă, Arduino citește înclinarea de la MPU6050 și împinge roțile în direcția în care robotul cade, ca să ajungă din nou sub centrul de greutate.

- **Filtru complementar:** giroscopul dă reacția rapidă, accelerometrul corectează deriva (`unghi = 0.98·(unghi + ω·dt) + 0.02·unghi_acc`).
- **PID:** termenul P corectează înclinarea, iar termenul D folosește direct viteza unghiulară de la giroscop.
- **Frână de viteză:** robotul nu are senzori pe roți, deci își estimează viteza din comanda motoarelor. Dacă merge prea mult într-o parte, se apleacă puțin invers și frânează, ca pe un hoverboard.
- **Punct de echilibru fix (5,5°):** senzorul e lipit pe șasiu, deci echilibrul e mereu același. La pornire, robotul poate sta și culcat.
- **Cutie neagră:** la fiecare cădere salvează în EEPROM cât a stat, cât de des erau motoarele la maximum, viteza și partea în care a căzut. Ultimele 5 căderi se afișează la pornire.
- **Siguranță:** peste 25° de înclinare, motoarele se opresc singure.

Fără biblioteci externe: doar `Wire` și `EEPROM`.

## Componente

| Componentă | Observații |
|---|---|
| Arduino Nano (clonă, CH340) | Processor: **ATmega328P (Old Bootloader)** |
| MPU6050 (GY-521) | I2C, adresa 0x68, lipit culcat pe șasiu |
| Driver L298N | jumperii ENA/ENB scoși, jumperul 5V-EN pus |
| 2 × motor TT cu reductor + roți | |
| 2 × acumulator 18650 în serie | 7,4–8,4 V, cu întrerupător ON/OFF |
| Șasiu printat 3D | colțurile de jos teșite după conturul roții |

## Conexiuni

| Nano | Destinație |
|---|---|
| 5V / GND | MPU6050 VCC / GND |
| A4 / A5 | MPU6050 SDA / SCL |
| D2 | MPU6050 INT (legat, nefolosit) |
| D5 / D4 / D7 | L298N ENA / IN1 / IN2 (motor stâng) |
| D6 / D8 / D9 | L298N ENB / IN3 / IN4 (motor drept) |
| GND | L298N GND (masă comună cu bateriile) |
| VIN | L298N 12V (după întrerupător) |

Motorul stâng e inversat din cod (`IN1 = 7, IN2 = 4`), pentru că motoarele sunt montate în oglindă.

## Pornire

1. Deschide `cod/18_balans_final_setpoint_5_5/18_balans_final_setpoint_5_5.ino` în Arduino IDE.
2. Board: **Arduino Nano**, Processor: **ATmega328P (Old Bootloader)**, apoi Upload.
3. Pune întrerupătorul pe ON și lasă robotul **nemișcat** 3 secunde (poate sta culcat).
4. Ridică-l drept: motoarele pornesc singure. Îi dai drumul cu mâinile aproape.

## Reglaj din Serial Monitor (115200 baud)

| Comandă | Efect |
|---|---|
| `p65` / `i0` / `d1.5` | Kp / Ki / Kd |
| `m60` | prag minim PWM |
| `v0.03` | frâna de viteză (0 = oprită) |
| `+` / `-` | mută punctul de echilibru cu 0,5° |
| `r` / `g` | inversează sensul motoarelor / semnul giroscopului |
| `c` | afișează cutia neagră |

Valorile finale: **Kp 65, Ki 0, Kd 1,5, PWM_MIN 60, frână 0,03, echilibru 5,5°**.

## Rezultate

| Pas | Schimbarea | Echilibru maxim |
|---|---|---|
| 1 | PID reglat, fără frână | ~2–3 s |
| 2 | frâna de viteză | ~6–7 s |
| 3 | Kp 65 + frână 0,03 | 16 s |
| 4 | echilibru fix 5,5°, găsit prin înjumătățire | **~20 s** |

Punctul de echilibru a fost găsit citind din cutia neagră în ce parte cade robotul: 1,5° → cădea mereu pe o parte, 7,84° → pe cealaltă, 5,5° → căderi amestecate, adică echilibrul nimerit.

**Limita actuală e hardware-ul:** în majoritatea căderilor, motoarele erau la putere maximă în 55–87% din ultima secundă. Codul cerea corecția, dar motoarele nu mai aveau de unde să o dea.

## Structura repository-ului

```
├── README.md          ← English
├── README.ro.md       ← Română
├── docs/
│   ├── documentatie_robot_balansare.pdf          (Română)
│   ├── documentatie_robot_balansare.docx         (Română)
│   ├── documentation_self_balancing_robot.pdf    (English)
│   └── documentation_self_balancing_robot.docx   (English)
└── cod/
    ├── 01_scanner_i2c_simplu/
    ├── ...
    └── 18_balans_final_setpoint_5_5/   ← versiunea finală
```

Documentația completă (componente, montaj, software, calibrare, toate problemele întâlnite și soluțiile lor): [PDF](docs/documentatie_robot_balansare.pdf) · [Word](docs/documentatie_robot_balansare.docx).

Sketch-urile din `cod/` sunt numerotate în ordinea în care au fost scrise, de la testele de componente la versiunea finală:

| Sketch | Rol |
|---|---|
| `01`–`06` | teste: scanner I2C, unghi, motoare, sensul motoarelor |
| `07`–`13` | primele versiuni de balans (inclusiv cele greșite, păstrate pentru istoric) |
| `14_balans_v8_frana_viteza` | frâna de viteză |
| `15_balans_v9_cutie_neagra` | cutia neagră + LED-ul „L” |
| `16`–`17` | reglajul Kp / frână și primul echilibru fix |
| **`18_balans_final_setpoint_5_5`** | **versiunea finală** |

## Lecții învățate

- La clonele de Nano: driver CH340 3.7 și **Old Bootloader**.
- Pe L298N se scot doar jumperii ENA/ENB; fără jumperul 5V-EN, placa nu pornește deloc.
- Pe un robot care vibrează, senzorul trebuie lipit, nu doar înfipt.
- Orientarea senzorului o spune gravitația, nu o poză: codul detectează singur axele.
- Tot ce e sub axul roților trebuie să rămână în interiorul cercului roții, altfel șasiul frânează robotul.
- Deciziile de reglaj se iau din date (cutia neagră), nu din impresii.

## Îmbunătățiri posibile

- Driver **TB6612FNG** în locul lui L298N: pierde sub 0,5 V în loc de ~2 V, deci motoarele primesc ~25% mai multă tensiune. Codul rămâne același.
- Motoare cu encodere, ca robotul să poată sta pe loc.
- Un șasiu v2, cu găuri de montaj pentru plăci.

## Bibliografie

1. mircemk, [Arduino Two-Wheel Self-Balancing Robot](https://projecthub.arduino.cc/mircemk/arduino-two-weel-self-balancing-robot-edef61), Arduino Project Hub. Ideea de pornire.
2. InvenSense, *MPU-6000 and MPU-6050 Product Specification* (PS-MPU-6000A-00) și *Register Map and Descriptions* (RM-MPU-6000A-00).
3. STMicroelectronics, [L298 – Dual Full Bridge Driver](https://www.st.com/en/motor-drivers/l298.html), datasheet DS0218.
4. SparkFun, [How to Install CH340 Drivers](https://learn.sparkfun.com/tutorials/how-to-install-ch340-drivers/all).
5. Arduino Forum, [NANO clone with CH340: cannot set com-state](https://forum.arduino.cc/t/nano-clone-with-ch340-cannot-set-com-state/1447718).

## Magazine

- [ArduShop](https://ardushop.ro): cea mai mare parte a componentelor și consumabilelor.
- [eMAG](https://www.emag.ro): o parte din componente.
- [Saimon Electronics](https://www.facebook.com/saimonelectronics/?locale=ro_RO), Cluj-Napoca: o parte din componente.
