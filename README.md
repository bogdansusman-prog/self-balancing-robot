# Self-Balancing Robot (Arduino Nano + MPU6050)

A two-wheeled robot that keeps itself upright, like an inverted pendulum. Record: **~20 seconds** of balance (18.4 s logged by the “black box” built into the code).

[![The robot in action](https://img.youtube.com/vi/VIDEO_ID/0.jpg)](https://www.youtube.com/watch?v=VIDEO_ID)

**Author:** Susman Bogdan, group 30234 · 🇷🇴 [Versiunea în română](README.ro.md)

> Project for the PMP course, Faculty of Computers. Based on the idea of [Arduino Two-Wheel Self-Balancing Robot](https://projecthub.arduino.cc/mircemk/arduino-two-weel-self-balancing-robot-edef61) (mircemk); the chassis and the code are my own.

## How it works

200 times per second, the Arduino reads the tilt from the MPU6050 and drives the wheels in the direction the robot is falling, so they get back under its center of mass.

- **Complementary filter:** the gyroscope gives the fast response, the accelerometer corrects the drift (`angle = 0.98·(angle + ω·dt) + 0.02·angle_acc`).
- **PID:** the P term corrects the tilt; the D term uses the gyroscope's angular rate directly.
- **Speed brake:** the robot has no wheel encoders, so it estimates its speed from the motor command. If it keeps moving one way, it leans slightly the other way and brakes, like a hoverboard.
- **Fixed balance point (5.5°):** the sensor is glued to the chassis, so the balance angle never changes. At startup the robot can even lie on its side.
- **Black box:** on every fall it saves to EEPROM how long it balanced, how often the motors were at full power, its speed and the side it fell to. The last 5 falls are printed at startup.
- **Safety:** above 25° of tilt, the motors switch off by themselves.

No external libraries: only `Wire` and `EEPROM`.

## Components

| Component | Notes |
|---|---|
| Arduino Nano (clone, CH340) | Processor: **ATmega328P (Old Bootloader)** |
| MPU6050 (GY-521) | I2C, address 0x68, glued flat on the chassis |
| L298N driver | ENA/ENB jumpers removed, 5V-EN jumper kept on |
| 2 × TT gear motor + wheels | |
| 2 × 18650 cell in series | 7.4–8.4 V, with an ON/OFF switch |
| 3D-printed chassis | bottom corners chamfered to the wheel outline |

## Wiring

| Nano | Connects to |
|---|---|
| 5V / GND | MPU6050 VCC / GND |
| A4 / A5 | MPU6050 SDA / SCL |
| D2 | MPU6050 INT (wired, unused) |
| D5 / D4 / D7 | L298N ENA / IN1 / IN2 (left motor) |
| D6 / D8 / D9 | L298N ENB / IN3 / IN4 (right motor) |
| GND | L298N GND (common ground with the batteries) |
| VIN | L298N 12V (after the switch) |

The left motor is reversed in code (`IN1 = 7, IN2 = 4`) because the motors are mounted mirrored.

## Getting started

1. Open `cod/18_balans_final_setpoint_5_5/18_balans_final_setpoint_5_5.ino` in the Arduino IDE.
2. Board: **Arduino Nano**, Processor: **ATmega328P (Old Bootloader)**, then Upload.
3. Turn the switch ON and keep the robot **still** for 3 seconds (it can lie down).
4. Lift it upright: the motors start by themselves. Let go, keeping your hands close.

## Tuning from the Serial Monitor (115200 baud)

| Command | Effect |
|---|---|
| `p65` / `i0` / `d1.5` | Kp / Ki / Kd |
| `m60` | minimum PWM |
| `v0.03` | speed brake (0 = off) |
| `+` / `-` | moves the balance point by 0.5° |
| `r` / `g` | reverses the motors / the gyroscope sign |
| `c` | prints the black box |

Final values: **Kp 65, Ki 0, Kd 1.5, PWM_MIN 60, brake 0.03, balance point 5.5°**.

## Results

| Step | Change | Longest balance |
|---|---|---|
| 1 | PID tuned, no brake | ~2–3 s |
| 2 | speed brake | ~6–7 s |
| 3 | Kp 65 + brake 0.03 | 16 s |
| 4 | fixed balance point 5.5°, found by bisection | **~20 s** |

The balance point was found by reading from the black box which side the robot fell to: at 1.5° it always fell one way, at 7.84° the other way, at 5.5° the falls were mixed, meaning the balance point was right.

**The current limit is the hardware:** in most falls, the motors were at full power for 55–87% of the last second. The code was asking for the correction, but the motors had nothing left to give.

## Repository structure

```
├── README.md          ← English
├── README.ro.md       ← Română
├── docs/
│   ├── documentation_self_balancing_robot.pdf    (English)
│   ├── documentation_self_balancing_robot.docx   (English)
│   ├── documentatie_robot_balansare.pdf          (Română)
│   └── documentatie_robot_balansare.docx         (Română)
└── cod/
    ├── 01_scanner_i2c_simplu/
    ├── ...
    └── 18_balans_final_setpoint_5_5/   ← final version
```

Full documentation (components, assembly, software, calibration, every problem met and how it was solved): [PDF](docs/documentation_self_balancing_robot.pdf) · [Word](docs/documentation_self_balancing_robot.docx).

The sketches in `cod/` are numbered in the order they were written, from component tests to the final version (folder names and code comments are in Romanian):

| Sketch | Purpose |
|---|---|
| `01`–`06` | tests: I2C scanner, tilt angle, motors, motor direction |
| `07`–`13` | early balancing versions (including the wrong ones, kept for history) |
| `14_balans_v8_frana_viteza` | speed brake |
| `15_balans_v9_cutie_neagra` | black box + the “L” LED |
| `16`–`17` | Kp / brake tuning and the first fixed balance point |
| **`18_balans_final_setpoint_5_5`** | **final version** |

## Lessons learned

- With Nano clones: CH340 driver 3.7 and the **Old Bootloader**.
- On the L298N, only the ENA/ENB jumpers come off; without the 5V-EN jumper the board doesn't power up at all.
- On a robot that vibrates, the sensor must be soldered, not just pushed in.
- Gravity tells you the sensor's orientation, not a photo: the code detects the axes by itself.
- Nothing below the wheel axle may stick out of the wheel's circle, or the chassis will brake the robot.
- Tuning decisions come from data (the black box), not from impressions.

## Possible improvements

- **TB6612FNG** driver instead of the L298N: it drops under 0.5 V instead of ~2 V, so the motors get ~25% more voltage. The code stays the same.
- Motors with encoders, so the robot can hold its position.
- A v2 chassis with mounting holes for the boards.

## References

1. mircemk, [Arduino Two-Wheel Self-Balancing Robot](https://projecthub.arduino.cc/mircemk/arduino-two-weel-self-balancing-robot-edef61), Arduino Project Hub. The starting idea.
2. InvenSense, *MPU-6000 and MPU-6050 Product Specification* (PS-MPU-6000A-00) and *Register Map and Descriptions* (RM-MPU-6000A-00).
3. STMicroelectronics, [L298 – Dual Full Bridge Driver](https://www.st.com/en/motor-drivers/l298.html), datasheet DS0218.
4. SparkFun, [How to Install CH340 Drivers](https://learn.sparkfun.com/tutorials/how-to-install-ch340-drivers/all).
5. Arduino Forum, [NANO clone with CH340: cannot set com-state](https://forum.arduino.cc/t/nano-clone-with-ch340-cannot-set-com-state/1447718).

## Where the parts came from

- [ArduShop](https://ardushop.ro): most of the components and supplies.
- [eMAG](https://www.emag.ro): some of the components.
- [Saimon Electronics](https://www.facebook.com/saimonelectronics/?locale=ro_RO), Cluj-Napoca: some of the components.
