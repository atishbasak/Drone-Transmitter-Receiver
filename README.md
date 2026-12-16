<div align="center">

<img src="assets/drone-full.jpg" alt="ESP32 LoRa Quadcopter - Full Implementation" width="92%"/>

# 🚁 ESP32 LoRa Quadcopter

### A fully home-built drone: custom LoRa transmitter, LoRa→PPM receiver and an ESP32 flight controller with IMU, barometer, compass and GPS.

![ESP32](https://img.shields.io/badge/MCU-ESP32-E7352C?style=for-the-badge&logo=espressif&logoColor=white)
![Arduino](https://img.shields.io/badge/Framework-Arduino-00979D?style=for-the-badge&logo=arduino&logoColor=white)
![C++](https://img.shields.io/badge/Language-C++-00599C?style=for-the-badge&logo=cplusplus&logoColor=white)
![LoRa](https://img.shields.io/badge/Radio-LoRa%20433%20MHz-0A66C2?style=for-the-badge&logo=wifi&logoColor=white)
![PlatformIO](https://img.shields.io/badge/Build-PlatformIO%20%7C%20Arduino%20IDE-F5822A?style=for-the-badge&logo=platformio&logoColor=white)
![Status](https://img.shields.io/badge/Status-Bench%20tested-success?style=for-the-badge)

[Overview](#-overview) •
[Architecture](#-system-architecture) •
[Hardware](#-hardware--tech-stack) •
[Pinouts](#-pin-mapping) •
[Firmware](#-firmware-deep-dive) •
[Setup](#-getting-started) •
[Roadmap](#-known-limitations--roadmap)

</div>

---

> [!CAUTION]
> **Safety first.** This is an experimental flight controller. **Always remove the propellers** when testing on the bench, power-up, calibrating, or changing code. Fly only in a large open area, away from people, with a charged LiPo and a tested failsafe.

---

## 📖 Overview

This project is a **complete DIY quadcopter ecosystem** built from scratch on low-cost **ESP32** boards. Instead of using an off-the-shelf RC link and flight controller, every layer is custom:

| Layer | What it does |
|---|---|
| 🎮 **Transmitter** | Reads two joysticks + two switches, shows channel values on a TFT, and sends them over **LoRa 433 MHz** |
| 📡 **Receiver** | Receives LoRa packets on the drone, applies a **failsafe**, and regenerates a standard **6-channel PPM** stream |
| 🧠 **Flight Controller** | Decodes PPM, reads IMU / baro / compass / GPS, runs a stabilisation loop and drives **4 ESCs** |

### ✨ Highlights

- 📶 **Long-range LoRa link** (433 MHz, SF7, 250 kHz BW, CR 4/5) with a compact **12-byte** packet
- 🔁 **Hardware-timer PPM generator**: jitter-free, standard 22.5 ms frame, 6 channels
- 🛡️ **Dual-layer failsafe**: receiver forces safe values after 500 ms of silence, and the flight controller independently cuts motors on PPM loss
- 🔐 **Arm switch** on CH5: motors stay at minimum until armed *and* signal is valid
- 🧭 **Full sensor suite**: MPU6050 (IMU), BMP280 (altitude), HMC5883L (heading), NEO-6M (GPS)
- 🖥️ **Three live displays**: TFT on the transmitter, OLED on the receiver, OLED on the flight controller
- 📻 **Telemetry stream** over UART (`R, P, Y, GX, GY, ALT`)
- 🔋 Wi-Fi and Bluetooth **fully disabled** on all three boards to cut noise and power

---

## 📸 Gallery

<div align="center">

### Full implementation (airborne-ready build)
<img src="assets/drone-full.jpg" alt="Full drone build" width="88%"/>

<br/><br/>

| 🎮 Custom Transmitter | 🧠 Flight Controller & Receiver stack |
|:---:|:---:|
| <img src="assets/transmitter.jpg" alt="Transmitter" width="100%"/> | <img src="assets/flight-controller-closeup.jpg" alt="Flight controller close-up" width="100%"/> |
| Dual joysticks, LoRa module, ST7735 TFT, Li-ion + boost power board | Flight-controller ESP32 (left) and LoRa receiver ESP32 (right) with OLEDs, MPU6050, GPS |

| 📐 Angle view with ground station | 🔝 Top view during bench test |
|:---:|:---:|
| <img src="assets/drone-angle-view.jpg" alt="Angle view" width="100%"/> | <img src="assets/drone-top-view.jpg" alt="Top view" width="100%"/> |

</div>

---

## 🏗️ System Architecture

### 1️⃣ End-to-end signal chain

```mermaid
flowchart LR
    subgraph TX["🎮 TRANSMITTER (ESP32)"]
        J1["Joystick L<br/>CH1/CH2"] --> ADC
        J2["Joystick R<br/>CH3/CH4"] --> ADC
        SW["Switches<br/>CH5 / CH6"] --> GPIO
        ADC["12-bit ADC<br/>map → 1000-2000 µs"] --> PKT
        GPIO["Digital read<br/>1000 / 2000"] --> PKT
        PKT["RCData packet<br/>6 × uint16 = 12 B"] --> LTX["LoRa SX127x<br/>433 MHz"]
        PKT --> TFT["ST7735 TFT<br/>channel monitor"]
    end

    LTX -. "📡 LoRa SF7 / 250 kHz / CR4-5" .-> LRX

    subgraph RX["📡 RECEIVER (ESP32)"]
        LRX["LoRa SX127x<br/>433 MHz"] --> PARSE["Parse + validate<br/>size == 12 B"]
        PARSE --> FS{"Packet within<br/>500 ms?"}
        FS -- Yes --> BUF["ppmOut buffer<br/>constrain 1000-2000"]
        FS -- No --> SAFE["FAILSAFE<br/>Thr 1000 · Disarm"]
        SAFE --> BUF
        BUF --> TMR["HW timer ISR<br/>PPM generator"]
        PARSE --> OLEDR["SSD1306 OLED"]
    end

    TMR == "PPM 6-ch / 22.5 ms" ==> PPMIN

    subgraph FC["🧠 FLIGHT CONTROLLER (ESP32)"]
        PPMIN["PPM decoder<br/>GPIO34 ISR"] --> CTRL
        IMU["MPU6050<br/>angle + gyro"] --> CTRL
        BARO["BMP280<br/>altitude"] --> TEL
        MAG["HMC5883L<br/>heading"] --> TEL
        GPSM["NEO-6M GPS"] --> TEL
        CTRL["Stabiliser<br/>P-controller + motor mixer"] --> ESC
        ESC["4 × ESC PWM<br/>1000-2000 µs"]
        TEL["Telemetry UART<br/>+ OLED"]
    end

    ESC --> M1(("M1"))
    ESC --> M2(("M2"))
    ESC --> M3(("M3"))
    ESC --> M4(("M4"))
```

### 2️⃣ Flight-controller control loop

```mermaid
flowchart TD
    A([loop start]) --> B["Atomic copy of ppmISR → ppm[]"]
    B --> C["Feed GPS parser"]
    C --> D["Read MPU6050 · HMC5883L · BMP280"]
    D --> E{"armed (CH5 &gt; 1500)<br/>AND signal &lt; 500 ms old?"}
    E -- No --> F["PID outputs = 0<br/>ESCs = 1000 µs"]
    E -- Yes --> G["rollPID = Kp · angleX<br/>pitchPID = Kp · angleY<br/>yawPID = Kp · gyroZ"]
    G --> H["Motor mixing<br/>throttle ± roll ± pitch ± yaw"]
    H --> I["constrain 1000-2000 µs"]
    F --> J["writeMicroseconds → ESCs"]
    I --> J
    J --> K["Send telemetry · refresh OLED every 120 ms"]
    K --> A
```

### 3️⃣ Failsafe state machine

```mermaid
stateDiagram-v2
    [*] --> Disarmed
    Disarmed --> Armed: CH5 > 1500 and link OK
    Armed --> Disarmed: CH5 ≤ 1500
    Armed --> SignalLost: no LoRa packet > 500 ms (RX)
    Armed --> SignalLost: no PPM frame > 500 ms (FC)
    SignalLost --> Disarmed: motors → 1000 µs
    Disarmed --> Disarmed: ESCs held at minimum
```

### 4️⃣ Motor layout & mixing


> Motor numbering and rotation direction depend on how your ESC outputs are wired. Verify direction on the bench (props **off**) and swap any two motor wires to reverse a motor.

| Motor | ESC pin | Mixing equation |
|:---:|:---:|---|
| **M1** | GPIO 25 | `T + roll − pitch + yaw` |
| **M2** | GPIO 26 | `T − roll − pitch − yaw` |
| **M3** | GPIO 27 | `T − roll + pitch + yaw` |
| **M4** | GPIO 32 | `T + roll + pitch − yaw` |

`T` = throttle (µs from PPM CH3). Output is clamped to **1000 – 2000 µs**.

---

## 🧰 Hardware & Tech Stack

### 🛠️ Software stack

<div align="center">

![C++](https://img.shields.io/badge/C++-00599C?style=for-the-badge&logo=cplusplus&logoColor=white)
![Arduino](https://img.shields.io/badge/Arduino%20Core%20for%20ESP32-00979D?style=for-the-badge&logo=arduino&logoColor=white)
![Espressif](https://img.shields.io/badge/ESP--IDF%20Drivers-E7352C?style=for-the-badge&logo=espressif&logoColor=white)
![PlatformIO](https://img.shields.io/badge/PlatformIO-F5822A?style=for-the-badge&logo=platformio&logoColor=white)
![Git](https://img.shields.io/badge/Git-F05032?style=for-the-badge&logo=git&logoColor=white)
![GitHub](https://img.shields.io/badge/GitHub-181717?style=for-the-badge&logo=github&logoColor=white)

</div>

### 🔌 Hardware stack

<div align="center">

![ESP32](https://img.shields.io/badge/ESP32%20DevKit-E7352C?style=for-the-badge&logo=espressif&logoColor=white)
![LoRa](https://img.shields.io/badge/LoRa%20SX127x%20433MHz-0A66C2?style=for-the-badge)
![MPU6050](https://img.shields.io/badge/MPU6050%20IMU-2E7D32?style=for-the-badge)
![BMP280](https://img.shields.io/badge/BMP280%20Barometer-6A1B9A?style=for-the-badge)
![HMC5883L](https://img.shields.io/badge/HMC5883L%20Compass-AD1457?style=for-the-badge)
![GPS](https://img.shields.io/badge/u--blox%20NEO--6M%20GPS-1565C0?style=for-the-badge)
![OLED](https://img.shields.io/badge/SSD1306%20OLED-000000?style=for-the-badge)
![TFT](https://img.shields.io/badge/ST7735%20TFT-37474F?style=for-the-badge)
![LiPo](https://img.shields.io/badge/3S%20LiPo-F9A825?style=for-the-badge)

</div>

### 📋 Bill of materials

| Subsystem | Component | Qty | Notes |
|---|---|:---:|---|
| **Airframe** | F450-style quadcopter frame (red/white arms) | 1 | Integrated power-distribution plate |
| **Propulsion** | A2212 / 6T 2200 KV brushless motors | 4 | Visible on arm ends |
| | Brushless ESCs | 4 | 1000–2000 µs PWM input |
| | 2-blade propellers | 4 | **2 CW + 2 CCW** |
| **Power (drone)** | LiPo battery with XT60 / T-plug | 1 | Main flight pack |
| | Kill/arm toggle switches | 2 | On frame arms |
| **Flight controller** | ESP32 DevKit (USB-C) | 1 | Runs stabilisation + sensor fusion |
| | MPU6050 (GY-521) | 1 | 3-axis accel + 3-axis gyro |
| | BMP280 (I²C 0x76) | 1 | Barometric altitude |
| | HMC5883L (GY-273/HW-127) | 1 | Magnetometer heading |
| | GY-GPS6MV2 (u-blox NEO-6M) | 1 | UART @ 9600 baud |
| | SSD1306 128×64 OLED | 1 | Live flight data |
| | Active buzzer + status LED | 1 | Arm indicator |
| **Receiver** | ESP32 DevKit (USB-C) | 1 | LoRa → PPM bridge |
| | LoRa SX127x 433 MHz module + antenna (SMA/IPEX) | 1 | |
| | SSD1306 128×64 OLED | 1 | Link status + channel values |
| **Transmitter** | ESP32 DevKit (Micro-USB) | 1 | |
| | HW-504 analog joysticks | 2 | CH1–CH4 |
| | Toggle/slide switches | 2 | CH5 (arm), CH6 (aux) |
| | LoRa SX127x 433 MHz module + antenna | 1 | |
| | ST7735 1.8" TFT | 1 | Channel monitor |
| | Li-ion 18650 cells + charger module + boost/buck regulator | – | Portable supply |

---

## 📍 Pin Mapping

### 🎮 Transmitter

| Function | GPIO | Function | GPIO |
|---|:---:|---|:---:|
| Joystick CH1 (ADC) | 33 | LoRa CS | 5 |
| Joystick CH2 (ADC) | 32 | LoRa RST | 14 |
| Joystick CH3 (ADC) | 35 | LoRa DIO0 | 27 |
| Joystick CH4 (ADC) | 34 | SPI SCK / MISO / MOSI | 18 / 19 / 23 |
| Switch CH5 | 25 (pull-up) | TFT CS | 15 |
| Switch CH6 | 26 (pull-up) | TFT DC / RST | 2 / 4 |

### 📡 Receiver (on the drone)

| Function | GPIO |
|---|:---:|
| LoRa CS / RST / DIO0 | 5 / 14 / 27 |
| SPI SCK / MISO / MOSI | 18 / 19 / 23 |
| OLED SDA / SCL (I²C 0x3C) | 21 / 22 |
| **PPM output → FC** | **13** |

### 🧠 Flight controller

| Function | GPIO | Function | GPIO |
|---|:---:|---|:---:|
| **PPM input** (from receiver) | 34 | I²C SDA / SCL (400 kHz) | 21 / 22 |
| ESC 1 / 2 | 25 / 26 | GPS RX / TX (UART2) | 4 / 15 |
| ESC 3 / 4 | 27 / 32 | Status LED | 2 |
| Buzzer | 13 | Telemetry UART | `Serial2` |

**I²C device addresses:** OLED `0x3C` · BMP280 `0x76` · MPU6050 `0x68` · HMC5883L `0x1E`

### 🔗 Inter-board wiring

```
RECEIVER ESP32  GPIO13 (PPM out) ────────────►  FC ESP32  GPIO34 (PPM in)
RECEIVER ESP32  GND ─────────────────────────────  FC ESP32  GND   (common ground!)
```

---

## 🧩 Firmware Deep Dive

### 📁 Repository structure

```
.
├── Transmitter/
│   └── Transmitter.cpp        # Joysticks → LoRa packets + TFT
├── Receiver/
│   └── Receiver.cpp           # LoRa → PPM generator + failsafe
├── Flight-Controller/
│   └── Flight-Controller.cpp  # PPM → sensors → stabilise → ESCs
├── assets/                    # Photos used in this README
└── README.md
```

### 🎮 `Transmitter.cpp`

- Reads 4 analog axes with the ESP32 ADC in **12-bit** mode, **11 dB attenuation** (full 0–3.3 V range).
- Uses a **dummy-read + 30 µs settle + real-read** pattern to avoid ADC multiplexer cross-talk.
- Maps `0…4095 → 1000…2000 µs`; switches map to `1000 / 2000`.
- Sends a packed struct every **10 ms** target:

```cpp
struct RCData {
  uint16_t ch[6];   // CH1 Roll · CH2 Pitch · CH3 Throttle · CH4 Yaw · CH5 Arm · CH6 Aux
};                  // 12 bytes on air
```

- The TFT refreshes at 5 Hz, which keeps SPI time free for the radio.

### 📡 `Receiver.cpp`

- Accepts only packets whose size is **exactly `sizeof(RCData)`** (basic integrity check).
- Link considered healthy if a packet arrived within **500 ms**; otherwise the failsafe is latched:

| Channel | Failsafe value |
|---|:---:|
| Roll / Pitch / Yaw | 1500 (centre) |
| Throttle | 1000 (minimum) |
| CH5 Arm | 1000 (**disarmed**) |
| CH6 Aux | 1000 |

- **PPM generator**: an ESP32 hardware timer (1 µs tick) toggles GPIO13 inside an `IRAM_ATTR` ISR: 300 µs pulses, per-channel gaps, and a sync gap to fill a **22.5 ms** frame.
- The ISR only reads `ppmOut[]`; the main loop updates it inside a critical section, so frames are never half-written.

### 🧠 `Flight-Controller.cpp`

| Stage | What happens |
|---|---|
| **PPM decode** | Falling-edge ISR measures pulse spacing; gap > 3000 µs = frame sync; values clamped 1000–2000 and copied atomically into `ppm[]` |
| **Arming** | `armed = CH5 > 1500` and `signalOK = last PPM < 500 ms ago` |
| **Sensors** | MPU6050 angles/gyro, HMC5883L heading (`atan2(y, x)`), BMP280 altitude (QNH 1013.25 hPa), GPS via TinyGPS++ |
| **Control** | Proportional stabiliser, `Kp = 1.8`: roll/pitch from fused angle, yaw from gyro-Z rate |
| **Mixing** | Throttle ± roll ± pitch ± yaw (table above) |
| **Output** | 4 × `writeMicroseconds()` via ESP32Servo, clamped 1000–2000 µs |
| **Telemetry** | `R:<roll>,P:<pitch>,Y:<yaw>,GX:<gx>,GY:<gy>,ALT:<alt>` newline-terminated |
| **OLED** | Mode, signal state, RC channels, accel/gyro, baro altitude, compass heading, GPS lat/lon (120 ms refresh) |

### 📊 Radio link parameters

| Parameter | Value |
|---|---|
| Frequency | 433 MHz |
| Spreading factor | SF7 |
| Bandwidth | 250 kHz |
| Coding rate | 4/5 |
| Payload | 12 bytes (6 × uint16) |
| Approx. airtime | ~20 ms per packet → roughly 40–50 updates/s |
| Failsafe timeout | 500 ms |

> 💡 SF7 / 250 kHz favours **low latency** over maximum range. Raise the SF or lower the BW for more range at the cost of update rate (change on **both** TX and RX).

---

## 🚀 Getting Started

### 1. Clone

```bash
git clone https://github.com/<your-username>/<your-repo>.git
cd <your-repo>
```

### 2. Install libraries

**Arduino IDE → Library Manager** (or PlatformIO `lib_deps`):

| Library | Used by |
|---|---|
| `LoRa` by Sandeep Mistry | TX, RX |
| `Adafruit GFX Library` | TX, RX, FC |
| `Adafruit ST7735 and ST7789 Library` | TX |
| `Adafruit SSD1306` | RX, FC |
| `ESP32Servo` | FC |
| `MPU6050_tockn` | FC |
| `Adafruit BMP280 Library` | FC |
| `Adafruit HMC5883 Unified` + `Adafruit Unified Sensor` | FC |
| `TinyGPSPlus` | FC |

**Board support:** *esp32 by Espressif* **v2.x** (the receiver uses the 2.x timer API `timerBegin(0, 80, true)`; with core 3.x you must switch to `timerBegin(1000000)` and the new alarm API).

### 3. Flash the three boards

| Sketch | Board | Notes |
|---|---|---|
| `Transmitter.cpp` | ESP32 DevKit | Rename to `.ino` or place in a PlatformIO `src/` |
| `Receiver.cpp` | ESP32 DevKit | |
| `Flight-Controller.cpp` | ESP32 DevKit | Keep the drone **still and level** at boot: gyro offsets are calibrated in `setup()` |

PlatformIO example (`platformio.ini`):

```ini
[env:esp32dev]
platform  = espressif32@^6
board     = esp32dev
framework = arduino
monitor_speed = 115200
```

### 4. Bring-up checklist ✅

1. 🔌 **Props OFF.** Power the transmitter, TFT should show `TX ACTIVE` and live `CH1…CH6` values.
2. 📡 Power the drone's receiver, OLED should show `SIG: OK` and matching channel values.
3. 🧪 Move sticks and confirm the FC OLED shows `Sig: OK` with changing Roll / Pitch / Thr / Yaw.
4. 🎚️ **Calibrate ESCs** (max → min throttle) per your ESC's manual.
5. 🔐 Flip CH5 high to arm, then raise throttle and verify each motor spins in the correct direction.
6. 🤏 Tilt the frame by hand and confirm the motors that should speed up *do* speed up.
7. ❌ Turn the transmitter off, motors must drop to minimum within ~0.5 s.
8. 🚁 Only then fit propellers and test outdoors.

---

## 🔭 Known Limitations & Roadmap

This is a working proof-of-concept; the list below is the honest to-do for making it flight-worthy.

**Things worth fixing**

- [ ] **UART2 conflict:** `Serial2.begin(115200)` and the GPS `HardwareSerial GPS(2)` share the same UART2 peripheral. Starting the GPS at 9600 baud re-configures it, so telemetry and GPS cannot both work. Move telemetry to `Serial` (UART0) or use a different UART/pins.
- [ ] **Add a full PID** (I + D terms) and a **cascaded angle → rate** loop; currently it is P-only (`Kp = 1.8`).
- [ ] **Stick scaling:** the PID outputs are currently added directly in µs; map stick input to a *target angle* and use `error = target − measured`.
- [ ] **Joystick calibration:** add centre trim and a deadband (idle values show ≈1468 instead of 1500).
- [ ] **Loop timing:** add a fixed-rate loop (e.g. 250–500 Hz) and move slow I²C/OLED/GPS work out of the control path.
- [ ] **Throttle limits:** idle-spin and an anti-windup / motor-saturation strategy.
- [ ] **GPIO 15 / GPIO 2 / GPIO 12** are ESP32 *strapping pins*; avoid them for peripherals where possible.
- [ ] **ADC noise on transmitter:** use oversampling / a low-pass filter on joystick readings.

**Feature ideas**

- [ ] 🔙 GPS **Return-to-Home** and altitude-hold using BMP280
- [ ] 🧭 Magnetometer-assisted yaw hold
- [ ] 📲 Two-way LoRa telemetry back to the transmitter TFT (battery, altitude, GPS)
- [ ] 🔋 Battery-voltage monitoring + low-battery failsafe
- [ ] 💾 Blackbox logging to SD / flash
- [ ] 🧱 Custom PCB replacing the perf-board prototypes

---

## 🧪 Debugging tips

| Symptom | Likely cause |
|---|---|
| Receiver OLED `SIG: LOST` | Antenna missing, TX/RX LoRa parameters differ, or wrong CS/RST/DIO0 pin |
| FC shows `Sig: LOST` | Receiver PPM wire not connected to GPIO34, or **no common ground** |
| Motors twitch on power-up | ESC signal pins floating, or ESCs not calibrated |
| Drone drifts / oscillates | Gyro not calibrated at boot (was moving), wrong motor order or direction |
| Heading looks wrong | Magnetometer needs calibration away from motors and power wires |
| GPS shows `NO FIX` | Needs a clear sky view, allow several minutes for the first fix |

---

## 🤝 Contributing

Issues and pull requests are welcome, especially for PID tuning, sensor-fusion improvements and failsafe hardening.

1. Fork the repo
2. Create a feature branch: `git checkout -b feature/amazing-idea`
3. Commit: `git commit -m "Add amazing idea"`
4. Push and open a Pull Request

---

## 📜 License

Distributed under the **MIT License**. See `LICENSE` for details.

---

<div align="center">

### 👨‍💻 Author

**Your Name**
[GitHub](https://github.com/<your-username>) · [LinkedIn](https://linkedin.com/in/<your-handle>)

*If this project helped you, please ⭐ the repo!*

<img src="assets/drone-top-view.jpg" alt="Drone top view" width="70%"/>

**Built with ❤️, solder, and a lot of ESP32s.**

</div>
