# ESP32 MPU6050 — Offline Serial Data Visualiser

> A student project for logging and visualising IMU sensor data in real time — **no internet, no cloud, no server required.**

---

## Why This Exists

This project started from a simple frustration: I wanted to **see** what my MPU6050 was actually doing — roll, pitch, yaw, G-force — in real time, with live graphs, without having to set up a web server, Wi-Fi, MQTT broker, or any online dashboard.

The answer was **Serial Studio** — a free desktop app that reads directly from the COM/UART port and plots live graphs from comma-separated values. The ESP32 prints a single CSV line every 50ms over USB serial. Serial Studio receives it and renders everything instantly. That's the whole system. No internet. No accounts. No cloud.

---

## What It Does

- Reads **accelerometer**, **gyroscope**, and **temperature** from the MPU6050
- Computes **Roll**, **Pitch**, and **Yaw** angles using a complementary filter (98% gyro + 2% accel)
- Computes **G-Force** as a total vector magnitude
- Outputs a single **CSV line** over serial at 20Hz
- Lights an **LED on pin 23** when motion is detected
- Works entirely over **USB — no Wi-Fi, no Bluetooth, no internet**

---

## Hardware

| Component | Detail |
|---|---|
| Microcontroller | ESP32 (any variant) |
| IMU Sensor | MPU6050 (I²C) |
| LED | Any LED on GPIO 23 with a 220Ω resistor |
| Connection | USB to PC |

**Wiring:**

```
MPU6050 SDA  →  ESP32 GPIO 21
MPU6050 SCL  →  ESP32 GPIO 22
MPU6050 VCC  →  3.3V
MPU6050 GND  →  GND
LED (+)       →  GPIO 23 → 220Ω → GND
```

---

## Arduino Code

### Dependencies
Install these via Arduino Library Manager:
- `Adafruit MPU6050`
- `Adafruit Unified Sensor`

### The Serial Output Block

This is the core snippet that makes Serial Studio communication possible. Drop it into your loop — it replaces raw gyro values with computed angles and G-force:

```cpp
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <math.h>

Adafruit_MPU6050 mpu;
const int ledPin = 23;

float roll = 0, pitch = 0, yaw = 0;
unsigned long lastTime = 0;

void setup() {
  Serial.begin(115200);
  pinMode(ledPin, OUTPUT);
  if (!mpu.begin()) {
    Serial.println("Failed to find MPU6050 chip");
    while (1);
  }
  lastTime = millis();
  Serial.println("MPU6050 Ready!");
}

void loop() {
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  // Delta time
  unsigned long now = millis();
  float dt = (now - lastTime) / 1000.0;
  lastTime = now;

  // Roll & Pitch from accelerometer
  float accelRoll  = atan2(a.acceleration.y, a.acceleration.z) * 57.2958;
  float accelPitch = atan2(-a.acceleration.x,
                     sqrt(a.acceleration.y * a.acceleration.y +
                          a.acceleration.z * a.acceleration.z)) * 57.2958;

  // Complementary filter — 98% gyro + 2% accel
  roll  = 0.98 * (roll  + g.gyro.x * 57.2958 * dt) + 0.02 * accelRoll;
  pitch = 0.98 * (pitch + g.gyro.y * 57.2958 * dt) + 0.02 * accelPitch;
  yaw  += g.gyro.z * 57.2958 * dt;

  // G-Force
  float gForce = sqrt(a.acceleration.x * a.acceleration.x +
                      a.acceleration.y * a.acceleration.y +
                      a.acceleration.z * a.acceleration.z) / 9.81;

  // ── CSV line — Serial Studio reads this ──────────────────────────────────
  // Format: csv: accelX, accelY, accelZ, roll, pitch, yaw, gForce, temp
  Serial.print("csv: ");
  Serial.print(a.acceleration.x, 3);  Serial.print(", ");
  Serial.print(a.acceleration.y, 3);  Serial.print(", ");
  Serial.print(a.acceleration.z, 3);  Serial.print(", ");
  Serial.print(roll,   2);            Serial.print(", ");
  Serial.print(pitch,  2);            Serial.print(", ");
  Serial.print(yaw,    2);            Serial.print(", ");
  Serial.print(gForce, 3);            Serial.print(", ");
  Serial.println(temp.temperature, 2);

  // Motion detection — LED on pin 23
  if (abs(a.acceleration.x) > 5 ||
      abs(a.acceleration.y) > 5 ||
      abs(a.acceleration.z - 9.8) > 5) {
    digitalWrite(ledPin, HIGH);
    Serial.println("Motion Detected!");
  } else {
    digitalWrite(ledPin, LOW);
  }

  delay(50); // 20Hz — needed for complementary filter accuracy
}
```

### What the CSV line looks like

```
csv: 0.127, 0.180, 10.008, -12.30, 3.45, 0.87, 1.023, 25.04
csv: -1.666, 7.417, 6.419, -45.12, 28.33, 2.10, 1.284, 25.05
csv: -3.859, -6.977, 5.590, -112.4, 67.21, 8.44, 1.512, 25.07
```

---

## Setting Up Serial Studio

### 1. Download Serial Studio
Go to [serialstudio.github.io](https://serialstudio.github.io) and download the version for your OS (Windows / Mac / Linux). It is free and open source.

### 2. Connect your ESP32
- Upload the Arduino code first
- **Close the Arduino IDE Serial Monitor** — it will block the port
- Plug the ESP32 in via USB

### 3. Device Setup (right panel)
| Setting | Value |
|---|---|
| Frame Parsing | **Quick Plot (Comma Separated Values)** |
| I/O Interface | UART/COM |
| COM Port | your ESP32 port (`COMx` on Windows, `cu.usbmodem` on Mac) |
| Baud Rate | **115200** |
| Data Bits | 8 |
| Parity | None |
| Stop Bits | 1 |

### 4. Frame Parser (Project Editor)

Serial Studio needs to know where each CSV frame starts and ends. Open **Project Editor** and set:

```
frameStart  =  csv:
frameEnd    =  \n
separator   =  ,
```

Then paste this into the **Frame Parser** function field:

```javascript
function parse(frame) {
    if (!frame.startsWith("csv:")) return [];

    const values = frame
        .replace("csv:", "")
        .split(",")
        .map(v => parseFloat(v.trim()));

    if (values.length !== 8) return [];

    return values;
}
```

This tells Serial Studio to only process lines beginning with `csv:`, strip the prefix, split by comma, and return 8 numbers. Any other line — like `Motion Detected!` or `MPU6050 Ready!` — is silently ignored.

### 5. Dataset Configuration

In **Project Editor**, create 8 datasets with these settings:

| Index | Name | Unit | Min | Max | Widget |
|---|---|---|---|---|---|
| 1 | Accel X | m/s² | -20 | 20 | graph |
| 2 | Accel Y | m/s² | -20 | 20 | graph |
| 3 | Accel Z | m/s² | -20 | 20 | graph |
| 4 | Roll | ° | -180 | 180 | graph |
| 5 | Pitch | ° | -90 | 90 | graph |
| 6 | Yaw | ° | -180 | 180 | graph |
| 7 | G-Force | G | 0 | 5 | gauge |
| 8 | Temperature | °C | 20 | 35 | gauge |

> **Tip:** Keep FFT off — the sensor runs at 20Hz which is too slow for frequency analysis. Enable Graph on all motion channels so you see live line plots.

### 6. Connect and plot
Hit **Connect** in Serial Studio. You should immediately see 8 live channels plotting. Pick up the board and tilt it — Roll and Pitch will sweep across their full range. A sharp flick will spike G-Force above 2G.

---

## Troubleshooting

| Problem | Fix |
|---|---|
| `Resource Busy` on port | Close Arduino IDE Serial Monitor, then reconnect |
| Flat lines on all channels | Check Min/Max range — too wide a range makes small values invisible |
| Only 7 values parsing | The `csv:` prefix is still being counted as a value — check the frame parser |
| Yaw drifts slowly | Normal — MPU6050 has no magnetometer to correct yaw, only gyro integration |
| Temperature never changes | It reads chip die temperature, not room temperature — cup your hand around it to see it rise |
| `-inf` axis error | Serial Studio receiving `csv:` prefix as a number — enable the frame parser function |

---

## Notes on the Sensor

- **Temperature** is the MPU6050's internal die temperature — not ambient air. It reads ~25°C at room temperature due to self-heating and changes slowly.
- **Yaw** will drift over time since there is no magnetometer. Reset by power cycling the board.
- The **complementary filter** weight of `0.98/0.02` is a trade-off — higher gyro weight = smoother but more drift, higher accel weight = less drift but noisier on movement.

---

## License

MIT — use freely for learning, projects, or anything else.
