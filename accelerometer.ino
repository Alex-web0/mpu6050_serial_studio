// USING LIBRARIES  on Arduino IDE:
// IDE VErSION: 2.3.3
//
// LIB: https://github.com/adafruit/Adafruit_MPU6050 
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <math.h>

Adafruit_MPU6050 mpu;
const int ledPin = 23;

// Angle tracking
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

  // ── Delta time ────────────────────────────────────────────────────────────
  unsigned long now = millis();
  float dt = (now - lastTime) / 1000.0;
  lastTime = now;

  // ── Roll & Pitch from accelerometer ──────────────────────────────────────
  float accelRoll  = atan2(a.acceleration.y, a.acceleration.z) * 57.2958;
  float accelPitch = atan2(-a.acceleration.x,
                     sqrt(a.acceleration.y * a.acceleration.y +
                          a.acceleration.z * a.acceleration.z)) * 57.2958;

  // ── Complementary filter (98% gyro + 2% accel) ───────────────────────────
  roll  = 0.98 * (roll  + g.gyro.x * 57.2958 * dt) + 0.02 * accelRoll;
  pitch = 0.98 * (pitch + g.gyro.y * 57.2958 * dt) + 0.02 * accelPitch;
  yaw  += g.gyro.z * 57.2958 * dt;

  // ── G-Force (total vector magnitude / 9.81) ───────────────────────────────
  float gForce = sqrt(a.acceleration.x * a.acceleration.x +
                      a.acceleration.y * a.acceleration.y +
                      a.acceleration.z * a.acceleration.z) / 9.81;

  // ── CSV output ────────────────────────────────────────────────────────────
  // Index: 1=AccelX, 2=AccelY, 3=AccelZ, 4=Roll, 5=Pitch, 6=Yaw, 7=GForce, 8=Temp
  Serial.print("csv: ");
  Serial.print(a.acceleration.x, 3);  Serial.print(", ");
  Serial.print(a.acceleration.y, 3);  Serial.print(", ");
  Serial.print(a.acceleration.z, 3);  Serial.print(", ");
  Serial.print(roll,   2);            Serial.print(", ");
  Serial.print(pitch,  2);            Serial.print(", ");
  Serial.print(yaw,    2);            Serial.print(", ");
  Serial.print(gForce, 3);            Serial.print(", ");
  Serial.println(temp.temperature, 2);

  // ── Motion threshold ──────────────────────────────────────────────────────
  if (abs(a.acceleration.x) > 5 ||
      abs(a.acceleration.y) > 5 ||
      abs(a.acceleration.z - 9.8) > 5) {
    digitalWrite(ledPin, HIGH);
    Serial.println("Motion Detected!");
  } else {
    digitalWrite(ledPin, LOW);
  }

  delay(50); // 20Hz for smooth angle tracking
}