// for mpu6050 test angle

#include <Wire.h>

#define MPU_ADDR 0x68

float angle = 0.0;
unsigned long prevTime;

void setup() {
  Serial.begin(115200);
  delay(2000);

  Wire.begin(21, 22);

  // Wake MPU6050
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission();

  prevTime = micros();
  Serial.println("Angle estimation started");
}

void loop() {

  // ----- Time -----
  unsigned long now = micros();
  float dt = (now - prevTime) / 1000000.0;
  prevTime = now;

  // ----- Read MPU6050 -----
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true);

  int16_t ax = Wire.read() << 8 | Wire.read();
  int16_t ay = Wire.read() << 8 | Wire.read();
  int16_t az = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read(); // temp
  int16_t gx = Wire.read() << 8 | Wire.read();
  int16_t gy = Wire.read() << 8 | Wire.read();
  int16_t gz = Wire.read() << 8 | Wire.read();

  // ----- Accelerometer angle -----
  float accAngle = atan2(ax, az) * 180 / PI;

  // ----- Gyroscope rate -----
  float gyroRate = gy / 131.0;  // deg/sec

  // ----- Complementary filter -----
  angle = 0.98 * (angle + gyroRate * dt)
        + 0.02 * accAngle;

  // ----- Print -----
  Serial.print("Angle: ");
  Serial.println(angle);

  delay(25); // ~200 Hz loop
}