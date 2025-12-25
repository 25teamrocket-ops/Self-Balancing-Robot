#include <Wire.h>
#include <MPU9250.h>

MPU9250 mpu;

void setup() {
  Serial.begin(115200);
  delay(1000);

  // ESP32 I2C pins
  Wire.begin(21, 22);

  if (!mpu.setup(0x68)) {   // MPU9250 I2C address
    Serial.println("MPU9250 not connected!");
    while (1);
  }

  Serial.println("MPU9250 connected successfully!");
}

void loop() {
  if (mpu.update()) {

    // -------- ACCELEROMETER (g) --------
    Serial.print("ACC -> ");
    Serial.print(mpu.getAccX());
    Serial.print(" , ");
    Serial.print(mpu.getAccY());
    Serial.print(" , ");
    Serial.print(mpu.getAccZ());

    // -------- GYROSCOPE (deg/s) --------
    Serial.print(" | GYRO -> ");
    Serial.print(mpu.getGyroX());
    Serial.print(" , ");
    Serial.print(mpu.getGyroY());
    Serial.print(" , ");
    Serial.print(mpu.getGyroZ());

    // -------- MAGNETOMETER (µT) --------
    Serial.print(" | MAG -> ");
    Serial.print(mpu.getMagX());
    Serial.print(" , ");
    Serial.print(mpu.getMagY());
    Serial.print(" , ");
    Serial.print(mpu.getMagZ());

    Serial.println();
  }

  delay(20); // 50 Hz
}