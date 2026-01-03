#include <Wire.h>
#include <MPU6050.h>
#include "BluetoothSerial.h"

/* ================= BLUETOOTH ================= */
BluetoothSerial SerialBT;

/* ================= MPU ================= */
MPU6050 mpu(0x68);

/* ===== TB6612 MOTOR PINS ===== */
#define PWMA 25
#define AIN1 26
#define AIN2 27

#define PWMB 14
#define BIN1 12
#define BIN2 13

#define STBY 33

/* ===== PWM SETTINGS ===== */
const int pwmFreq = 20000;
const int pwmResolution = 8;

/* ===== FILTER ===== */
float alpha = 0.98;
float angle = 0.0;

/* ===== GYRO ===== */
float gyroBias = 0.0;

/* ===== TIME ===== */
unsigned long prevTime = 0;

/* ===== PID ===== */
float Kp = 24.0;
float Ki = 824.0;
float Kd = 1.2;

float baseTargetAngle = 1.51;
float targetAngle = 1.51;

float integral = 0.0;
float prevError = 0.0;

/* ===== BLUETOOTH CONTROL ===== */
float btForward = 0.0;   // -1 to +1
float btSteer   = 0.0;   // -1 to +1
unsigned long lastBtTime = 0;

/* ===== LIMITS ===== */
const int PWM_LIMIT = 150;

/* ================= MOTOR CONTROL ================= */
void setMotors(int leftPWM, int rightPWM) {
  leftPWM  = constrain(leftPWM,  -PWM_LIMIT, PWM_LIMIT);
  rightPWM = constrain(rightPWM, -PWM_LIMIT, PWM_LIMIT);

  // Motor A (left)
  digitalWrite(AIN1, leftPWM > 0);
  digitalWrite(AIN2, leftPWM <= 0);
  ledcWrite(PWMA, abs(leftPWM));

  // Motor B (right)
  digitalWrite(BIN1, rightPWM > 0);
  digitalWrite(BIN2, rightPWM <= 0);
  ledcWrite(PWMB, abs(rightPWM));
}

/* ================= GYRO CAL ================= */
void calibrateGyro() {
  long sum = 0;
  int16_t ax, ay, az, gx, gy, gz;

  for (int i = 0; i < 1000; i++) {
    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
    sum += gy;
    delay(2);
  }
  gyroBias = sum / 1000.0;
}

/* ================= BLUETOOTH READ ================= */
void readBluetooth() {
  if (SerialBT.available()) {
    String msg = SerialBT.readStringUntil('\n');
    int comma = msg.indexOf(',');

    if (comma > 0) {
      btForward = msg.substring(0, comma).toFloat();
      btSteer   = msg.substring(comma + 1).toFloat();

      btForward = constrain(btForward, -1.0, 1.0);
      btSteer   = constrain(btSteer,   -1.0, 1.0);

      lastBtTime = millis();
    }
  }

  // Failsafe: stop motion if BT lost
  if (millis() - lastBtTime > 500) {
    btForward = 0.0;
    btSteer   = 0.0;
  }
}

/* ================= SETUP ================= */
void setup() {
  Serial.begin(115200);
  SerialBT.begin("BalanceBot");   // Bluetooth name
  delay(2000);

  Wire.begin(21, 22, 100000);
  mpu.initialize();

  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);

  ledcAttach(PWMA, pwmFreq, pwmResolution);
  ledcAttach(PWMB, pwmFreq, pwmResolution);

  Serial.println("Calibrating gyro...");
  calibrateGyro();
  Serial.println("Gyro ready");

  prevTime = micros();
}

/* ================= LOOP ================= */
void loop() {
  readBluetooth();

  int16_t ax, ay, az, gx, gy, gz;
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

  unsigned long now = micros();
  float dt = (now - prevTime) * 1e-6;
  prevTime = now;
  if (dt <= 0 || dt > 0.05) dt = 0.005;

  /* ===== SENSOR FUSION ===== */
  float accelAngle = atan2((float)ax, (float)az) * 180.0 / PI;
  float gyroRate   = -(gy - gyroBias) / 131.0;

  angle = alpha * (angle + gyroRate * dt)
        + (1 - alpha) * accelAngle;

  angle = constrain(angle, -45, 45);

  /* ===== REMOTE LEAN CONTROL ===== */
  targetAngle = baseTargetAngle + btForward * 0.6;   // ±0.6°

  /* ===== PID ===== */
  float error = targetAngle - angle;
  integral += error * dt;

  float derivative = (error - prevError) / dt;
  float beta = 0.71;

  float output = (Kp * error + Ki * integral + Kd * derivative) * beta;
  prevError = error;

  int pwm = constrain((int)output, -PWM_LIMIT, PWM_LIMIT);

  /* ===== STEERING ===== */
  int steer = btSteer * 30;   // gentle turning

  int leftPWM  = pwm + steer;
  int rightPWM = pwm - steer;

  setMotors(leftPWM, rightPWM);

  delay(2);   // ~400 Hz
}