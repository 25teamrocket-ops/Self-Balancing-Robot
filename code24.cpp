#include <Wire.h>
#include <MPU6050.h>

MPU6050 mpu(0x68);

/* ===== TB6612 PINS ===== */
#define PWMA 25
#define AIN1 26
#define AIN2 27

#define PWMB 14
#define BIN1 12
#define BIN2 13

#define STBY 33

/* ===== PWM (ESP32 CORE v3) ===== */
const int pwmFreq = 20000;
const int pwmResolution = 8;

/* ===== CONTROL PARAMS ===== */
float Kp = 22.0;
float Kd = 1.4;
float alpha = 0.98;

int deadZone = 40;
int minPWM   = 70;

/* ===== STATE ===== */
float angle = 0.0;
float prevAngle = 0.0;

/* ===== TIME ===== */
unsigned long prevTime = 0;

/* ===== GYRO BIAS ===== */
float gyroBias = 0.0;

/* ===== MOTOR CONTROL ===== */
void setMotor(int left, int right) {
  left  = constrain(left,  -255, 255);
  right = constrain(right, -255, 255);

  digitalWrite(AIN1, left >= 0);
  digitalWrite(AIN2, left < 0);
  ledcWrite(PWMA, abs(left));

  digitalWrite(BIN1, right >= 0);
  digitalWrite(BIN2, right < 0);
  ledcWrite(PWMB, abs(right));
}

/* ===== GYRO CALIBRATION ===== */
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

void setup() {
  Serial.begin(115200);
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
  Serial.println("Calibration done");

  prevTime = micros();
  Serial.println("SELF BALANCING STARTED");
}

void loop() {
  int16_t ax, ay, az, gx, gy, gz;
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

  unsigned long now = micros();
  float dt = (now - prevTime) / 1000000.0;
  if (dt <= 0 || dt > 0.05) dt = 0.01;
  prevTime = now;

  /* ===== ACCEL PITCH ===== */
  float accelAngle = atan2((float)ax, (float)az) * 180.0 / PI;

  /* ===== GYRO PITCH (SIGN + BIAS FIXED) ===== */
  float gyroRate = -(gy - gyroBias) / 131.0;

  /* ===== COMPLEMENTARY FILTER ===== */
  angle = alpha * (angle + gyroRate * dt)
        + (1 - alpha) * accelAngle;

  /* ===== SAFETY CLAMP ===== */
  angle = constrain(angle, -45.0, 45.0);

  /* ===== PD CONTROL ===== */
  float dAngle = (angle - prevAngle) / dt;
  float output = Kp * angle + Kd * dAngle;

  /* ===== DEAD-ZONE + MIN PWM ===== */
  int motorOut = (int)output;

  if (motorOut > 0) {
    motorOut = max(motorOut + deadZone, minPWM);
  } 
  else if (motorOut < 0) {
    motorOut = min(motorOut - deadZone, -minPWM);
  } 
  else {
    motorOut = 0;
  }

  /* ===== APPLY MOTORS ===== */
  setMotor(-motorOut, -motorOut);

  prevAngle = angle;

  /* DEBUG */
  Serial.print("angle: ");
  Serial.print(angle);
  Serial.print("  motorOut: ");
  Serial.println(motorOut);

  delay(5);
}