#include <Wire.h>
#include <MPU9250.h>

MPU9250 mpu;   // hideakitai MPU9250 library

// ===== L298N PINS =====
#define ENA 25
#define IN1 26
#define IN2 27

#define ENB 14
#define IN3 12
#define IN4 13

// ===== PWM =====
#define PWM_FREQ 20000
#define PWM_RES 8
#define CH_A 0
#define CH_B 1

// ===== FILTER =====
float alpha = 0.98;
float angle = 0.0;

// ===== GYRO =====
float gyroBias = 0.0;

// ===== TIME =====
unsigned long prevTime;

// ===== PID (START VALUES – DO NOT OVERTHINK) =====
float Kp = 20.0;
float Kd = 1.5;
float targetAngle = 0.0;

float prevError = 0.0;

// ===== MOTOR LIMITS =====
#define MIN_PWM 40
#define MAX_PWM 200

// ===== MOTOR DRIVE =====
void setMotor(int pwm) {
  pwm = constrain(pwm, -MAX_PWM, MAX_PWM);
  int duty = abs(pwm);

  if (duty > 0 && duty < MIN_PWM)
    duty = MIN_PWM;

  bool forward = (pwm > 0);

  digitalWrite(IN1, forward);
  digitalWrite(IN2, !forward);
  digitalWrite(IN3, forward);
  digitalWrite(IN4, !forward);

  ledcWrite(CH_A, duty);
  ledcWrite(CH_B, duty);
}

// ===== GYRO CALIBRATION =====
void calibrateGyro() {
  long sum = 0;
  for (int i = 0; i < 1000; i++) {
    mpu.update();
    sum += mpu.getGyroY();
    delay(2);
  }
  gyroBias = sum / 1000.0;
}

void setup() {
  Serial.begin(115200);
  delay(2000);

  Wire.begin(21, 22);

  if (!mpu.setup(0x68)) {
    Serial.println("MPU9250 NOT FOUND");
    while (1);
  }

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  ledcSetup(CH_A, PWM_FREQ, PWM_RES);
  ledcSetup(CH_B, PWM_FREQ, PWM_RES);
  ledcAttachPin(ENA, CH_A);
  ledcAttachPin(ENB, CH_B);

  Serial.println("Calibrating gyro — keep robot still");
  calibrateGyro();
  Serial.println("Calibration done");

  prevTime = micros();
}

void loop() {
  mpu.update();

  unsigned long now = micros();
  float dt = (now - prevTime) * 1e-6;
  if (dt <= 0 || dt > 0.05) dt = 0.005;
  prevTime = now;

  // ===== SENSOR FUSION =====
  float ax = mpu.getAccX();   // forward/backward axis
  float az = mpu.getAccZ();
  float gyroY = mpu.getGyroY() - gyroBias;

  float accelAngle = atan2(ax, az) * 180.0 / PI;

  angle = alpha * (angle + gyroY * dt)
        + (1 - alpha) * accelAngle;

  angle = constrain(angle, -45, 45);

  // ===== PD CONTROL =====
  float error = (targetAngle - angle)*(-1);
  float derivative = (error - prevError) / dt;
  prevError = error;

  float output = Kp * error + Kd * derivative;

  setMotor((int)output);

  // Debug (remove after tuning)
  Serial.print("Angle: ");
  Serial.print(angle);
  Serial.print("  PWM: ");
  Serial.println(output);

  delay(2);  // ~400 Hz loop
}