#include <Wire.h>

#define MPU_ADDR 0x68

// ===== TB6612FNG PINS =====
#define PWMA 25
#define AIN1 26
#define AIN2 27

#define PWMB 14
#define BIN1 12
#define BIN2 13

#define STBY 33

// ===== PWM CONFIG =====
#define PWM_FREQ 20000
#define PWM_RES 8
#define CH_A 0
#define CH_B 1

// ===== GAINS =====
float Kp = 24.0;
float Kd = 2.6;

// ===== FILTER =====
float alpha = 0.98;

// ===== OFFSET =====
float angleOffset = 3.0;

// ===== VARIABLES =====
float angle = 0;
unsigned long prevTime;

void setup() {
  Serial.begin(115200);
  delay(2000);

  Wire.begin(21, 22);

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0);
  Wire.endTransmission();

  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);

  ledcSetup(CH_A, PWM_FREQ, PWM_RES);
  ledcSetup(CH_B, PWM_FREQ, PWM_RES);
  ledcAttachPin(PWMA, CH_A);
  ledcAttachPin(PWMB, CH_B);

  prevTime = micros();
}

void loop() {

  unsigned long now = micros();
  float dt = (now - prevTime) * 1e-6;
  prevTime = now;

  if (dt <= 0 || dt > 0.02) return;

  // ===== MPU =====
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true);

  int16_t ax = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read();
  int16_t az = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read();
  Wire.read(); Wire.read();
  int16_t gy = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read();

  float accAngle = atan2(ax, az) * 180.0 / PI;
  float gyroRate = gy / 131.0;

  angle = alpha * (angle + gyroRate * dt)
        + (1 - alpha) * accAngle;

  float tilt = angle - angleOffset;

  // ===== SAFETY =====
  if (abs(tilt) > 25) {
    brakeMotors();
    return;
  }

  // ===== HARD STOP ZONE =====
  if (abs(tilt) < 0.8 && abs(gyroRate) < 1.5) {
    brakeMotors();
    return;
  }

  // ===== PD =====
  float output = -(Kp * tilt + Kd * gyroRate);

  // ===== APPROACH DAMPING (KEY FIX) =====
  int pwm = abs(output);

  if (abs(tilt) < 3.0) {
    pwm *= 0.4;   // slow down near balance
  }

  pwm = constrain(pwm, 0, 255);

  if (pwm < 35) pwm = 0;

  if (output > 0) forward(pwm);
  else backward(pwm);
}

// ===== MOTOR CONTROL =====
void forward(int spd) {
  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, LOW);
  digitalWrite(BIN1, HIGH);
  digitalWrite(BIN2, LOW);
  ledcWrite(CH_A, spd);
  ledcWrite(CH_B, spd);
}

void backward(int spd) {
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, HIGH);
  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, HIGH);
  ledcWrite(CH_A, spd);
  ledcWrite(CH_B, spd);
}

void brakeMotors() {
  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, HIGH);
  digitalWrite(BIN1, HIGH);
  digitalWrite(BIN2, HIGH);
  ledcWrite(CH_A, 0);
  ledcWrite(CH_B, 0);
}