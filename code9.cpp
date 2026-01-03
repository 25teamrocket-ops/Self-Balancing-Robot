//finally when tb6612fng worked for the first time with mpu6050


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

// ===== PID CONSTANTS =====
float Kp = 40.0;
float Ki = 0.0;
float Kd = 2.8;

// ===== FILTER =====
float alpha = 0.98;

// ===== VARIABLES =====
float angle = 0;
float error, prevError = 0;
float integral = 0;

unsigned long prevTime;

void setup() {
  Serial.begin(115200);
  delay(2000);

  // I2C
  Wire.begin(21, 22);

  // Wake MPU6050
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0);
  Wire.endTransmission();

  // TB6612 pins
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT);

  digitalWrite(STBY, HIGH);

  // PWM
  ledcSetup(CH_A, PWM_FREQ, PWM_RES);
  ledcSetup(CH_B, PWM_FREQ, PWM_RES);
  ledcAttachPin(PWMA, CH_A);
  ledcAttachPin(PWMB, CH_B);

  prevTime = micros();
}

void loop() {

  // ===== TIME =====
  unsigned long now = micros();
  float dt = (now - prevTime) / 1000000.0;
  prevTime = now;

  // ===== READ MPU6050 =====
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true);

  int16_t ax = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read();   // ay ignored
  int16_t az = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read();   // temp ignored
  Wire.read(); Wire.read();   // gx ignored
  int16_t gy = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read();   // gz ignored

  // ===== ANGLE ESTIMATION =====
  float accAngle = atan2(ax, az) * 180 / PI;
  float gyroRate = gy / 131.0;

  angle = alpha * (angle + gyroRate * dt)
        + (1 - alpha) * accAngle;

  // ===== SAFETY CUTOFF =====
  if (abs(angle) > 12) {
    stopMotors();
    return;
  }

  // ===== PID =====
  error = -angle;
  integral += error * dt;
  float derivative = (error - prevError) / dt;
  prevError = error;

  float pid = Kp * error + Ki * integral + Kd * derivative;

  // ===== MOTOR OUTPUT =====
  int speed = constrain(abs(pid), 0, 200);

  if (speed > 0 && speed < 50) speed = 50;

  if (pid > 0) forward(speed);
  else backward(speed);
}

// ===== MOTOR FUNCTIONS =====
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

void stopMotors() {
  ledcWrite(CH_A, 0);
  ledcWrite(CH_B, 0);
}