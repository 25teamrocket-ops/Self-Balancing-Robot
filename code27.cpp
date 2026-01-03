#include <Wire.h>

/* ================= MPU6050 ================= */
#define MPU_ADDR 0x68
#define SDA_PIN 21
#define SCL_PIN 22

/* ================= TB6612FNG ================= */
#define PWMA 25
#define AIN1 26
#define AIN2 27

#define PWMB 14
#define BIN1 12
#define BIN2 13

#define STBY 33

/* ================= PID ================= */
float Kp = 28.0;
float Ki = 0.0;
float Kd = 2.0;

/* ================= FILTER ================= */
float alpha = 0.98;

/* ================= VARIABLES ================= */
float angle = 0.0;
float balanceAngle = 1.8;   // ← YOUR MEASURED BALANCE ANGLE

float error = 0, prevError = 0;
float integral = 0;

unsigned long prevTime;

/* ================= SETUP ================= */
void setup() {
  Serial.begin(115200);
  delay(2000);

  Wire.begin(SDA_PIN, SCL_PIN);

  // Wake MPU6050
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0);
  Wire.endTransmission(true);

  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT);

  digitalWrite(STBY, HIGH);

  ledcAttach(PWMA, 20000, 8);
  ledcAttach(PWMB, 20000, 8);

  stopMotors();

  prevTime = micros();

  Serial.println("Self Balancing Robot Started");
}

/* ================= LOOP ================= */
void loop() {

  unsigned long now = micros();
  float dt = (now - prevTime) / 1000000.0;
  prevTime = now;

  if (dt <= 0 || dt > 0.05) return;

  /* ===== READ MPU6050 ===== */
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true);

  int16_t ax = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read();                 // ay (unused)
  int16_t az = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read();                 // temp
  Wire.read(); Wire.read();                 // gx (unused)
  int16_t gy = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read();                 // gz

  /* ===== ANGLE ESTIMATION (PROVEN) ===== */
  float accAngle = atan2(ax, az) * 180.0 / PI;
  float gyroRate = gy / 131.0;

  angle = alpha * (angle + gyroRate * dt)
        + (1 - alpha) * accAngle;

  /* ===== SAFETY ===== */
  if (abs(angle - balanceAngle) > 30) {
    stopMotors();
    integral = 0;
    return;
  }

  /* ===== PID ===== */
  error = angle - balanceAngle;

  integral += error * dt;
  integral = constrain(integral, -100, 100);

  float derivative = (error - prevError) / dt;
  prevError = error;

  float pid = Kp * error + Ki * integral + Kd * derivative;

  int speed = constrain(abs(pid), 0, 255);
  if (speed > 0 && speed < 30) speed = 30;

  /* ===== MOTOR CONTROL ===== */
  if (pid > 0) {
    forward(speed);
  } else {
    backward(speed);
  }
}

/* ================= MOTOR FUNCTIONS ================= */
void forward(int spd) {
  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, LOW);
  digitalWrite(BIN1, HIGH);
  digitalWrite(BIN2, LOW);
  ledcWrite(PWMA, spd);
  ledcWrite(PWMB, spd);
}

void backward(int spd) {
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, HIGH);
  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, HIGH);
  ledcWrite(PWMA, spd);
  ledcWrite(PWMB, spd);
}

void stopMotors() {
  ledcWrite(PWMA, 0);
  ledcWrite(PWMB, 0);
}