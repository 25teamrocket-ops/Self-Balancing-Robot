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

/* ===== PWM ===== */
const int pwmFreq = 20000;
const int pwmResolution = 8;

/* ===== TUNING ===== */
float Kp = 22.0;
float Kd = 1.4;
int deadZone = 40;
float alpha = 0.98;

/* ===== STATE ===== */
float angle = 0.0;
float prevAngle = 0.0;
unsigned long prevTime = 0;

void setMotor(int left, int right) {
  left = constrain(left, -255, 255);
  right = constrain(right, -255, 255);

  digitalWrite(AIN1, left >= 0);
  digitalWrite(AIN2, left < 0);
  ledcWrite(PWMA, abs(left));

  digitalWrite(BIN1, right >= 0);
  digitalWrite(BIN2, right < 0);
  ledcWrite(PWMB, abs(right));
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

  prevTime = millis();
  Serial.println("BALANCE START");
}

void loop() {
  int16_t ax, ay, az, gx, gy, gz;
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

  unsigned long now = millis();
  float dt = (now - prevTime) / 1000.0;
  if (dt <= 0) dt = 0.001;

  /* ===== ACCEL PITCH ===== */
  float accelAngle = atan2((float)ax, (float)az) * 180.0 / PI;

  /* ===== GYRO PITCH (SIGN FIXED) ===== */
  float gyroRate = -gy / 131.0;   // 🔴 THIS WAS THE BUG

  /* ===== COMPLEMENTARY FILTER ===== */
  angle = alpha * (angle + gyroRate * dt)
        + (1 - alpha) * accelAngle;

  /* ===== PD ===== */
  float dAngle = (angle - prevAngle) / dt;
  float output = Kp * angle + Kd * dAngle;

  int motorOut = (int)output;
  if (motorOut > 0) motorOut += deadZone;
  else if (motorOut < 0) motorOut -= deadZone;

  setMotor(-motorOut, -motorOut);

  prevAngle = angle;
  prevTime = now;

  Serial.println(angle);
  delay(5);
}