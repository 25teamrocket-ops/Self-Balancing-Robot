//1.51 me humara khara ho gya tha 
// kp=24 ki=150 kd=1.2 beta=0.8.      batteries change karne ke pahle, got 30s 

//1.51 balance angle 
//kp=24 ki=500 kd=1.2 beta=0.8.      new batteries, 1.2 minuite




#include <Wire.h>
#include <MPU6050.h>

MPU6050 mpu(0x68);

/* ===== TB6612 MOTOR PINS ===== */
#define PWMA 25
#define AIN1 26
#define AIN2 27

#define PWMB 14
#define BIN1 12
#define BIN2 13

#define STBY 33

/* ===== PWM SETTINGS (ESP32 core v3.x) ===== */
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
float Ki = 824.0;      // KEEP ZERO
float Kd = 1.2;

float targetAngle = 1.51;

float integral = 0.0;
float prevError = 0.0;

/* ===== MOTOR CONTROL (FINAL, CORRECT) ===== */
void setMotorRaw(int pwm) {
  pwm = constrain(pwm, -150, 150);

  int duty = abs(pwm);
  if (duty > 0 && duty < 40) duty = 40;

  /*
    IMPORTANT:
    Both motors get SAME direction logic.
    If robot moves backward instead of forward,
    swap AIN1/AIN2 OR BIN1/BIN2 in hardware OR code.
  */

  bool forward = (pwm > 0);

  // Motor A
  digitalWrite(AIN1, forward);
  digitalWrite(AIN2, !forward);

  // Motor B
  digitalWrite(BIN1, forward);
  digitalWrite(BIN2, !forward);

  ledcWrite(PWMA, duty);
  ledcWrite(PWMB, duty);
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

  Serial.println("Calibrating gyro — keep robot still");
  calibrateGyro();
  Serial.println("Calibration done");

  prevTime = micros();
}

void loop() {
  int16_t ax, ay, az, gx, gy, gz;
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

  unsigned long now = micros();
  float dt = (now - prevTime) / 1000000.0;
  if (dt <= 0 || dt > 0.05) dt = 0.005;
  prevTime = now;

  /* ===== SENSOR FUSION ===== */
  float accelAngle = atan2((float)ax, (float)az) * 180.0 / PI;
  float gyroRate   = -(gy - gyroBias) / 131.0;

  angle = alpha * (angle + gyroRate * dt)
        + (1 - alpha) * accelAngle;

  angle = constrain(angle, -45, 45);

  /* ===== PID ===== */
  float error = targetAngle - angle;

  integral += error * dt;
  // integral = constrain(integral, -50, 50);

  float derivative = (error - prevError) / dt;
  float beta=0.71;
  float output = (Kp * error + Ki * integral + Kd * derivative)*beta;

  prevError = error;

  int pwm = (int)output;

  if (abs(error) < 1.0)
    pwm = constrain(pwm, -150, 150);

  setMotorRaw(pwm);

  Serial.print("angle: ");
  Serial.print(angle);
  Serial.print(" pwm: ");
  Serial.println(pwm);

  delay(2);   // ~400 Hz
}



// logs
// ki = 800 beta= 0.7
// ki = 830 beta=0.71 good result
// ki = 825 even better
// ki = 820 also good 2 mins