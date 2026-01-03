#include <Wire.h>
#include <MPU6050.h>

MPU6050 mpu(0x68);

/* TB6612 */
#define PWMA 25
#define AIN1 26
#define AIN2 27
#define PWMB 14
#define BIN1 12
#define BIN2 13
#define STBY 33

const int pwmFreq = 20000;
const int pwmResolution = 8;

/* Filter */
float alpha = 0.98;
float angle = 0.0;

/* Gyro */
float gyroBias = 0.0;

/* Time */
unsigned long prevTime = 0;

/* ===== MOTOR (DIRECTION REVERSED) ===== */
void setMotorRaw(int pwm) {
  pwm = constrain(pwm, -255, 255);

  // LEFT MOTOR (reversed)
  digitalWrite(AIN1, pwm < 0);
  digitalWrite(AIN2, pwm >= 0);

  // RIGHT MOTOR (reversed)
  digitalWrite(BIN1, pwm < 0);
  digitalWrite(BIN2, pwm >= 0);

  ledcWrite(PWMA, abs(pwm));
  ledcWrite(PWMB, abs(pwm));
}

/* ===== GYRO CAL ===== */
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

  Serial.println("Calibrating gyro, keep still...");
  calibrateGyro();
  Serial.println("Done");

  prevTime = micros();
}

void loop() {
  int16_t ax, ay, az, gx, gy, gz;
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

  unsigned long now = micros();
  float dt = (now - prevTime) / 1000000.0;
  if (dt <= 0 || dt > 0.05) dt = 0.01;
  prevTime = now;

  /* ACCEL PITCH */
  float accelAngle = atan2((float)ax, (float)az) * 180.0 / PI;

  /* GYRO PITCH */
  float gyroRate = -(gy - gyroBias) / 131.0;

  /* FILTER */
  angle = alpha * (angle + gyroRate * dt)
        + (1 - alpha) * accelAngle;

  angle = constrain(angle, -45, 45);

  /* ===== FORCED MOTOR TEST ===== */
  int pwm = 0;

  if (angle > 5) {
    pwm = 120;      // FORCE FORWARD
  } 
  else if (angle < -5) {
    pwm = -120;     // FORCE BACKWARD
  } 
  else {
    pwm = 0;
  }

  setMotorRaw(pwm);

  Serial.print("angle: ");
  Serial.print(angle);
  Serial.print("  pwm: ");
  Serial.println(pwm);

  delay(5);
}
