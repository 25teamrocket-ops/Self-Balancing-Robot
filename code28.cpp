#include <Wire.h>

// ================= MPU6050 =================
#define MPU_ADDR 0x68
#define SDA_PIN 21
#define SCL_PIN 22

// ================= TB6612FNG =================
#define PWMA 25
#define AIN1 26
#define AIN2 27

#define PWMB 14
#define BIN1 12
#define BIN2 13

#define STBY 33

// ================= PID ======================
float Kp = 35.0;
float Ki = 0.0;
float Kd = 2.0;

float balanceAngle = 0.2;   // adjust later

// ================= FILTER ===================
float alpha = 0.98;

// ================= VARIABLES ================
float angle = 0;
float error, prevError = 0;
float integral = 0;

unsigned long prevTime;

// ================= SETUP ====================
void setup() {
  Serial.begin(115200);
  delay(1500);

  // I2C
  Wire.begin(SDA_PIN, SCL_PIN);

  // Wake MPU6050
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0);
  Wire.endTransmission(true);

  // Motor pins
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT);

  digitalWrite(STBY, HIGH);   // enable TB6612

  // PWM (ESP32 Core v3.x)
  ledcAttach(PWMA, 20000, 8);   // 20kHz, 8-bit
  ledcAttach(PWMB, 20000, 8);

  stopMotors();

  prevTime = micros();
}

// ================= LOOP =====================
void loop() {

  // ----- Time -----
  unsigned long now = micros();
  float dt = (now - prevTime) / 1000000.0;
  prevTime = now;

  // if (dt <= 0 || dt > 0.05) return;

  // ----- Read MPU6050 -----
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true);

  int16_t ax = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read();      // ay ignored
  int16_t az = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read();      // temp ignored
  Wire.read(); Wire.read();      // gx ignored
  int16_t gy = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read();      // gz ignored

  // ----- Angle -----
  float accAngle = atan2(ax, az) * 180.0 / PI;
  float gyroRate = gy / 131.0;

  angle = alpha * (angle + gyroRate * dt)
        + (1 - alpha) * accAngle;

  // Serial.println(angle);
  // delay(50);   // slow down printing
  // angle = angle - balanceAngle;
  // Serial.println(angle);
  // delay(25);
  // ----- Safety -----
  if (abs(angle) > 30) {
    integral = 0;
    stopMotors();
    return;
  }

  // ----- PID -----
  error = angle-balanceAngle;

  integral += error * dt;
  integral = constrain(integral, -100, 100);

  float derivative = (error - prevError) / dt;
  prevError = error;

  float pid = Kp * error + Ki * integral + Kd * derivative;

  int speed = abs(pid);
  speed = constrain(speed, 0, 255);

  // Minimum PWM for TB6612
  if (speed > 0 && speed < 30) speed = 30;

  // ----- Motors -----
  if (pid > 0) {
    forward(speed);
  } else {
    backward(speed);
  }
  
}

// ================= MOTOR FUNCTIONS ==========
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