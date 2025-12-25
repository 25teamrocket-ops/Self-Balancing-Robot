#include <Wire.h>

// =================== MPU6050 ===================
#define MPU_ADDR 0x68

// =================== MOTOR PINS =================
#define ENA 25
#define IN1 26
#define IN2 27

#define ENB 14
#define IN3 12
#define IN4 13

// =================== PID CONSTANTS =================
float Kp = 12.0;
float Ki = 0.0;
float Kd = 0.6;

// =================== FILTER ===================
float alpha = 0.98;

// =================== VARIABLES ===================
float accAngle, gyroRate;
float angle = 0;

float error, prevError = 0;
float integral = 0;
float pidOutput;

unsigned long prevTime;

// =================== SETUP ===================
void setup() {
  Serial.begin(115200);

  Wire.begin();
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0);   // wake MPU6050
  Wire.endTransmission(true);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  // ===== ESP32 PWM (Arduino Core v3.x) =====
  ledcAttach(ENA, 20000, 8);   // 20kHz, 8-bit
  ledcAttach(ENB, 20000, 8);

  stopMotors();

  delay(1000);  // allow sensor to settle
  prevTime = micros();
}

// =================== LOOP ===================
void loop() {

  // -------- Time --------
  unsigned long currentTime = micros();
  float dt = (currentTime - prevTime) / 1000000.0;
  prevTime = currentTime;

  if (dt <= 0 || dt > 0.05) return;

  // -------- MPU6050 Read --------
  int16_t accX, accZ, gyroY;

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true);

  accX = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read();        // accY ignore
  accZ = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read();        // temp ignore
  Wire.read(); Wire.read();        // gyroX ignore
  gyroY = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read();        // gyroZ ignore

  // -------- Angle --------
  accAngle = atan2(accX, accZ) * 180 / PI;
  gyroRate = gyroY / 131.0;

  angle = alpha * (angle + gyroRate * dt) +
          (1 - alpha) * accAngle;

  // -------- Dead Zone --------
  if (abs(angle) < 1.0) {
    stopMotors();
    integral = 0;
    return;
  }

  // -------- PID --------
  error = -angle;

  integral += error * dt;
  integral = constrain(integral, -50, 50);

  float derivative = (error - prevError) / dt;
  prevError = error;

  pidOutput = Kp * error + Ki * integral + Kd * derivative;

  int speed = constrain(abs(pidOutput), 0, 255);

  // -------- Motor Control --------
  if (pidOutput > 0) {
    moveForward(speed);
  } else {
    moveBackward(speed);
  }

  // -------- Debug --------
  Serial.print("Angle: ");
  Serial.print(angle);
  Serial.print("  PID: ");
  Serial.println(pidOutput);
}

// =================== MOTOR FUNCTIONS ===================

void moveForward(int speed) {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);

  ledcWrite(ENA, speed);
  ledcWrite(ENB, speed);
}

void moveBackward(int speed) {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);

  ledcWrite(ENA, speed);
  ledcWrite(ENB, speed);
}

void stopMotors() {
  ledcWrite(ENA, 0);
  ledcWrite(ENB, 0);
}
