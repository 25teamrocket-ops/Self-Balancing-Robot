#include <Wire.h>

// =================== MPU6050 ===================
#define MPU_ADDR 0x68

// =================== MOTOR PINS =================
// CHANGE THESE PINS IF NEEDED
#define ENA 25
#define IN1 26
#define IN2 27

#define ENB 14
#define IN3 12
#define IN4 13

// =================== PID CONSTANTS =================
// START WITH THESE, TUNE LATER
float Kp = 22.0;
float Ki = 0.8;
float Kd = 1.2; 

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
  Wire.write(0);       // Wake up MPU6050
  Wire.endTransmission(true);

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  prevTime = micros();
}

// =================== LOOP ===================
void loop() {

  // -------- Time calculation --------
  unsigned long currentTime = micros();
  float dt = (currentTime - prevTime) / 1000000.0;
  prevTime = currentTime;

  // -------- Read MPU6050 --------
  int16_t accX, accZ, gyroY;

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true);

  accX = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read(); // accY ignore
  accZ = Wire.read() << 8 | Wire.read();

  Wire.read(); Wire.read(); // temp ignore

  Wire.read(); Wire.read(); // gyroX ignore
  gyroY = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read(); // gyroZ ignore

  // -------- Angle calculation --------

  accAngle = atan2(accX, accZ) * 180 / PI;
  gyroRate = gyroY / 131.0;   // deg/sec

  angle = alpha * (angle + gyroRate * dt) + (1 - alpha) * accAngle;

  // -------- PID --------

  error = 0 - angle;    // target angle = 0

  integral += error * dt;
  float derivative = (error - prevError) / dt;

  pidOutput = Kp * error + Ki * integral + Kd * derivative;
  prevError = error;

  // -------- Motor control --------
  int speed = constrain(abs(pidOutput), 0, 255);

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
  printf("IN1 : high")
  digitalWrite(IN2, LOW);
  printf("IN2 : low")

  digitalWrite(IN3, HIGH);
  printf("IN3 : high")

  digitalWrite(IN4, LOW);
  printf("IN4 : low")

  analogWrite(ENA, speed);
  analogWrite(ENB, speed);
  printf("speed:"+speed)

}

void moveBackward(int speed) {
  digitalWrite(IN1, LOW);
  printf("IN1 : low")
  digitalWrite(IN2, HIGH);
  printf("IN2 : high")
  digitalWrite(IN3, LOW);
  printf("IN3 : low")
  digitalWrite(IN4, HIGH);
  printf("IN4 : high")
  analogWrite(ENA, speed);
  analogWrite(ENB, speed);
  printf("speed:"+speed)
}