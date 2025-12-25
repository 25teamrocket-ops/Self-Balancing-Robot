// #include <Wire.h>
// #include <MPU6050.h>

// MPU6050 mpu;
// int16_t ax, ay, az;

// void setup() {
//   Serial.begin(115200);
//   Wire.begin(21, 22);
//   Wire.setClock(100000);
//   mpu.initialize();
// }

// void loop() {
//   mpu.getAcceleration(&ax, &ay, &az);

//   Serial.print("AX: "); Serial.print(ax);
//   Serial.print(" AY: "); Serial.print(ay);
//   Serial.print(" AZ: "); Serial.println(az);

//   delay(200);
// }



#include <Wire.h>
#include <I2Cdev.h>
#include <MPU6050.h>

MPU6050 mpu;

// ================= MOTOR PINS ==\
===============
#define ENA 25
#define IN1 26
#define IN2 27

#define ENB 14
#define IN3 12
#define IN4 13

// ================= PWM =================
#define CH_A 0
#define CH_B 1
#define PWM_FREQ 20000
#define PWM_RES 8

// ================= PID =================
float Kp = 22.0;
float Ki = 0.0;
float Kd = 1.2;

// ================= FILTER =================
float alpha = 0.98;

// ================= VARIABLES =================
float angle = 0;
float accAngle, gyroRate;

float error, prevError = 0;
float integral = 0;
float pidOutput;

unsigned long prevTime;

// ================= SETUP =================
void setup() {
  Serial.begin(115200);
  Wire.begin();

  mpu.initialize();
  if (!mpu.testConnection()) {
    Serial.println("MPU6050 connection failed");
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

  prevTime = micros();
}

// ================= LOOP =================
void loop() {
  unsigned long now = micros();
  float dt = (now - prevTime) / 1000000.0;
  prevTime = now;

  int16_t ax, ay, az;
  int16_t gx, gy, gz;

  mpu.getAcceleration(&ax, &ay, &az);
  mpu.getRotation(&gx, &gy, &gz);

  accAngle = atan2(ax, az) * 180 / PI;
  gyroRate = gy / 131.0;

  angle = alpha * (angle + gyroRate * dt) +
          (1 - alpha) * accAngle;

  error = -angle;
  integral += error * dt;
  float derivative = (error - prevError) / dt;

  pidOutput = Kp * error + Ki * integral + Kd * derivative;
  prevError = error;

  int speed = constrain(abs(pidOutput), 0, 255);

  if (pidOutput > 0)
    forward(speed);
  else
    backward(speed);
}

// ================= MOTOR =================
void forward(int spd) {
  digitalWrite(IN1, HIGH);
  printf("IN1 : high");
  digitalWrite(IN2, LOW);
  printf("IN2 : low");

  digitalWrite(IN3, HIGH);
  printf("IN3 : high");

  digitalWrite(IN4, LOW);
  printf("IN4 : low");
  ledcWrite(CH_A, spd);
  ledcWrite(CH_B, spd);
  printf("speed : "+spd);
}

void backward(int spd) {
  digitalWrite(IN1, LOW);
  printf("IN1 : low");
  digitalWrite(IN2, HIGH);
  printf("IN2 : high");
  digitalWrite(IN3, LOW);
  printf("IN3 : low");
  digitalWrite(IN4, HIGH);
  printf("IN4 : high");
  ledcWrite(CH_A, spd);
  ledcWrite(CH_B, spd);
  printf("speed : "+spd);
}