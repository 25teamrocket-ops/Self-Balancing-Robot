// #include <Wire.h>

// // =================== MPU6050 ===================
// #define MPU_ADDR 0x68

// // =================== MOTOR PINS =================
// // CHANGE THESE PINS IF NEEDED
// #define ENA 25
// #define IN1 26
// #define IN2 27

// #define ENB 14
// #define IN3 12
// #define IN4 13

// // =================== PID CONSTANTS =================
// // START WITH THESE, TUNE LATER
// float Kp = 22.0;
// float Ki = 0.8;
// float Kd = 1.2; 
 
// // =================== FILTER ===================
// float alpha = 0.98;

// // =================== VARIABLES ===================
// float accAngle, gyroRate;
// float angle = 0;

// float error, prevError = 0;
// float integral = 0;
// float pidOutput;

// unsigned long prevTime;
// unsigned long lastPrintTime = 0;


// // =================== SETUP ===================
// void setup() {
//   Serial.begin(115200);

//   Wire.begin();
//   Wire.beginTransmission(MPU_ADDR);
//   Wire.write(0x6B);
//   Wire.write(0);       // Wake up MPU6050
//   Wire.endTransmission(true);

//   pinMode(ENA, OUTPUT);
//   pinMode(IN1, OUTPUT);
//   pinMode(IN2, OUTPUT);

//   pinMode(ENB, OUTPUT);
//   pinMode(IN3, OUTPUT);
//   pinMode(IN4, OUTPUT);

//   prevTime = micros();
// }

// // =================== LOOP ===================
// void loop() {

//   // -------- Time calculation --------
//   unsigned long currentTime = micros();
//   float dt = (currentTime - prevTime) / 1000000.0;
//   prevTime = currentTime;

//   // -------- Read MPU6050 --------
//   int16_t accX, accZ, gyroY;

//   Wire.beginTransmission(MPU_ADDR);
//   Wire.write(0x3B);
//   Wire.endTransmission(false);
//   Wire.requestFrom(MPU_ADDR, 14, true);

//   accX = Wire.read() << 8 | Wire.read();
//   Wire.read(); Wire.read(); // accY ignore
//   accZ = Wire.read() << 8 | Wire.read();

//   Wire.read(); Wire.read(); // temp ignore

//   Wire.read(); Wire.read(); // gyroX ignore
//   gyroY = Wire.read() << 8 | Wire.read();
//   Wire.read(); Wire.read(); // gyroZ ignore

//   // -------- Angle calculation --------

//   accAngle = atan2(accX, accZ) * 180 / PI;
//   gyroRate = gyroY / 131.0;   // deg/sec

//   angle = alpha * (angle + gyroRate * dt) + (1 - alpha) * accAngle;

//   // -------- PID --------

//   error = 0 - angle;    // target angle = 0

//   integral += error * dt;
//   float derivative = (error - prevError) / dt;

//   pidOutput = Kp * error + Ki * integral + Kd * derivative;
//   prevError = error;

//   // -------- Motor control --------
//   int speed = constrain(abs(pidOutput), 0, 255);

//   if (pidOutput > 0) {
//     moveForward(speed);
//   } else {
//     moveBackward(speed);
//   }
//   if (millis() - lastPrintTime > 400
//   ) {  // print every 100 ms
//   lastPrintTime = millis();

//   // -------- Debug --------
//   Serial.print("Angle: ");
//   Serial.println(angle);
//   // Serial.print("  PID: ");
//   // Serial.println(pidOutput);
//   Serial.print("speed: ");
//   Serial.println(speed);
//   }

// }

// // =================== MOTOR FUNCTIONS ===================

// void moveForward(int speed) {
//   digitalWrite(IN1, HIGH);

//   digitalWrite(IN2, LOW);


//   digitalWrite(IN3, HIGH);


//   digitalWrite(IN4, LOW);
//   // Serial.println("forward");

//   analogWrite(ENA, speed);
//   analogWrite(ENB, speed);


// }

// void moveBackward(int speed) {
//   digitalWrite(IN1, LOW);

//   digitalWrite(IN2, HIGH);

//   digitalWrite(IN3, LOW);

//   digitalWrite(IN4, HIGH);
//   // Serial.println("backward");
//   analogWrite(ENA, speed);
//   analogWrite(ENB, speed);

// }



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
float Kp = 28.0;
float Ki = 0.0;
float Kd = 2.0;

float balanceAngle = 12.20;   // adjust later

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
  angle=angle - balanceAngle
  // ----- Safety -----
  if (abs(angle) > 30) {
    integral = 0;
    stopMotors();
    return;
  }

  // ----- PID -----
  error = angle;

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