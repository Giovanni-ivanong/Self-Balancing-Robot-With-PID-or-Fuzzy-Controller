#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>

// --- Motor A connections ---
int enA = 14; 
int in1 = 27; 
int in2 = 26;

// --- Motor B connections ---
int enB = 32; 
int in3 = 25; 
int in4 = 33;

// --- PWM properties ---
const int freq = 1000;
const int pwmChannelA = 0;    
const int pwmChannelB = 1;
const int resolution = 8;

// --- MPU6050 Object ---
Adafruit_MPU6050 mpu;

// --- PID Define ---
float Kp = 25.0;
float Ki = 0.20;
float Kd = 0.02;

// --- PID Control Variable ---
float Setpoint = 4.5;
float Error = 0.0;
float Integral = 0.0;
float Derivative = 0.0;
float Last_error = 0.0;
float Output = 0.0;

void setup() {
  Serial.begin(115200);

  // Initialize MPU6050
  if (!mpu.begin()) {
    Serial.println("Failed to find MPU6050 chip");
    while (1) yield();
  }
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  // Set motor control pins to outputs
  pinMode(in1, OUTPUT);
  pinMode(in2, OUTPUT);
  pinMode(in3, OUTPUT);
  pinMode(in4, OUTPUT);
  
  // Configure PWM for motor speed control
  ledcAttachChannel(enA, freq, resolution, pwmChannelA);
  ledcAttachChannel(enB, freq, resolution, pwmChannelB);
  
  // Initial state: Motors off
  stopMotors();
}

void loop() {
  // Timing control — 200Hz
  static unsigned long lastLoop = 0;
  unsigned long now = micros();
  if (now - lastLoop < 5000) return;
  float dt = (now - lastLoop) / 1000000.0;
  lastLoop = now;

  // 1. Get Sensor Data
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  // 2. Calculate Pitch — pure accelerometer, no filter
  float accel_pitch = atan2(a.acceleration.x, sqrt(a.acceleration.y * a.acceleration.y + a.acceleration.z * a.acceleration.z));
  float pitch_degrees = accel_pitch * 180.0 / PI;

  // 3. PID
  Error        = Setpoint - pitch_degrees;
  float P_term = Kp * Error;

  if (abs(Error) > 0.8) {           
      Integral += Error;
      Integral = constrain(Integral, -100, 100);
  } else {
      Integral *= 0.90;                 
  }
  float I_term = Ki * Integral;

  Derivative   = (Error - Last_error) / dt;
  float D_term = Kd * Derivative;

  Output       = P_term + I_term + D_term;
  Output       = constrain(Output, -255, 255);
  Last_error   = Error;

  // 4. Teleplot
  Serial.print(">Pitch:");  Serial.println(pitch_degrees);
  Serial.print(">Error:");  Serial.println(Error);
  Serial.print(">Output:"); Serial.println(Output);

  // 5. Motor Control
  if (Output > 0) {
      int speed = (int)Output;
      moveBackward(speed);
  } else if (Output < 0) {
      int speed = (int)abs(Output);
      moveForward(speed);
  } else {
      stopMotors();
  }
}

// --- Helper Functions ---

void moveForward(int speed) {
  ledcWrite(enA, speed*0.96);
  ledcWrite(enB, speed);
  digitalWrite(in1, HIGH);
  digitalWrite(in2, LOW);
  digitalWrite(in3, HIGH);
  digitalWrite(in4, LOW);
}

void moveBackward(int speed) {
  ledcWrite(enA, speed*0.96);
  ledcWrite(enB, speed);
  digitalWrite(in1, LOW);
  digitalWrite(in2, HIGH);
  digitalWrite(in3, LOW);
  digitalWrite(in4, HIGH);
}

void stopMotors() {
  digitalWrite(in1, LOW);
  digitalWrite(in2, LOW);
  digitalWrite(in3, LOW);
  digitalWrite(in4, LOW);
  ledcWrite(enA, 0);
  ledcWrite(enB, 0);
}