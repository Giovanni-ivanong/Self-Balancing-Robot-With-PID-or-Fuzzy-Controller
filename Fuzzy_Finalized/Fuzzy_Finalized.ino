#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>

// --- Motor A ---
int enA = 14;
int in1 = 27;
int in2 = 26;

// --- Motor B ---
int enB = 32;
int in3 = 25;
int in4 = 33;

// --- PWM ---
const int freq        = 1000;
const int pwmChannelA = 0;
const int pwmChannelB = 1;
const int resolution  = 8;

// --- Fuzzy State ---
float lastError = 0;
float setpoint  = 5.0;

// --- MPU6050 ---
Adafruit_MPU6050 mpu;

// --- Triangular Membership Function ---
float getMembership(float val, float start, float peak, float end) {
  if (val <= start || val >= end) return 0.0;
  if (val == peak) return 1.0;
  if (val < peak) return (val - start) / (peak - start);
  return (end - val) / (end - peak);
}

// --- Shoulder Left ---
float getShoulderLeft(float val, float start, float peak) {
  if (val <= start) return 1.0;
  if (val >= peak)  return 0.0;
  return (peak - val) / (peak - start);
}

// --- Shoulder Right ---
float getShoulderRight(float val, float peak, float end) {
  if (val >= end)  return 1.0;
  if (val <= peak) return 0.0;
  return (val - peak) / (end - peak);
}

// --- Singleton Index ---
int getSingletonIndex(float val) {
  if (val <= -1.0)  return 0; // NL
  if (val <= -0.67) return 1; // NM
  if (val <= -0.33) return 2; // NS
  if (val ==  0.0)  return 3; // ZE
  if (val <=  0.33) return 4; // PS
  if (val <=  0.67) return 5; // PM
  return 6;                   // PL
}

void setup() {
  Serial.begin(115200);
  if (!mpu.begin()) {
    Serial.println("MPU6050 not found!");
    while (1) yield();
  }
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  pinMode(in1, OUTPUT);
  pinMode(in2, OUTPUT);
  pinMode(in3, OUTPUT);
  pinMode(in4, OUTPUT);

  ledcAttachChannel(enA, freq, resolution, pwmChannelA);
  ledcAttachChannel(enB, freq, resolution, pwmChannelB);
  stopMotors();
}

void loop() {
  // Timing control — 100Hz
  static unsigned long lastLoop = 0;
  unsigned long now = micros();
  if (now - lastLoop < 10000) return;
  lastLoop = now;

  // 1. Get Sensor Data
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);


  // 1. Read angle
  float currentAngle = atan2(a.acceleration.x,
    sqrt(a.acceleration.y * a.acceleration.y +
         a.acceleration.z * a.acceleration.z)) * 180.0 / PI;

  float error  = currentAngle - setpoint;
  float dError = error - lastError;
  lastError = error;

  // =============================================
  // SAFETY FALLBACK: Large tilt override
  // =============================================
  const float FALLBACK_ANGLE = 15.0;
  if (error > FALLBACK_ANGLE) {
    moveForward(255);
    Serial.println("FALLBACK: Tilt too large (forward)");
    delay(10);
    return;
  } else if (error < -FALLBACK_ANGLE) {
    moveBackward(255);
    Serial.println("FALLBACK: Tilt too large (backward)");
    delay(10);
    return;
  }

  // =============================================
  // STEP 1: NORMALIZE INPUTS
  // =============================================
  const float ERROR_SCALE  = 10.0;  // 
  const float DERROR_SCALE = 120.0; // 

  float normalizedError  = constrain(error  / ERROR_SCALE,  -1.0, 1.0);
  float normalizedDError = constrain(dError / DERROR_SCALE, -1.0, 1.0);

  // =============================================
  // STEP 2: FUZZIFY (with shoulder MFs at boundaries)
  // =============================================
  // -- Error membership (5 sets) --
  float eNB = getShoulderLeft (normalizedError, -1.0, -0.5);       // Negative Big
  float eNS = getMembership   (normalizedError, -1.0, -0.5,  0.0); // Negative Small
  float eZE = getMembership   (normalizedError, -0.5,  0.0,  0.5); // Zero
  float ePS = getMembership   (normalizedError,  0.0,  0.5,  1.0); // Positive Small
  float ePB = getShoulderRight(normalizedError,  0.5,  1.0);       // Positive Big

  // -- dError membership (5 sets) --
  float dNB = getShoulderLeft (normalizedDError, -1.0, -0.5);       // Negative Big
  float dNS = getMembership   (normalizedDError, -1.0, -0.5,  0.0); // Negative Small
  float dZE = getMembership   (normalizedDError, -0.5,  0.0,  0.5); // Zero
  float dPS = getMembership   (normalizedDError,  0.0,  0.5,  1.0); // Positive Small
  float dPB = getShoulderRight(normalizedDError,  0.5,  1.0);       // Positive Big

  // =============================================
  // STEP 3: OUTPUT SINGLETONS (7 levels)
  // =============================================
  const float NL_OUT = -1.0;
  const float NM_OUT = -0.67;
  const float NS_OUT = -0.33;
  const float ZE_OUT =  0.0;
  const float PS_OUT =  0.33;
  const float PM_OUT =  0.67;
  const float PL_OUT =  1.0;

  const float outputSingletons[7] = {
    NL_OUT, NM_OUT, NS_OUT, ZE_OUT, PS_OUT, PM_OUT, PL_OUT
  };

  // =============================================
  // STEP 4: RULE BASE [5][5]
  // Rows = error  (NB, NS, ZE, PS, PB)
  // Cols = dError (NB, NS, ZE, PS, PB)
  // =============================================
  //                   dNB     dNS     dZE     dPS     dPB
  float rules[5][5] = {
    { NL_OUT, NL_OUT, NL_OUT, NM_OUT, NS_OUT },  // eNB
    { NL_OUT, NL_OUT, NM_OUT, NS_OUT, ZE_OUT },  // eNS
    { NL_OUT, NM_OUT, ZE_OUT, PM_OUT, PL_OUT },  // eZE
    { ZE_OUT, NS_OUT, PM_OUT, PL_OUT, PL_OUT },  // ePS
    { NS_OUT, ZE_OUT, PL_OUT, PL_OUT, PL_OUT },  // ePB
  };

  float eMemberships[5] = { eNB, eNS, eZE, ePS, ePB };
  float dMemberships[5] = { dNB, dNS, dZE, dPS, dPB };

  // =============================================
  // STEP 5: MIN-MAX MAMDANI INFERENCE
  // =============================================
  float aggregated[7] = {0, 0, 0, 0, 0, 0, 0};

  for (int i = 0; i < 5; i++) {
    for (int j = 0; j < 5; j++) {
      float firingStrength = min(eMemberships[i], dMemberships[j]);
      if (firingStrength > 0.0) {
        int outIndex = getSingletonIndex(rules[i][j]);
        aggregated[outIndex] = max(aggregated[outIndex], firingStrength);
      }
    }
  }

  // =============================================
  // STEP 6: DEFUZZIFY (Centroid)
  // =============================================
  float numerator   = 0.0;
  float denominator = 0.0;

  for (int k = 0; k < 7; k++) {
    numerator   += aggregated[k] * outputSingletons[k];
    denominator += aggregated[k];
  }

  float fuzzyOutput = 0.0;
  if (denominator > 0.001) {
    fuzzyOutput = numerator / denominator;
  }

  // =============================================
  // STEP 7: DENORMALIZE
  // =============================================
  float pwmOutput = fuzzyOutput * 255.0;
  pwmOutput = constrain(pwmOutput, -255.0, 255.0);

  // =============================================
  // STEP 8: APPLY TO MOTORS (pure fuzzy, no MIN_PWM)
  // =============================================
  if (pwmOutput > 0) {
    moveForward((int)pwmOutput);
  } else if (pwmOutput < 0) {
    moveBackward((int)abs(pwmOutput));
  } else {
    stopMotors();
  }

  // Chart-friendly serial output
  Serial.print("Angle:");     Serial.print(currentAngle);
  Serial.print(",Error:");    Serial.print(error);
  Serial.print(",dError:");   Serial.print(dError);
  Serial.print(",PWM:");      Serial.println(pwmOutput);

  delay(10);
}

// --- Motor Helpers ---
void moveForward(int speed) {
  speed = constrain(speed, 0, 255);
  ledcWrite(enA, speed * 0.96);
  ledcWrite(enB, speed);
  digitalWrite(in1, HIGH);
  digitalWrite(in2, LOW);
  digitalWrite(in3, HIGH);
  digitalWrite(in4, LOW);
}

void moveBackward(int speed) {
  speed = constrain(speed, 0, 255);
  ledcWrite(enA, speed * 0.96);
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