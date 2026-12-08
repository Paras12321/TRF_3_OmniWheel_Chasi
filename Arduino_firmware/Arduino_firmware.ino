#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <math.h>

#define Kp 0.06

const float d = 0.325;
const float r = 0.0485;
const float max_linear_vel = 1.93;
const float max_angular_vel = 5.94;
const int max_pwm = 120;
const float deadzone = 0.15;
const float yawDeadzone = 5.0;

float w1 = 0, w2 = 0, w3 = 0, pwmScale = 0;
double multi1 = 1.8;
double multi2 = 1.1;
double multi3 = 1.12;
float pwm1 = 0;
float pwm2 = 0;
float pwm3 = 0;

const int m1_dir = 28, m1_pwm = 11;
const int m2_dir = 26, m2_pwm = 12;
const int m3_dir = 38, m3_pwm = 9;

Adafruit_BNO055 bno(55, 0x28, &Wire);
bool bnoReady = false;
float SetP = 0.0;
float CP = 0.0;
float PID = 0.0;
float error = 0.0;

float currentStrength = 0.0;
float currentAngle = 0.0;

float wrapAngle180(float deg) {
  while (deg > 180.0f) {
    deg -= 360.0f;
  }
  while (deg < -180.0f) {
    deg += 360.0f;
  }
  return deg;
}

float getBno() {
  if (!bnoReady) {
    return 0.0f;
  }
  return bno.getVector(Adafruit_BNO055::VECTOR_EULER).x();
}

void CalculatePID() {
  CP = getBno();
  error = wrapAngle180(SetP - CP);
  if (abs(error) <= yawDeadzone) {
    PID = 0.0;
  } else {
    PID = -(Kp * error);
  }
}

void moveBot(float strength, float angleDeg) {
  strength = constrain(strength, 0.0, 1.0);
  const float wb = PID;

  float angleRad = angleDeg * (PI / 180.0);
  float linearMag = strength * max_linear_vel;

  float vx = -linearMag * cos(angleRad);
  float vy = linearMag * sin(angleRad);

  w1 = (cos((0) * (PI / 180.0)) * vx + sin((0) * (PI / 180.0)) * vy + d * wb) / r;
  w2 = (cos((120) * (PI / 180.0)) * vx + sin((120) * (PI / 180.0)) * vy + d * wb) / r;
  w3 = (cos((240) * (PI / 180.0)) * vx + sin((240) * (PI / 180.0)) * vy + d * wb) / r;

  if (w1 >= 0) {
    digitalWrite(m1_dir, LOW);
  } else {
    digitalWrite(m1_dir, HIGH);
  }

  if (w2 >= 0) {
    digitalWrite(m2_dir, HIGH);
  } else {
    digitalWrite(m2_dir, LOW);
  }

  if (w3 >= 0) {
    digitalWrite(m3_dir, HIGH);
  } else {
    digitalWrite(m3_dir, LOW);
  }

  pwmScale = 255.0 / (max_linear_vel / r);
  pwm1 = w1 * pwmScale * multi1;
  pwm2 = w2 * pwmScale * multi2;
  pwm3 = w3 * pwmScale * multi3;

  analogWrite(m1_pwm, constrain(abs(pwm1), 0, max_pwm));
  analogWrite(m2_pwm, constrain(abs(pwm2), 0, max_pwm));
  analogWrite(m3_pwm, constrain(abs(pwm3), 0, max_pwm));
}

void setup() {
  Serial.begin(115200);
  Serial3.begin(115200);

  pinMode(m1_pwm, OUTPUT);
  pinMode(m1_dir, OUTPUT);
  pinMode(m2_pwm, OUTPUT);
  pinMode(m2_dir, OUTPUT);
  pinMode(m3_pwm, OUTPUT);
  pinMode(m3_dir, OUTPUT);

  moveBot(0.0, 0.0);

  Wire.begin();
  Wire.beginTransmission(0x28);
  uint8_t addr = 0x29;
  if (Wire.endTransmission() == 0) {
    addr = 0x28;
  }
  bno = Adafruit_BNO055(55, addr, &Wire);

  if (bno.begin(OPERATION_MODE_IMUPLUS)) {
    delay(200);
    bno.setExtCrystalUse(true);
    SetP = getBno();
    bnoReady = true;
    Serial.print("BNO055 OK on 0x");
    Serial.print(addr, HEX);
    Serial.print(" | Setpoint Yaw = ");
    Serial.println(SetP, 1);
  } else {
    Serial.println("WARNING: BNO055 not found");
  }

  delay(2000);
}

void loop() {
  if (Serial.available() > 0) {
    String in = Serial.readStringUntil('\n');
    in.trim();
    if (in == "u") {
      SetP = getBno();
      Serial.print("Updated Setpoint: ");
      Serial.println(SetP, 1);
    }
  }

  while (Serial3.available() > 0) {
    String packet = Serial3.readStringUntil('\n');
    int startIdx = packet.indexOf('<');
    int endIdx = packet.indexOf('>');
  
    if (startIdx != -1 && endIdx > startIdx) {
      String payload = packet.substring(startIdx + 1, endIdx);
      int c1 = payload.indexOf(',');
      int c2 = payload.indexOf(',', c1 + 1);

      if (c1 > 0 && c2 > c1) {
        float x = payload.substring(0, c1).toFloat();
        float y = payload.substring(c1 + 1, c2).toFloat();
        float compassAngle = payload.substring(c2 + 1).toFloat();

        currentAngle = compassAngle;
        currentStrength = hypot(x, y);

        if (currentStrength < deadzone) 
        {
          currentStrength = 0.0;
        }
        Serial.println(packet);
      }
    }
  }

  CalculatePID();
  moveBot(currentStrength, currentAngle);

  // Serial.print("CP: ");
  // Serial.print(CP, 1);
  // Serial.print("\tSetP: ");
  // Serial.print(SetP, 1);
  // Serial.print("\tPID: ");
  // Serial.print(PID, 2);
  // Serial.print("\tErr: ");
  // Serial.print(error, 1);
  // Serial.print("\tPWM: ");
  // Serial.print(pwm1, 0);
  // Serial.print(",");
  // Serial.print(pwm2, 0);
  // Serial.print(",");
  // Serial.println(pwm3, 0);
}