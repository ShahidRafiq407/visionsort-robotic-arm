#include <Adafruit_PWMServoDriver.h>
#include <Arduino.h>
#include <Wire.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver();

// Calibration Structure: 0 Degree, 90 Degree (Center), 180 Degree
struct ServoCalibration {
  int pos0;
  int pos90;
  int pos180;
};

// Tumhara Exact Hardware Data (Index 0 to 5)
// Nayi range 102 se 512 k mutabiq set kar di gayi hai (Center 307)
ServoCalibration calib[6] = {
    {102, 307, 512}, // 0: Waist (Base) -> Standard (0=102, 180=512)
    {512, 307, 102}, // 1: Shoulder -> Inverted
    {102, 307, 512}, // 2: Elbow -> Standard (Fixed)
    {512, 307, 102}, // 3: Wrist Roll -> Inverted
    {102, 307, 512}, // 4: Wrist Pitch -> Standard (Fixed)
    {512, 307, 102}  // 5: Gripper -> Inverted
};

// Smooth Movement Variables
float currentAngles[6] = {90.0, 90.0, 90.0, 90.0, 90.0, 90.0};
int targetAngles[6] = {90, 90, 90, 90, 90, 90};

unsigned long lastUpdate = 0;
// Speed control: degrees per millisecond.
// 0.03 = 30 degrees/sec (Smooth & Gentle for pick/place)
float speed = 0.03;

int angleToPulse(int motorID, float angle) {
  if (angle < 0)
    angle = 0;
  if (angle > 180)
    angle = 180;

  float p0 = calib[motorID].pos0;
  float p90 = calib[motorID].pos90;
  float p180 = calib[motorID].pos180;

  // Float math for ultra-smooth sub-degree mapping
  if (angle <= 90.0) {
    return round(p0 + ((p90 - p0) * angle / 90.0));
  } else {
    return round(p90 + ((p180 - p90) * (angle - 90.0) / 90.0));
  }
}

void setup() {
  Serial.begin(115200);
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);

  // Safe Start 
  for (int i = 0; i < 6; i++) {
    currentAngles[i] = 90.0;
    targetAngles[i] = 90;
  }
  
  // Power stabilization delay (3 seconds)
  delay(3000);
  
  // Start servos at 90 after delay
  for (int i = 0; i < 6; i++) {
    pwm.setPWM(i * 2, 0, calib[i].pos90);
  }
}

void loop() {
  // 1. PYTHON SE DATA RECEIVE KARNA (Non-blocking for smooth motion)
  if (Serial.available() > 0) {
    String data = Serial.readStringUntil('\n');
    data.trim();

    if (data.length() > 0) {
      int vals[6] = {90, 90, 90, 90, 90, 90};
      int count = 0;
      int startIndex = 0;

      for (int i = 0; i < 6; i++) {
        int commaIndex = data.indexOf(',', startIndex);
        if (commaIndex == -1) {
          vals[i] = data.substring(startIndex).toInt();
          count = i + 1;
          break;
        } else {
          vals[i] = data.substring(startIndex, commaIndex).toInt();
          startIndex = commaIndex + 1;
        }
      }

      // Update Target Angles instead of moving instantly
      if (count >= 4) {
        targetAngles[0] = vals[0];
        targetAngles[1] = vals[1];
        targetAngles[2] = vals[2];

        int g = (count == 6) ? vals[5] : vals[3];
        targetAngles[5] = g;

        if (count == 6) {
          targetAngles[3] = vals[3];
          targetAngles[4] = vals[4];
        } else {
          targetAngles[3] = 90;
          targetAngles[4] = 90;
        }
      }
    }
  }

  // 2. SMOOTH MOVEMENT LOGIC (Time-based, no delays)
  unsigned long now = millis();
  unsigned long dt = now - lastUpdate;

  // Per-motor speeds (degrees per millisecond)
  // Motor 0 (Base) = 0.025 (Smooth but fast enough to reach 0/180 drop zones)
  // Motors 1-4 = smooth arm (0.03), Motor 5 = Gentle gripper (0.08)
  float motorSpeed[6] = {0.025, 0.03, 0.03, 0.03, 0.03, 0.08};

  if (dt >= 10) { // Every 10 milliseconds update the motors
    lastUpdate = now;

    for (int i = 0; i < 6; i++) {
      if (abs(currentAngles[i] - targetAngles[i]) > 0.2) { // Need to move
        float s = motorSpeed[i] * dt; // Use per-motor speed
        if (currentAngles[i] < targetAngles[i]) {
          currentAngles[i] += s;
          if (currentAngles[i] > targetAngles[i])
            currentAngles[i] = targetAngles[i];
        } else {
          currentAngles[i] -= s;
          if (currentAngles[i] < targetAngles[i])
            currentAngles[i] = targetAngles[i];
        }

        // Write the calculated smooth pulse to PCA9685
        pwm.setPWM(i * 2, 0, angleToPulse(i, currentAngles[i]));  // Pin mapping: 0, 2, 4, 6, 8, 10
      }
    }
  }
}