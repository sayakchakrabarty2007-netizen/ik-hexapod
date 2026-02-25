#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm1 = Adafruit_PWMServoDriver(0x40);
Adafruit_PWMServoDriver pwm2 = Adafruit_PWMServoDriver(0x41);

#define PULSE_MIN  184
#define PULSE_MAX  430
#define ANGLE_MIN -75.0
#define ANGLE_MAX  75.0
#define SERVO_FREQ 50

void setServoAngle(int servoNum, float angle) {
  float ca = constrain(angle, ANGLE_MIN, ANGLE_MAX);
  float pw = (ca - ANGLE_MIN) * (PULSE_MAX - PULSE_MIN) / (ANGLE_MAX - ANGLE_MIN) + PULSE_MIN;
  int pulse = (int)(pw + 0.5);
  if (servoNum < 9) pwm1.setPWM(servoNum, 0, pulse);
  else pwm2.setPWM(servoNum - 9, 0, pulse);
}

void setup() {
  Serial.begin(115200);
  pwm1.begin(); pwm1.setPWMFreq(SERVO_FREQ);
  pwm2.begin(); pwm2.setPWMFreq(SERVO_FREQ);
  for (int i = 0; i < 18; i++) setServoAngle(i, 0.0);
  Serial.println("READY");
}

void loop() {
  if (Serial.available() > 0) {
    String data = Serial.readStringUntil('\n');
    data.trim();
    if (data.length() == 0) return;

    // Format: ALL,a0,a1,a2,...,a17
    if (data.startsWith("ALL,")) {
      String rest = data.substring(4);
      float angles[18]; int idx = 0;
      while (rest.length() > 0 && idx < 18) {
        int comma = rest.indexOf(',');
        if (comma == -1) { angles[idx++] = rest.toFloat(); break; }
        angles[idx++] = rest.substring(0, comma).toFloat();
        rest = rest.substring(comma + 1);
      }
      for (int i = 0; i < idx; i++) setServoAngle(i, angles[i]);
      Serial.println("DONE");
    } else {
      // Single servo format: servo_id,angle
      int comma = data.indexOf(',');
      if (comma != -1) {
        int sid = data.substring(0, comma).toInt();
        float ang = data.substring(comma + 1).toFloat();
        setServoAngle(sid, ang);
        Serial.println("DONE");
      }
    }
  }
}