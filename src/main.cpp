/*
 * 18-CHANNEL HEXAPOD SERVO CONTROLLER with Inverse Kinematics
 * 
 * Purpose: Control 18 servo motors (3 per leg × 6 legs) using dual PCA9685 PWM drivers
 * Platform: Arduino with I²C communication
 * Application: Hexapod robot leg movement, gait generation, IK-based positioning
 * 
 * Hardware:
 *  - PCA9685 #1 (I²C addr 0x40): 16 channels (servos 0-15)
 *  - PCA9685 #2 (I²C addr 0x41): 16 channels (servos 16-17, only 2 used)
 *  - Total: 18 servo channels for 6 legs (Coxa, Femur, Tibia per leg)
 * 
 * Communication:
 *  - Serial at 115200 baud for command reception
 *  - I²C at 400kHz (standard mode) for servo driver control
 * 
 * Command Format:
 *  - Batch: "ALL,a0,a1,...,a17" (set all servos simultaneously)
 *  - Single: "servo_id,angle" (set one servo)
 *  - Angle range: -75° to +75° (mapped to 184-430 PWM units)
 */

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// ===== I²C PWM SERVO DRIVERS =====
// Two PCA9685 I²C PWM driver boards for servo control
Adafruit_PWMServoDriver pwm1 = Adafruit_PWMServoDriver(0x40);  // Channels 0-15 (servos 0-8)
Adafruit_PWMServoDriver pwm2 = Adafruit_PWMServoDriver(0x41);  // Channels 0-1 (servos 9-17, extra)

// ===== SERVO CALIBRATION CONSTANTS =====
// Pulse width mapping: converts angle (-75° to +75°) to PWM units (184-430)
#define PULSE_MIN  184      // PWM units for -75° (full left)
#define PULSE_MAX  430      // PWM units for +75° (full right)
#define ANGLE_MIN -75.0     // Minimum angle in degrees
#define ANGLE_MAX  75.0     // Maximum angle in degrees
#define SERVO_FREQ 50       // Servo frequency in Hz (standard 50 Hz)

#define SERVO_FREQ 50       // Servo frequency in Hz (standard 50 Hz)

// ===== SERVO CONTROL FUNCTIONS =====
/**
 * Convert angle in degrees to PWM pulse width and send to correct servo driver
 * 
 * param servoNum: Servo ID (0-17)
 * param angle: Desired angle in degrees (-75° to +75°)
 * 
 * Conversion formula:
 *   pw = (angle - ANGLE_MIN) * (PULSE_MAX - PULSE_MIN) / (ANGLE_MAX - ANGLE_MIN) + PULSE_MIN
 *    
 * Example: angle=0° (center)
 *   pw = (0 - (-75)) * (430 - 184) / (75 - (-75)) + 184 = 75 * 246 / 150 + 184 = 307
 */
void setServoAngle(int servoNum, float angle) {
  // Constrain angle to valid range (-75° to +75°)
  float ca = constrain(angle, ANGLE_MIN, ANGLE_MAX);
  
  // Convert angle to PWM pulse width (linear mapping)
  float pw = (ca - ANGLE_MIN) * (PULSE_MAX - PULSE_MIN) / (ANGLE_MAX - ANGLE_MIN) + PULSE_MIN;
  int pulse = (int)(pw + 0.5);  // Round to nearest integer
  
  // Send PWM command to appropriate servo driver
  if (servoNum < 9) {
    // Servos 0-8 on PWM driver #1 (0x40)
    pwm1.setPWM(servoNum, 0, pulse);
  } else {
    // Servos 9-17 on PWM driver #2 (0x41), adjust channel number
    pwm2.setPWM(servoNum - 9, 0, pulse);
  }
}

// ===== INITIALIZATION =====
void setup() {
  // Initialize serial communication at 115200 baud
  Serial.begin(115200);
  
  // Initialize PWM servo drivers on I²C bus
  pwm1.begin();           // Wake up PCA9685 #1 (addr 0x40)
  pwm1.setPWMFreq(SERVO_FREQ);  // Set to 50 Hz (standard servo frequency)
  
  pwm2.begin();           // Wake up PCA9685 #2 (addr 0x41)
  pwm2.setPWMFreq(SERVO_FREQ);  // Set to 50 Hz
  
  // Center all 18 servos at startup (0° = neutral position)
  for (int i = 0; i < 18; i++) {
    setServoAngle(i, 0.0);
  }
  
  // Send ready signal to host
  Serial.println("READY");
}

// ===== MAIN LOOP: SERIAL COMMAND PROCESSOR =====
/**
 * Monitor serial port for commands and control servos
 * 
 * Format 1 (Batch): "ALL,a0,a1,a2,...,a17"
 *   Example: "ALL,0,15,-30,45,-20,10,0,-45,30,20,15,10,5,0,-10,20,25,-15"
 *   Sets all 18 servos to specified angles
 * 
 * Format 2 (Single): "servo_id,angle"
 *   Example: "5,45" sets servo 5 to 45°
 */
void loop() {
  // Check if data available on serial port
  if (Serial.available() > 0) {
    // Read command until newline
    String data = Serial.readStringUntil('\n');
    data.trim();  // Remove whitespace
    if (data.length() == 0) return;  // Ignore empty commands

    // ===== PARSE BATCH COMMAND (ALL servos) =====
    // Format: "ALL,a0,a1,a2,...,a17"
    if (data.startsWith("ALL,")) {
      String rest = data.substring(4);  // Remove "ALL," prefix
      float angles[18];  // Store parsed angles
      int idx = 0;
      
      // Parse comma-separated angle values
      while (rest.length() > 0 && idx < 18) {
        int comma = rest.indexOf(',');
        if (comma == -1) {
          // Last value (no comma after)
          angles[idx++] = rest.toFloat();
          break;
        }
        // Extract value before comma
        angles[idx++] = rest.substring(0, comma).toFloat();
        // Move to next value
        rest = rest.substring(comma + 1);
      }
      
      // Send all parsed angles to servos
      for (int i = 0; i < idx; i++) {
        setServoAngle(i, angles[i]);
      }
      
      // Send completion acknowledgment
      Serial.println("DONE");
    } 
    
    // ===== PARSE SINGLE SERVO COMMAND =====
    // Format: "servo_id,angle"
    else {
      int comma = data.indexOf(',');
      if (comma != -1) {
        // Extract servo ID and angle
        int servo_id = data.substring(0, comma).toInt();
        float angle = data.substring(comma + 1).toFloat();
        
        // Send command to servo
        setServoAngle(servo_id, angle);
        
        // Send completion acknowledgment
        Serial.println("DONE");
      }
    }
  }
}