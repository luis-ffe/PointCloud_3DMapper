#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_ADXL345_U.h>
#include <SparkFun_VL53L5CX_Library.h>
#include <ESP32Servo.h>

// ================================================================
// CONFIGURATION
// ================================================================
const int SDA_PIN    = 4;
const int SCL_PIN    = 18;
const int BOTTOM_PIN = 13; 
const int TOP_PIN    = 12; 

const bool INVERT_TILT_DIRECTION = false; 
const float IMU_LEVEL_OFFSET     = 0.0; 

// PID TUNING (Slow & Smooth)
const int TILT_STOP         = 1500; 
const int TILT_MAX_SPEED    = 55;   
const int TILT_MIN_SPEED    = 38;   
const float Kp = 2.0;  
const float Ki = 0.8;  
const float Kd = 0.3;  
const float TILT_DEADBAND = 1.5; 

// SCAN PARAMETERS
const int BASE_MIN   = 40;
const int BASE_MAX   = 140;
const int BASE_STEP  = 5;

// ================================================================
// OBJECTS
// ================================================================
Adafruit_ADXL345_Unified accel = Adafruit_ADXL345_Unified(12345);
SparkFun_VL53L5CX myToF;
Servo bottomServo;
Servo topServo;

float targetPitchGlobal = 0; // To track "targetTilt" for Processing

// ================================================================
// SENSING
// ================================================================
float getPitchStable() {
  sensors_event_t event;
  accel.getEvent(&event);
  return (atan2(event.acceleration.y, event.acceleration.z) * 180.0 / PI) - IMU_LEVEL_OFFSET;
}

float getRollStable() {
  sensors_event_t event;
  accel.getEvent(&event);
  return atan2(event.acceleration.x, event.acceleration.z) * 180.0 / PI;
}

// ================================================================
// DATA PACKET (MATCHES PROCESSING 71-FIELD REQUIREMENT)
// Format: SCAN,base,targetT,pitch,roll,ax,ay,az,d0...d63
// ================================================================
void captureAndSendFrame() {
  VL53L5CX_ResultsData results;
  sensors_event_t event;
  accel.getEvent(&event); // Get raw accel for Processing HUD
  
  if (myToF.isDataReady() && myToF.getRangingData(&results)) {
    Serial.print("SCAN,");
    Serial.print(bottomServo.read()); Serial.print(",");     // [0] baseAngle
    Serial.print(targetPitchGlobal);  Serial.print(",");     // [1] targetTilt
    Serial.print(getPitchStable(), 2); Serial.print(",");    // [2] realPitch
    Serial.print(getRollStable(), 2);  Serial.print(",");    // [3] realRoll
    Serial.print(event.acceleration.x); Serial.print(",");   // [4] ax
    Serial.print(event.acceleration.y); Serial.print(",");   // [5] ay
    Serial.print(event.acceleration.z); Serial.print(",");   // [6] az
    
    // 64 distances (Fields [7] to [70])
    for (int i = 0; i < 64; i++) {
      Serial.print(results.distance_mm[i]);
      if (i < 63) Serial.print(",");
    }
    Serial.println(); 
  }
}

// ================================================================
// MOVEMENT
// ================================================================
bool moveTiltTo(float targetAngle) {
  targetPitchGlobal = targetAngle; // Update global for the data packet
  unsigned long startTime = millis();
  unsigned long lastTime = startTime;
  float integral = 0, prevError = 0;

  while (true) {
    unsigned long now = millis();
    float dt = (now - lastTime) / 1000.0;
    if (dt <= 0.0) dt = 0.01;

    float current = getPitchStable();
    float error = targetAngle - current;
    if (abs(error) <= TILT_DEADBAND) break;

    float pTerm = Kp * error;
    integral = constrain(integral + (error * dt), -20.0, 20.0); 
    float iTerm = Ki * integral;
    float dTerm = Kd * (error - prevError) / dt;

    float output = pTerm + iTerm + dTerm;
    int pwmOffset = (output > 0) ? (int)(output + TILT_MIN_SPEED) : (int)(output - TILT_MIN_SPEED);
    pwmOffset = constrain(pwmOffset, -TILT_MAX_SPEED, TILT_MAX_SPEED);

    topServo.writeMicroseconds(1500 + (INVERT_TILT_DIRECTION ? -pwmOffset : pwmOffset));

    prevError = error; lastTime = now;
    if (now - startTime > 8000) break;
    delay(60); 
  }
  topServo.writeMicroseconds(TILT_STOP);
  delay(300); 
  return true;
}

void moveBaseTo(int targetDeg) {
  int currentDeg = bottomServo.read();
  if (currentDeg < 0 || currentDeg > 180) currentDeg = 90;
  int step = targetDeg > currentDeg ? 1 : -1;
  while (currentDeg != targetDeg) {
    currentDeg += step;
    bottomServo.write(currentDeg);
    delay(20); 
  }
}

// ================================================================
// SETUP & LOOP
// ================================================================
void setup() {
  Serial.begin(115200);
  Wire.begin(SDA_PIN, SCL_PIN, 400000);

  if (!accel.begin() || !myToF.begin()) {
    Serial.println("INIT_ERROR");
    while (1);
  }

  myToF.setResolution(64);
  myToF.setRangingFrequency(15);
  myToF.startRanging();

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  bottomServo.attach(BOTTOM_PIN, 500, 2400);
  topServo.attach(TOP_PIN, 500, 2400);

  topServo.writeMicroseconds(TILT_STOP);
  bottomServo.write(90);
  delay(1500);
  moveTiltTo(0.0);
}

void loop() {
  for (int baseAngle = BASE_MIN; baseAngle <= BASE_MAX; baseAngle += BASE_STEP) {
    moveBaseTo(baseAngle);
    for (float tp = 0; tp >= -40; tp -= 10) {
      moveTiltTo(tp);
      delay(200); 
      captureAndSendFrame(); 
    }
    moveTiltTo(0.0);
  }
  delay(5000); 
}