#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_ADXL345_U.h>
#include <SparkFun_VL53L5CX_Library.h>
#include <ESP32Servo.h>

// --- Pins ---
const int BOTTOM_PIN = 13, TOP_PIN = 12; 
const int BTN_LEFT = 14, BTN_RIGHT = 27;

// --- Timing ---
unsigned long lastCaptureTime = 0;
const unsigned long CAPTURE_INTERVAL = 1000; // 2 seconds

Adafruit_ADXL345_Unified accel = Adafruit_ADXL345_Unified(12345);
SparkFun_VL53L5CX myToF;
Servo bottomServo, topServo;

int currentBaseAngle = 90;

void setup() {
  Serial.begin(115200);
  Wire.begin(4, 18, 400000);

  pinMode(BTN_LEFT, INPUT_PULLUP);
  pinMode(BTN_RIGHT, INPUT_PULLUP);

  if(!accel.begin() || !myToF.begin()) {
    Serial.println("INIT_ERROR");
    while(1);
  }

  myToF.setResolution(64);
  myToF.startRanging();

  ESP32PWM::allocateTimer(0);
  bottomServo.attach(BOTTOM_PIN);
  topServo.attach(TOP_PIN);
  
  bottomServo.write(currentBaseAngle);
  topServo.writeMicroseconds(1500); // Top servo idle
}

void captureAndSend() {
  VL53L5CX_ResultsData results;
  sensors_event_t e; 
  accel.getEvent(&e);

  if (myToF.getRangingData(&results)) {
    // Math: Get real-time tilt from IMU
    float pitch = atan2(e.acceleration.y, e.acceleration.z) * 180.0 / PI;
    float roll  = atan2(e.acceleration.x, e.acceleration.z) * 180.0 / PI;

    Serial.print("SCAN,");
    Serial.print(currentBaseAngle); Serial.print(","); 
    Serial.print(0.0);              Serial.print(","); 
    Serial.print(pitch, 2);         Serial.print(",");
    Serial.print(roll, 2);          Serial.print(",");
    Serial.print(e.acceleration.x); Serial.print(",");
    Serial.print(e.acceleration.y); Serial.print(",");
    Serial.print(e.acceleration.z); Serial.print(",");

    for (int i = 0; i < 64; i++) {
      Serial.print(results.distance_mm[i]);
      if (i < 63) Serial.print(",");
    }
    Serial.println();
  }
}

void loop() {
  // 1. Check Buttons for Base Movement
  if (digitalRead(BTN_LEFT) == LOW) {
    currentBaseAngle = constrain(currentBaseAngle - 5, 0, 180);
    bottomServo.write(currentBaseAngle);
    delay(200); 
  }

  if (digitalRead(BTN_RIGHT) == LOW) {
    currentBaseAngle = constrain(currentBaseAngle + 5, 0, 180);
    bottomServo.write(currentBaseAngle);
    delay(200);
  }

  // 2. Automatic Capture every 2 seconds
  if (millis() - lastCaptureTime >= CAPTURE_INTERVAL) {
    captureAndSend();
    lastCaptureTime = millis();
  }
}