//
// The current setup is using a cheap IMU ADXL345
//
// Currently rotational math and point coordinates are not performed on the esp32 but that is the next step
// Serial comunication with the visualizer (this can also be done by publishing the values to a database) wifi / BT
//
// To viw the points im using "Processing" this app reads the serial comunication at the correct port and is performing the math and displaying the values
//

#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_ADXL345_U.h>
#include <SparkFun_VL53L5CX_Library.h> 

Adafruit_ADXL345_Unified accel = Adafruit_ADXL345_Unified(12345);
SparkFun_VL53L5CX myToF;

void setup() {
  Serial.begin(115200);
  // SCL SDA pins for both sensors (serial conention)
  Wire.begin(4, 18);
  // 40 mHz
  Wire.setClock(400000); 

  if(!accel.begin()) { while(1); }
  if(!myToF.begin()) { while(1); }

  // 8x8 rays
  myToF.setResolution(64);
  myToF.setRangingFrequency(15); 
  myToF.startRanging();
}

void loop() {
  if (myToF.isDataReady()) {
    VL53L5CX_ResultsData results;
    if (myToF.getRangingData(&results)) {
      sensors_event_t event;
      accel.getEvent(&event);

      // Print Inertial Data
      Serial.print(event.acceleration.x, 2); Serial.print(",");
      Serial.print(event.acceleration.y, 2); Serial.print(",");
      Serial.print(event.acceleration.z, 2); Serial.print(",");

      // Print 64 points data
      for (int i = 0; i < 64; i++) {
        Serial.print(results.distance_mm[i]);
        if (i < 63) Serial.print(",");
      }
      //End Signal
      Serial.println();
    }
  }
  // delay to prevent serial buffer overflow
  delay(10); 
}