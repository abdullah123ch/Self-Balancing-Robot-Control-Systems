#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>

Adafruit_MPU6050 mpu;

// Calibration Variables
float gyroX_offset = 0;
float accAngle_offset = 0;
float robotAngle = 0;
unsigned long prevTime = 0;

void calibrateMPU() {
  Serial.println("!!! CALIBRATING: Hold the robot PERFECTLY upright !!!");
  float gyroSum = 0;
  float accSum = 0;
  int samples = 500;

  for (int i = 0; i < samples; i++) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    
    gyroSum += g.gyro.x;
    accSum += atan2(a.acceleration.y, a.acceleration.z) * 180 / PI;
    
    delay(5); // Small delay between samples
    if (i % 100 == 0) Serial.print("."); 
  }

  gyroX_offset = gyroSum / samples;
  accAngle_offset = accSum / samples;
  
  Serial.println("\nCalibration Complete!");
  Serial.print("Gyro Offset: "); Serial.println(gyroX_offset);
  Serial.print("Accel Angle Offset: "); Serial.println(accAngle_offset);
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  
  if (!mpu.begin()) {
    Serial.println("MPU6050 not found!");
    while (1);
  }

  calibrateMPU(); // Run calibration at startup
  prevTime = micros();
}

void loop() {
  unsigned long currentTime = micros();
  float dt = (currentTime - prevTime) / 1000000.0;
  prevTime = currentTime;

  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  // Apply Calibration: Subtract offsets from raw readings
  float accAngle = (atan2(a.acceleration.y, a.acceleration.z) * 180 / PI) - accAngle_offset;
  float gyroRate = (g.gyro.x - gyroX_offset) * 180 / PI;

  // Complementary Filter
  robotAngle = 0.98 * (robotAngle + gyroRate * dt) + 0.02 * accAngle;

  Serial.print("Calibrated Angle: ");
  Serial.println(robotAngle);

  delay(10);
}