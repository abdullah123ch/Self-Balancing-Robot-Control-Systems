Self-Balancing Robot and Control Systems

## Overview
This workspace contains a complete set of laboratory experiments centered on an ESP32-based self-balancing robot. The project progresses from sensor calibration and controller implementation to real-time PID tuning, light-based navigation, and MATLAB-based model validation.

> Status: This project is currently under development and may be updated as new features and improvements are added.

## Project Goals
- Build and test a self-balancing robot using an MPU6050 IMU and motor driver.
- Implement and tune PID control for balance stabilization.
- Explore a live web-based tuning interface for adjusting controller parameters.
- Extend the system with light-following behavior using LDR sensors.
- Validate the experimental response against a simulated control model in MATLAB.

## Repository Structure
- [CEP1_SISO/CEP1_SISO.ino](CEP1_SISO/CEP1_SISO.ino) - First self-balancing implementation with a live web tuner for PID parameters.
- [CEP2_MIMO/CEP2_MIMO.ino](CEP2_MIMO/CEP2_MIMO.ino) - An extended version that adds light-following logic and additional steering behavior.
- [CEP3/CEP3.ino](CEP3/CEP3.ino) - A further iteration of the balancing system used for experimental testing.
- [CEP3/CEP3.m](CEP3/CEP3.m) - MATLAB script that simulates the plant and compares it with recorded experimental telemetry.
- [LDR/LDR.ino](LDR/LDR.ino) - A simple Arduino sketch for reading three LDR sensors and making navigation decisions based on light intensity.
- [MPU_calibration/MPU_calibration.ino](MPU_calibration/MPU_calibration.ino) - MPU6050 calibration sketch used to remove gyro and accelerometer offsets.
- CEP1.pdf, CEP2.pdf, CEP3.pdf - Lab documentation and report files associated with the project.

## Hardware Used
- ESP32 development board
- MPU6050 accelerometer/gyroscope module
- L298N motor driver
- Two DC motors with wheels
- LDR sensors for light-guided navigation

## Software and Tools
- Arduino IDE/PlatformIO
- ESP32 Arduino core
- MATLAB for simulation and analysis
- Serial Monitor for debugging and sensor observation

## Typical Workflow
1. Calibrate the MPU6050 using the calibration sketch.
2. Upload the balancing controller sketch to the ESP32.
3. Power the robot and verify the IMU readings and motor response.
4. Use the built-in web tuning page to adjust Kp, Ki, and Kd values.
5. Run the MATLAB script to compare the real system response with the simulated model.

## Notes
- Always start with conservative PID values to avoid unstable or unsafe motor behavior.
- The balancing robot should be tested carefully on a stable surface.
- The MATLAB script expects telemetry data to be available in the CEP3 folder.

## Summary
This project demonstrates a practical embedded systems and control engineering workflow: from hardware interfacing and sensor calibration to real-time control, tuning, and mathematical validation. It is suitable for academic lab work, demonstrations, and further extension into autonomous navigation.
