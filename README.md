# NEUROGRIP-IMU-SENSOR-CONTROLLED-BIONIC-ARM-FOR-ASSISTIVE-TECHNOLOGY-

**Project Overview**
  NEUROGRIP is an IMU-based gesture-controlled bionic arm developed for assistive technology. It captures individual finger movements using five IMU sensors and reproduces the corresponding movements through servo motors.

**Hardware Components**

-> Arduino UNO
-> 5 × HW-013 IMU Sensors (MPU6050-based)
-> TCA9548A I²C Multiplexer
-> 5 × SG90 Servo Motors

**Working Principle**

-> Five IMU sensors capture finger movement and orientation.
-> TCA9548A enables communication with multiple IMU sensors sharing the same I²C address.
-> Arduino UNO reads and processes the sensor data.
-> Processed movement values are mapped to servo motor positions.
-> Five servo motors control the corresponding fingers of the bionic hand.

**Technologies Used**

-> Embedded C/C++
-> Arduino UNO
-> I²C Communication
-> IMU Sensor Interfacing
-> Servo Motor Control

Repository Contents

neurogrip.ino – Arduino source code.

**Application**

Assistive technology and gesture-controlled prosthetic systems.

**Note**

The source code is a reconstructed implementation. Sensor calibration, orientation mapping and servo movement require validation with the physical prototype.
