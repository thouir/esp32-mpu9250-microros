# MPU9250 IMU with Micro-ROS on ESP32
This project implements a ROS 2 node on ESP32 that reads data from an MPU9250 IMU (accelerometer and gyroscope), applies Kalman filtering, and publishes the filtered IMU data via Micro-ROS.

## Features

   - Reads 6-DOF data from the MPU9250 (accelerometer and gyroscope)

   - Computes orientation using sensor fusion (output as quaternions)

    -Determines direction based on pitch/roll analysis (e.g., turn, tilt)

    -Publishes three ROS 2 topics:

        */imu/filtered – sensor_msgs/Imu with filtered accel & gyro

        */imu/orientation – geometry_msgs/Quaternion representing orientation

       */imu/direction – std_msgs/String describing movement direction
## Hardware Requirements

- ESP32 development board
- MPU9250 IMU module (GY-91)

## Wiring Diagram

| MPU9250 Pin | ESP32 Pin |
|-------------|----------|
| VCC         | 3.3V     |
| GND         | GND      |
| SCL         | GPIO 22  |
| SDA         | GPIO 21  |

## Software Requirements
    -ESP-IDF (v5.4)

    -Micro-ROS (for ESP32)

    -ROS 2 (Humble)

    -Python 3.10.12 

## Environment Setup
#### Build with Docker Container

build this example application using the official Micro-ROS Docker image. Just run the following command from the root of the project directory:

    docker run -it --rm --user espidf --volume="/etc/timezone:/etc/timezone:ro"   -v $(pwd):/micro_ros_espidf_component -v /dev:/dev --privileged   --workdir /micro_ros_espidf_component microros/esp-idf-microros:latest /bin/bash




This command opens a Docker shell with all the dependencies pre-installed. From there, you can build and flash the ESP32 project using regular ESP-IDF tools (idf.py build, idf.py flash, etc.).

## Micro-ROS Agent (Serial Transport)
This project uses serial transport to communicate between ESP32 and the ROS 2 host.

To launch the micro-ROS Agent, run the following command :
    docker run -it --rm -v /dev:/dev --privileged --net=host microros/micro-ros-agent:humble serial --dev /dev/ttyUSB0 -v6
