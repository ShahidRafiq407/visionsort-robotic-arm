# VisionSort Robotic Arm

A five-degree-of-freedom pick-and-place arm built by a four-person capstone team. An overhead camera helps the arm locate objects on a calibrated work surface.

![VisionSort robotic arm and overhead camera next to the calibrated work surface](assets/project.webp)

**Stage** · Team capstone prototype

## System overview

```mermaid
flowchart TD
    A["Overhead USB camera"] --> C["OpenCV object position"]
    B["ArUco work-surface calibration"] --> C["OpenCV object position"]
    C["OpenCV object position"] --> D["Work-surface coordinates over USB serial"]
    D["Work-surface coordinates over USB serial"] --> E["ESP32 and PCA9685"]
    E["ESP32 and PCA9685"] --> F["Five-DOF arm and gripper"]
```

## Project notes

- Python and OpenCV recognize object colors and map the camera view to positions on the work surface using ArUco markers.
- The computer sends position requests over USB serial to an ESP32 that drives the arm servos through a PCA9685 controller.
- The team documented the build with prototype photographs and a demonstration video.

## Pin assignments

| Board | Signal | Pin | Notes |
| --- | --- | --- | --- |
| PCA9685 | Base / waist servo | Channel 0 | Index 0. |
| PCA9685 | Shoulder servo | Channel 2 | Index 1. |
| PCA9685 | Elbow servo | Channel 4 | Index 2. |
| PCA9685 | Wrist roll servo | Channel 6 | Index 3. |
| PCA9685 | Wrist pitch servo | Channel 8 | Index 4. |
| PCA9685 | Gripper servo | Channel 10 | Index 5. |

## Setup and verification

1. Build the ESP32 firmware with the included PlatformIO configuration and verify the servo channels before driving the arm.
2. Check neutral positions and independent movement with the gripper clear. Set joint travel limits for the assembled hardware before full motion.
3. Capture the overhead camera view and calibrate against the ArUco work surface. Test target coordinates in the vision tool before sending arm commands over USB serial.

## Configuration notes

- Pin reference: src/new.cpp, SHA-256 prefix cb415f577407. Firmware uses the expression i × 2 to select the PCA9685 channels. The capstone source copy matches this revision.
- The ESP32 sketch initializes the PCA9685 with library defaults. SDA and SCL are not explicitly assigned in this revision. Firmware serial interface is 115200 baud.

## Source files

- [source/firmware/platformio.ini](source/firmware/platformio.ini)
- [source/firmware/src/main.cpp](source/firmware/src/main.cpp)
