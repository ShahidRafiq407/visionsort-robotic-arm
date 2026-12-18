# VisionSort Robotic Arm

A five-degree-of-freedom pick-and-place arm built by a four-person capstone team. An overhead camera helps the arm locate objects on a calibrated work surface.

**Full build guide:** wiring, parts list, firmware notes and bench photos are in the [complete VisionSort Robotic Arm guide on SMB Robotics](https://smbrobotic.com/robotics-build-guides/color-sorting-robotic-arm/).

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

## Components

| Component | Use | Verified model or detail |
| --- | --- | --- |
| Overhead USB camera | Locates the object on the work surface | OpenCV capture with ArUco calibration. |
| Host computer | Runs color detection and robot-coordinate mapping | Python, OpenCV, NumPy, SciPy, and serial communication. |
| ESP32 DevKit | Receives serial commands and updates the servos | PlatformIO esp32dev target. |
| PCA9685 | Provides servo PWM | Six used channels mapped to five joints and the gripper. |
| Servo motors and gripper | Move five arm joints and open or close the tool | Six addressable outputs. Servo model is undocumented. |
| ArUco work surface | Defines calibration reference points | Four corner marker IDs in the Python code. |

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
- [source/host/.gitignore](source/host/.gitignore)
- [source/host/calibration_sliders.py](source/host/calibration_sliders.py)
- [source/host/generate_aruco.py](source/host/generate_aruco.py)
- [source/host/grid_mapper.py](source/host/grid_mapper.py)
- [source/host/requirements.txt](source/host/requirements.txt)
- [source/host/vision_sort.py](source/host/vision_sort.py)

## Release notes

- A four-person capstone prototype. Host code contains physical calibration values from the team's setup, so use fresh calibration for a different rig.
- For the Python tools, set VISIONSORT_SERIAL_PORT to the port for your own ESP32. Calibrate a different work surface and save its recorded_grid.txt before enabling arm motion.

## Project images

![VisionSort capstone arm and overhead camera next to the marked work surface.](assets/docs/arm-prototype.webp)
*VisionSort capstone arm and overhead camera next to the marked work surface.*

![VisionSort prototype gripper picking up a cube above its calibration markers.](assets/docs/gripper-in-use.webp)
*VisionSort prototype gripper picking up a cube above its calibration markers.*

![Close view of the capstone arm and its gripper in the prototype.](assets/gripper-detail.webp)
*Close view of the capstone arm and its gripper in the prototype.*

## Built by SMB Robotics

This project was built and tested by [SMB Robotics](https://smbrobotic.com/), an engineering team in Pakistan. Browse more open builds in our [ESP32 project ideas we have actually built](https://smbrobotic.com/esp32-project-ideas/). Need a custom version? See our [custom robotics services](https://smbrobotic.com/custom-robotics-services/) and [custom PCB design services](https://smbrobotic.com/custom-pcb-design-services/).
