# VisionSort Robotic Arm

A five-degree-of-freedom pick-and-place arm built by a four-person capstone team. An overhead camera helps the arm locate objects on a calibrated work surface.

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
