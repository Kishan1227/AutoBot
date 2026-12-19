# 🤖 DR. STREET - Red Line Following Robot

DR. STREET is an autonomous and manually controlled robot
powered by Raspberry Pi 4 and ESP32. It uses computer vision
and HSV colour detection to follow continuous and dashed red
lines, navigate curves, and perform precise directional turns.

## ✨ Features

- Real-time red line detection using OpenCV.
- Continuous and dashed line tracking.
- Smooth curves and sharp 90-degree turns.
- Automatic steering correction.
- Dust and visual noise filtering.
- Manual and autonomous driving modes.
- Continuous hold-to-drive keyboard controls.
- In-place rotation and combined-key steering.
- UART communication between Raspberry Pi and ESP32.
- Optional camera display and headless operation.
- Motor safety watchdog.

## 🎮 Manual Controls

| Key | Function |
|-----|----------|
| W | Move forward |
| S | Move backward |
| A | Rotate left in place |
| D | Rotate right in place |
| W + A | Forward left curve |
| W + D | Forward right curve |
| S + A | Reverse left curve |
| S + D | Reverse right curve |
| R | Manual mode |
| T | Automatic tracking mode |
| Space | Stop |
| Q | Exit program |

## 🛠️ Hardware Used

- Raspberry Pi 4
- ESP32
- HP 320 FHD Webcam
- Motor Driver
- Four DC Geared Motors
- Four-Wheel Robotic Chassis

## 💻 Technologies Used

- Python
- Arduino C++
- OpenCV
- NumPy
- HSV Colour Detection
- PWM Motor Control
- UART Serial Communication

## 🎯 Project Objective

To develop an intelligent mobile robot capable of autonomous
navigation and precise manual control using computer
vision, embedded systems, and robotics automation.
