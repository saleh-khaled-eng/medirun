# MediRun: Smart Hospital Delivery Car

A small robot car that carries a box along a corridor, finds the right door with its own camera and stops there. All decisions run on the ESP32, with no cloud at run time.

![MediRun car](docs/car.jpg)

**Demo video:** https://youtu.be/HagTkJxsstw

## How it works

1. The nurse puts an item in the box and picks a destination (circle, square or triangle) on an infrared remote or the car's web dashboard.
2. The car follows a black line with a 100 Hz PID controller. A short cross bar on the line marks each door.
3. At a door it stops, turns the camera right and then left, and runs an image classifier on the door sign.
4. A score of 80 % or more means the door is found (green lights and a melody). Otherwise it drives on.
5. It pauses for obstacles closer than 20 cm and returns to the end of the line on command.

![Software architecture](docs/architecture.jpg)

## Hardware

- Freenove 4WD Car Kit for ESP32 (FNK0053): ESP32-WROVER, OV2640 camera, PCA9685, PCF8574, 12 WS2812 LEDs
- 3-channel infrared line tracker, HC-SR04 ultrasonic sensor, IR receiver
- Sony IR remote (SIRC 15-bit), 2 x 18650 cells

## Tech stack

ESP32, C++ (Arduino core), FreeRTOS (7 tasks on 2 cores), PID control, Edge Impulse, MobileNetV2 0.35 (int8), Wi-Fi web dashboard

## Results

| Measurement | Value |
|---|---|
| Model accuracy, validation / test | 97.2 % / 93.0 % (223 images) |
| Inference time on the car | about 1.5 s per picture |
| Model memory | 160 KB RAM, 537 KB flash |
| Control loop | 10 ms |
| Functional tests | 10 of 10 passed |

Known limits: the 180 degree turn sometimes slips on smooth tiles, and "circle" against "nothing" is the weakest pair (87-89 % on test).

## Build

1. Install Arduino IDE 2.x with the esp32 board package and the *Freenove WS2812 Lib for ESP32* library.
2. **The trained model is not in this repo.** Train a 4-class image model (circle, square, triangle, nothing) in Edge Impulse, export it as an Arduino library and add the ZIP. The sketch includes `MediRun_inferencing.h`: name your Edge Impulse project "MediRun", or change that name in `Car_Logic.ino` and `car_types.h` to match your export.
3. Copy `Car_Logic/secrets.example.h` to `Car_Logic/secrets.h` and set the Wi-Fi name and password of the car.
4. Select **ESP32 Wrover Module**, partition **Huge APP**, PSRAM enabled, then upload.
5. Join the car's Wi-Fi and open http://192.168.4.1. Press **0** first to start.

## Team

Course project by a team of two, KFUPM, 2026. Built by Saleh Khaled with a teammate.
