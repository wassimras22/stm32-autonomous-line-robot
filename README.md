# STM32F4 Autonomous Line-Following & Reverse-Parking Robot

Bare-metal C firmware (CMSIS, no HAL) for an STM32F4 robot that tracks a line course, aligns itself across an unlined gap, scans an ultrasonic corridor, and reverse-parks into a triangular bay.


https://github.com/user-attachments/assets/a195fbe4-fc03-4abe-aa4c-9fead105297f


## Features

* **Line Tracking & Corners:** 100 Hz split-gain PD controller reading a 5-channel analog IR array (`ADC3`), with dedicated handling for 90° turns and cross-intersections.
* **Closed-Loop Odometry:** Decodes Parallax Feedback 360° servo PWM feedback via `TIM1` input capture to match left/right wheel RPM and synchronize straight-line travel and turns.
* **Gap Alignment:** Reverses onto the trailing tape edge at an unlined gap, calculates heading error, and pivots parallel before crossing.
* **Ultrasonic Gate & Reverse Park:** Squares up on the End T-bar, sweeps an HC-SR04 ultrasonic sensor (`TIM2` / `TIM3`) to pick the open lane, spins 180°, and reverses into the parking bay.
* **Stopwatch:** 4-digit 7-segment display multiplexed at 1 kHz (`TIM5`).

## Controls

* **UP:** Start full autonomous run and stopwatch
* **DOWN:** Run End T-bar ultrasonic scan and parking test directly
* **CENTER:** Emergency stop / reset to idle

## Project Structure

```text
├── include/
│   ├── SysClock180MHz.h
│   ├── robot_hw.h
│   ├── servo.h
│   └── ssd.h
├── src/
│   ├── SysClock180MHz.c
│   ├── main.c
│   ├── robot_hw.c
│   ├── servo.c
│   └── ssd.c
├── platformio.ini
└── README.md
