# ESP32 Robot Controller (WiFi Web App + Dual-Core micro-ROS)

Firmware evolution for an ESP32-based autonomous/RC robot (DC drive motor with quadrature encoder, steering servo, HC-SR04 ultrasonic sensor, and status LEDs), built for both standalone phone tuning (`v2`) and Jetson ROS 2 autonomy (`v3`).

---

## Live Demo & Web App (`v2`)

![ESP32 robot test demo](esp32_robot_controller_v2/assets/demo.webp)

[Full MP4 test recording](esp32_robot_controller_v2/assets/test-vid.mp4)

| RC Transmitter (`RC` Tab) | Drive & Distance (`Drive` Tab) | Live PID Response (`Tune PID` Tab) |
|---|---|---|
| ![Phone RC transmitter UI](esp32_robot_controller_v2/assets/webapp-rc.jpg) | ![Drive and distance controls UI](esp32_robot_controller_v2/assets/webapp-drive.jpg) | ![Live PID speed response chart](esp32_robot_controller_v2/assets/webapp-pid-chart.jpg) |

---

## Firmware Architecture (Two-Stage Workflow)

| Folder | Role | What It Does | Documentation |
|---|---|---|---|
| `esp32_robot_controller_v2/` | **Testing, Debugging & Calibration Model** | Standalone WiFi + phone web app (`RC`, `Drive`, `Tune PID` tabs) for live Target vs. Actual RPM plotting, direct hardware PWM, feedforward + conditional-integration PI tuning (`155.0 / 0.232 / 1.8 / 3.0`), wheel distance calibration (`CM_PER_DEGREE = 0.026907f`), steering polarity (`90 - step * 10`), and kinematic `sqrt` deceleration braking | [v2 README](esp32_robot_controller_v2/README.md) |
| `esp32_robot_controller_v3/` | **Final Production Firmware (Jetson / ROS 2)** | Dual-core FreeRTOS micro-ROS controller using the tuned v2 constants: Core 1 runs the deterministic 500 Hz motor/encoder/ultrasonic control loop while Core 0 handles serial micro-ROS (`RELIABLE` command QoS, `BEST_EFFORT` telemetry, 8-slot cross-core command queue) and mode-aware two-zone ultrasonic safety (`u 20` cruising, `u 6` / `u 0` tight parking) | [v3 README](esp32_robot_controller_v3/README.md) |

---

## Shared Hardware Pinout

| Component | GPIO Pin | Notes |
|---|---|---|
| Buzzer | `14` | Digital output |
| Right / Left / Front LEDs | `32` / `33` / `4` | Digital outputs |
| Steering Servo | `25` | `ESP32Servo` (timers `1..3`, 50 Hz, 1000-2000 us) |
| Motor ENA / IN1 / IN2 | `21` / `19` / `18` | LEDC ch `0` (5 kHz, 8-bit) + H-bridge direction |
| Encoder A / B | `22` / `23` | `INPUT_PULLUP`, 4x quadrature ISRs (`1802` ticks/rev) |
| Ultrasonic TRIG / ECHO | `27` / `26` | Non-blocking 60 ms ping with interrupt echo capture |

---

## Quick Start

- **Standalone phone control & PID tuning (`v2`)**: follow [esp32_robot_controller_v2/README.md](esp32_robot_controller_v2/README.md) (copy `secrets.example.h` to `secrets.h` or connect via SoftAP `ESP32-Robot` at `192.168.4.1`).
- **Jetson ROS 2 / micro-ROS deployment (`v3`)**: follow [esp32_robot_controller_v3/README.md](esp32_robot_controller_v3/README.md) for `micro_ros_agent` serial setup, QoS compatibility rules, and the `rclpy` bridge example.
