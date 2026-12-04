# ESP32 WiFi Robot Controller (v2)

Standalone WiFi + HTTP web-app firmware for the ESP32 robot, replacing the micro-ROS serial agent loop with a phone-first RC controller and live PID tuning dashboard.

## Demo & Web App Preview

![ESP32 WiFi robot test demo](assets/demo.webp)

[Full MP4 test recording](assets/test-vid.mp4)

| RC Transmitter (`RC` Tab) | Drive & Distance (`Drive` Tab) | Live PID Response (`Tune PID` Tab) |
|---|---|---|
| ![Phone RC transmitter UI](assets/webapp-rc.jpg) | ![Drive and distance controls UI](assets/webapp-drive.jpg) | ![Live PID speed response chart](assets/webapp-pid-chart.jpg) |

## Quick Start & Setup

1. **Configure WiFi (optional):** copy `secrets.example.h` to `secrets.h` and set your `WIFI_SSID` and `WIFI_PASS` (`secrets.h` is ignored by `.gitignore` so credentials stay local). If `secrets.h` is omitted or your router is unreachable within 10 s, the ESP32 starts a SoftAP hotspot (`SSID`: `ESP32-Robot`, `PASS`: `robot1234`, URL: `http://192.168.4.1`).
2. **Arduino Libraries:** install `ESP32Servo` (`WiFi`, `WebServer`, and `ESPmDNS` are included with the ESP32 Arduino core; supports both Core 2.x and 3.x LEDC APIs).
3. **Flash & Connect:** open `esp32_robot_controller_v2.ino` in Arduino IDE, flash to the ESP32, check Serial Monitor (`115200` baud) for the IP address, and open `http://esp32-robot.local` (or the printed IP) on your phone.

## 1. File Map

| File | Purpose |
|---|---|
| `esp32_robot_controller_v2.ino` | WiFi/mDNS setup, HTTP API server, hardware PWM, encoder ISRs, speed PI+feedforward loop, position control, and dynamic braking |
| `ultrasonic_safety.h` | Self-contained non-blocking HC-SR04 trigger/echo driver with `portMUX_TYPE` ISR protection and `20 cm` / `23 cm` hysteresis |
| `web_ui.h` | `PROGMEM` single-page mobile web app (`INDEX_HTML`) with `RC`, `Drive`, and `Tune PID` tabs and a live RPM response chart |
| `secrets.example.h` | Template for local WiFi credentials (`copy to secrets.h`; `secrets.h` is git-ignored) |
| `assets/` | Recorded robot test clip (`demo.webp`, `test-vid.mp4`) and phone UI screenshots |

---

## 2. Hardware Pinout

| Component | GPIO Pin | Configuration |
|---|---|---|
| Buzzer | `14` | Digital output, initialized `LOW` |
| Right LED | `32` | Digital output |
| Left LED | `33` | Digital output |
| Front LED | `4` | Digital output |
| Steering Servo | `25` | `ESP32Servo` on timers `1..3`, 50 Hz, 1000-2000 us pulse (`90 - step * 10` deg) |
| Motor ENA (PWM) | `21` | LEDC channel `0`, 5 kHz, 8-bit (`0..255`), supports ESP32 Arduino Core 2.x and 3.x |
| Motor IN1 | `19` | H-bridge direction output |
| Motor IN2 | `18` | H-bridge direction output |
| Encoder Channel A | `22` | `INPUT_PULLUP`, `CHANGE` interrupt |
| Encoder Channel B | `23` | `INPUT_PULLUP`, `CHANGE` interrupt |
| Ultrasonic TRIG | `27` | Digital output (10 us trigger pulse) |
| Ultrasonic ECHO | `26` | Digital input, `CHANGE` interrupt |

---

## 3. Main Loop Execution Order

`loop()` never uses blocking delays (no `pulseIn()` and no serial agent pings):

1. `server.handleClient()`: processes incoming HTTP requests from the phone/laptop.
2. `updateUltrasonic()`: triggers an HC-SR04 ping every `60 ms` and evaluates completed echoes or `30 ms` timeouts non-blockingly.
3. **WiFi client failsafe (`3000 ms`)**: if the motor is active (`control_mode != MODE_STOPPED`) and no HTTP request arrives for `3000 ms` (phone closed browser or lost WiFi), `stopMotor(true)` stops and brakes the motor automatically.
4. **20 ms control tick (`PID_INTERVAL_MS = 20`)**:
   - Computes actual elapsed `dt_sec` (clamped to `0.005..0.2 s`).
   - Calls `measureSpeed()` to update `current_rpm`.
   - If `safety_enabled && isObstacleBlocked() && isForwardMotionRequested()`, clears `speed_integral` and `speed_target` and triggers the brake (reverse commands remain allowed).
   - Otherwise executes the active mode (`MODE_RAW_PWM`, `MODE_SPEED_PID`, or `MODE_POSITION`).
5. `updateBrake()`: releases the 150 ms electromagnetic brake using wrap-safe `millis() - brake_start_ms >= 150`.

---

## 4. Motor Control & PID Internals

### Direct Hardware PWM & Dynamic Brake
- `setMotorPWM(pwm)` writes hardware duty `0..255` directly to the H-bridge without a `MIN_PWM` jump remap (`0` coasts with `IN1=LOW, IN2=LOW`, positive drives forward, negative drives reverse).
- `triggerBrake()` shorts the motor terminals (`IN1=HIGH, IN2=HIGH`, duty `255`) for `150 ms` (`BRAKE_DURATION_MS`) when stopping or reaching a position target. Driving commands clear `is_braking` immediately.

### Quadrature Encoder & Speed Measurement
- `encoderISR_A()` and `encoderISR_B()` perform 4x quadrature decoding (`TICKS_PER_REV = 1802`) inside `portENTER_CRITICAL_ISR(&encoder_mux)`.
- `measureSpeed()` reads the tick delta over measured `dt_us` (in microseconds) and applies an Exponential Moving Average filter:
  `current_rpm = cfg.ema_alpha * raw_rpm + (1.0f - cfg.ema_alpha) * current_rpm`

### Feedforward + PI Speed Controller
- `speed_target` ramps smoothly toward `speed_desired` (clamped to `[-600, 600]` RPM via `MAX_PID_RPM`) at `cfg.accel_rpm_per_sec * dt_sec`.
- Baseline power comes from linear feedforward:
  `feedforward = dir * (cfg.pwm_min_run + cfg.kf * fabsf(speed_target))`
- Proportional + Integral terms add fine correction around the feedforward operating point:
  `raw_output = feedforward + cfg.kp * error + cfg.ki * speed_integral`
- **Directional clamping**: output is clamped to `[0, 255]` when `speed_target >= 0` and `[-255, 0]` when `speed_target < 0` so deceleration never flips H-bridge polarity.
- **Conditional integration anti-windup**: `speed_integral` is only updated when the controller is not pushing deeper into saturation (`raw_output > max_out && error > 0` or `raw_output < min_out && error < 0`), and the integral contribution `ki * speed_integral` is capped at `120.0f` PWM units.

### Control Modes & Steering
- `MODE_STOPPED (0)`: motor stopped.
- `MODE_RAW_PWM (1)`: open-loop hardware PWM (`-255..255`) for calibration and stall testing.
- `MODE_SPEED_PID (2)`: closed-loop RPM tracking up to `600 RPM`. Calling `startSpeedMode()` never fires the brake when updating speed on the fly.
- `MODE_POSITION (3)`: resets `encoder_ticks`, converts `cm` to ticks using `CM_PER_DEGREE = 0.026907f`, follows a speed-adaptive kinematic deceleration curve (`sqrt(2 * decel_rate * remaining_rev)`) down to `MIN_APPROACH_RPM (25 RPM)`, and stops immediately with a 150 ms brake (checked every loop iteration) as soon as `remaining <= POSITION_TOLERANCE_TICKS (30)` without reversing to hunt.
- **Steering Servo (`applyServoStep`)**: accepts `-6..+6` and writes `90 - step * 10` degrees (`-6` = `150 deg` Left, `0` = `90 deg` Center, `+6` = `30 deg` Right) to match the physical steering linkage.

### Tuned Baseline Config (Recorded Reference)
These are the values found during floor/wheel tuning (formatted as valid C++ floats for `esp32_robot_controller_v2.ino` lines 49-56):

```cpp
PidConfig cfg = {
  155.0f, // pwm_min_run
  0.232f, // kf
  1.8f,   // kp
  3.0f,   // ki
  0.55f,  // ema_alpha
  400.0f  // accel_rpm_per_sec
};
```

---

## 5. Ultrasonic Safety Layer (`ultrasonic_safety.h`)

- **ISR Safety**: `ultrasonicEchoISR()` captures `echo_start_us` / `echo_end_us` and sets `echo_ready` inside `portENTER_CRITICAL_ISR(&ultrasonic_mux)`. `updateUltrasonic()` atomically reads and clears `echo_ready` inside `portENTER_CRITICAL(&ultrasonic_mux)`.
- **Timing**: triggers every `60 ms` (`ULTRASONIC_INTERVAL_MS`), times out after `30 ms` (`ULTRASONIC_TIMEOUT_MS`), and clamps valid distances to `2..400 cm` (`-1` on timeout/invalid).
- **Hysteresis**: blocks when `distance < 20 cm` (`OBSTACLE_STOP_CM`). Clears after `2` consecutive readings `>= 23 cm` (`OBSTACLE_RESUME_CM`) or `3` consecutive `-1` timeouts (guarding against single-cycle acoustic deflection).
- **Behavior**: `safety_enabled` boots `false` so motor tuning is unobstructed. When enabled, only forward motion is blocked; reversing away from an obstacle is always allowed.

---

## 6. WiFi, mDNS & HTTP API

### Network Connection
- Connects to `WIFI_SSID` / `WIFI_PASS` in `WIFI_STA` mode for up to 10 seconds and advertises `http://esp32-robot.local` via mDNS (`MDNS_HOST = "esp32-robot"`).
- If router connection fails within 10 seconds, falls back to SoftAP mode (`SSID`: `ESP32-Robot`, `PASS`: `robot1234`, IP: `192.168.4.1`).

### Endpoints (Port 80)

| Method & Path | Parameters | Behavior |
|---|---|---|
| `GET /` | None | Serves `INDEX_HTML` from `PROGMEM` |
| `GET /api/status` | None | Returns JSON telemetry (`rpm`, `target`, `desired`, `pwm`, `ticks`, `dist`, `blocked`, `mode`, `servo`, `leftLed`, `rightLed`, `frontLed`, `safety`) and active `cfg` gains |
| `POST /api/cmd` | `type=stop` | Stops and brakes motor |
| `POST /api/cmd` | `type=reset` | Coasts motor and zeroes `encoder_ticks` |
| `POST /api/cmd` | `type=speed&rpm=<float>` | Starts/updates `MODE_SPEED_PID` (`-600..600`) |
| `POST /api/cmd` | `type=pwm&val=<int>` | Starts `MODE_RAW_PWM` (`-255..255`) |
| `POST /api/cmd` | `type=move&cm=<float>&rpm=<float>` | Starts `MODE_POSITION` move |
| `POST /api/cmd` | `type=servo&angle=<int>` | Sets steering step (`-6..6`) |
| `POST /api/cmd` | `type=led&which=<left\|right\|front>&on=<0\|1>` | Toggles an LED |
| `POST /api/cmd` | `type=safety&en=<0\|1>` | Enables or disables ultrasonic forward safety |
| `POST /api/tune` | Optional: `minPwm`, `kf`, `kp`, `ki`, `alpha`, `accel` | Updates live `PidConfig` values within safe bounds and returns status JSON |

---

## 7. Phone Web App (`web_ui.h`)

- **Sticky Header & Telemetry Strip**: always-reachable red `STOP` button, online/offline indicator, and `150 ms` polled `RPM`, `Target`, `PWM`, `Dist cm`, and `Ticks` readouts (with a single in-flight request guard).
- **RC Tab (Default)**: dual-thumb multi-touch Pointer Events sticks (`touch-action: none` + `setPointerCapture`) so throttle and steering work simultaneously. Includes `200 / 400 / 600 RPM` speed limits and a `Spring Return Throttle` toggle (steering always centers on release).
- **Drive Tab**: standard sliders and quick presets for `PID Speed` (`-600..600 RPM`) or `Raw PWM` (`-255..255`), steering buttons, `Move Distance (cm)`, encoder reset, LED toggles, and the `Obstacle Safety` switch.
- **Tune PID Tab**: live `<canvas>` chart plotting dashed amber `Target` vs. solid blue `Actual` RPM, step-test buttons (`PWM 120`, `PWM 200`, `150 RPM`, `350 RPM`, `STOP`), live gain inputs, and `Copy C++ Config`.
