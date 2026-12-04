# ESP32 Dual-Core micro-ROS Robot Controller (v3)

Production competition firmware combining the tuned motor, PID, steering, and distance calibration from `v2` with a dual-core FreeRTOS split, reliable serial command delivery, and mode-aware two-zone ultrasonic safety.

---

## 1. Dual-Core Architecture & Thread Safety

| Core | Task | Priority | Responsibility |
|---|---|---|---|
| **Core 1** | `controlTask` | `2` (500 Hz tick) | Motor PWM, encoder ISRs, ultrasonic ISRs, 20 ms speed PI+feedforward, kinematic position braking, and two-zone obstacle creep/stop |
| **Core 0** | `microRosTask` | `1` | micro-ROS serial transport, executor spin (`5 ms`), callbacks (`LEDs`, `/servo`, `/motor_cmd`), telemetry publishing, and idle-only agent health pings |

### Cross-Core Communication (`shared_mux`)
- **8-slot command queue (`cmd_queue`)**: Core 0 parses incoming `/motor_cmd` strings and pushes `MotorCmd` items; Core 1 drains the entire queue every `2 ms` tick (`vTaskDelayUntil`) so commands are processed in order without blocking ROS callbacks.
- **Atomic telemetry snapshot (`shared_telemetry`)**: Core 1 publishes `motor_status`, `ultrasonic_cm`, and `ultrasonic_seq` under `portENTER_CRITICAL(&shared_mux)`; Core 0 reads snapshots to publish `/motor_status` and `/ultrasonic`.

---

## 2. Jetson & micro-ROS Agent Setup

### Serial Transport & Device Permissions
`esp32_robot_controller_v3.ino` uses `set_microros_transports()` over `UART0` at `115200` baud.

1. Find the ESP32 serial device on the Jetson:
   ```bash
   ls /dev/ttyUSB* /dev/ttyACM*
   ```
2. Grant serial access once (log out and back in after running):
   ```bash
   sudo usermod -aG dialout $USER
   ```
3. Start the micro-ROS agent on the Jetson:
   ```bash
   ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200
   ```
4. **Optional persistent device name**: if `/dev/ttyUSB0` swaps with `/dev/ttyUSB1` across reboots, create a udev rule (`/etc/udev/rules.d/99-esp32.rules`) matching your USB-UART chip's `idVendor`/`idProduct`/`serial` so it always mounts as `/dev/esp32_robot`.

### Critical Environment Rules
- **`ROS_DOMAIN_ID`**: micro-ROS defaults to domain `0`. Keep `ROS_DOMAIN_ID=0` (or unset) on all Jetson terminals and launch files, or configure the same domain ID in the micro-ROS agent/firmware.
- **`RMW_IMPLEMENTATION`**: keep the Jetson nodes and the `micro_ros_agent` container/process on the same ROS 2 distro and RMW middleware (default Fast DDS or CycloneDDS) so DDS discovery works across nodes.
- **Never call `Serial.print()` or `Serial.println()` in ESP32 code**: `UART0` carries the binary XRCE-DDS packet stream. Any debug text printed to `Serial` corrupts micro-ROS frames and triggers disconnects.

---

## 3. ROS 2 Topics & QoS Compatibility Matrix

Node name: `ESP32_Robot_Node`

| Topic | Direction (ESP32) | Message Type | ESP32 QoS | Required Jetson QoS | Rate / Behavior |
|---|---|---|---|---|---|
| `LEDs` | Sub | `std_msgs/msg/Int8` | `RELIABLE` (`USE_RELIABLE_CMD_QOS 1`) | `RELIABLE` (default) | `0`: both off, `1`: left, `2`: right, `3`: both, `4`: front on, `5`: front off |
| `/servo` | Sub | `std_msgs/msg/Int8` | `RELIABLE` (`USE_RELIABLE_CMD_QOS 1`) | `RELIABLE` (default) | `-6..+6` (`90 - step * 10` deg: `-6` = `150` Left, `+6` = `30` Right) |
| `/motor_cmd` | Sub | `std_msgs/msg/String` | `RELIABLE` (`USE_RELIABLE_CMD_QOS 1`) | `RELIABLE` (default) | Max 63 chars (`MOTOR_MSG_BUF_SIZE 64`) |
| `/motor_status` | Pub | `std_msgs/msg/Int8` | `BEST_EFFORT` | **`BEST_EFFORT`** | `0`: IDLE/DONE, `1`: RUNNING, `2`: OBSTACLE_HOLD (on change + 5 Hz heartbeat) |
| `/ultrasonic` | Pub | `std_msgs/msg/Int16` | `BEST_EFFORT` | **`BEST_EFFORT`** | Distance in cm (`2..400`, `-1` on timeout), published once per 60 ms reading (~16.6 Hz) |

### QoS Rules (Must Match on Jetson)
In DDS / ROS 2, a `RELIABLE` subscriber **will not connect** to a `BEST_EFFORT` publisher, and a `RELIABLE` subscriber **will not receive messages** from a `BEST_EFFORT` publisher (and vice versa when a `RELIABLE` Jetson subscriber listens to a `BEST_EFFORT` ESP32 publisher):
- **Commands (`LEDs`, `/servo`, `/motor_cmd`)**: ESP32 uses `rclc_subscription_init_default` (`RELIABLE`) when `USE_RELIABLE_CMD_QOS` is `1` so serial micro-ROS retries dropped command frames. Standard Jetson `create_publisher(...)` calls default to `RELIABLE`, so they match automatically. If a Jetson node explicitly uses `BEST_EFFORT`, switch that node to `RELIABLE` or set `#define USE_RELIABLE_CMD_QOS 0` in `esp32_robot_controller_v3.ino`.
- **Telemetry (`/motor_status`, `/ultrasonic`)**: ESP32 uses `rclc_publisher_init_best_effort` (`BEST_EFFORT`) so publishing never stalls the agent link. **Every Jetson subscriber and `ros2 topic echo` reading `/motor_status` or `/ultrasonic` MUST pass `BEST_EFFORT`** (for example `qos_profile_sensor_data`), otherwise you will receive zero messages.
- **Topic naming (`LEDs`)**: registered as `"LEDs"` without a leading slash, which resolves to `/LEDs` in the default global namespace.
- **String buffer cap**: `motor_msg` uses a static 64-byte buffer (`MOTOR_MSG_BUF_SIZE = 64`), so keep `/motor_cmd` strings under 63 bytes.

---

## 4. `/motor_cmd` Protocol & Mode-Aware Two-Zone Ultrasonic Safety

| Command | Example | Action |
|---|---|---|
| `s <rpm>` | `s 180` | Closed-loop PID speed (`-600..600 RPM`, `s 0` stops with brake) |
| `m <deg> [rpm]` | `m 360 120` | Move wheel degrees (default `60 RPM`) with kinematic deceleration |
| `c <cm> [rpm]` | `c 100 160` | Move centimeters (default `60 RPM`) with kinematic deceleration |
| `p <pwm>` | `p 160` | Open-loop raw hardware PWM (`-255..255`, `p 0` stops with brake) |
| `u <cm>` | `u 6` | Set ultrasonic forward stop threshold in cm (`0` disables override; `1..150` active; default `20`) |
| `x` | `x` | Stop immediately with 150 ms dynamic brake |
| `r` | `r` | Coast motor and reset encoder ticks to `0` |

### Competition Driving vs. Parking Between Two Cars
1. **Track cruising (`u 20`, boot default)**:
   - Inside `20..35 cm` (`safety_stop_cm + CREEP_ZONE_EXTRA_CM`), forward RPM is smoothly capped down toward `40 RPM` (`CREEP_MIN_RPM`) to prevent braking slide.
   - Below `20 cm`, Core 1 applies the 150 ms dynamic brake, sets `/motor_status = 2` (`OBSTACLE_HOLD`), and preserves `position_target` so any paused distance move finishes its remaining ticks once clear.
2. **Tight parking (`u 6` or `u 0`)**:
   - Send `u 6` for a tight `6 cm` bumper guard, or `u 0` to turn local ESP32 stopping off completely while `/ultrasonic` keeps streaming live front clearance to the Jetson.
3. **Reverse always works**:
   - Reverse commands (`s -60`, `c -20 60`) are never blocked even when `OBSTACLE_HOLD` is active.

---

## 5. Jetson Python (`rclpy`) Example

```python
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from std_msgs.msg import Int8, Int16, String


class RobotBridge(Node):
    def __init__(self):
        super().__init__('jetson_robot_bridge')

        cmd_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        telemetry_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )

        self.cmd_pub = self.create_publisher(String, '/motor_cmd', cmd_qos)
        self.servo_pub = self.create_publisher(Int8, '/servo', cmd_qos)
        self.led_pub = self.create_publisher(Int8, '/LEDs', cmd_qos)

        self.status_sub = self.create_subscription(
            Int8, '/motor_status', self.on_status, telemetry_qos
        )
        self.ultra_sub = self.create_subscription(
            Int16, '/ultrasonic', self.on_ultrasonic, telemetry_qos
        )

        self.motor_status = 0
        self.front_cm = -1

    def on_status(self, msg: Int8):
        self.motor_status = msg.data  # 0=IDLE, 1=RUNNING, 2=OBSTACLE_HOLD

    def on_ultrasonic(self, msg: Int16):
        self.front_cm = msg.data  # 2..400 cm, -1=timeout

    def send_cmd(self, text: str):
        self.cmd_pub.publish(String(data=text))

    def steer(self, step: int):
        # -6 (left) to +6 (right)
        self.servo_pub.publish(Int8(data=max(-6, min(6, step))))

    def enter_parking_mode(self):
        self.send_cmd('u 6')      # tight 6 cm guard while parking
        self.steer(-4)
        self.send_cmd('c 30 60')  # creep 30 cm into slot

    def exit_parking_mode(self):
        self.send_cmd('u 20')     # restore 20 cm cruising safety
```

---

## 6. micro-ROS Connection Lifecycle & Failsafes

Core 0 runs a 4-state connection loop so the ESP32 never hangs if the Jetson restarts `micro_ros_agent` or unplugs USB:

1. **`WAITING_AGENT`**: pings every `50 ms` (`rmw_uros_ping_agent(100, 1)`) until the agent responds.
2. **`AGENT_AVAILABLE`**: calls `createEntities()` (zero-initializes handles and cleans up partially created entities if any step fails).
3. **`AGENT_CONNECTED`**:
   - Calls `rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5))` (`5 ms` wait) to drain incoming commands immediately.
   - Publishes `/motor_status` on every state change or at `5 Hz` (`200 ms`), and `/ultrasonic` whenever a new 60 ms reading completes.
   - Runs a lightweight health ping (`rmw_uros_ping_agent(50, 1)`) every `2000 ms` **only if no ROS message arrived within the last `2000 ms`**. After `3` consecutive failures (~`6 s` of dead link), transitions to `AGENT_DISCONNECTED`.
   - Yields `1 ms` (`vTaskDelay(pdMS_TO_TICKS(1))`) every cycle so Core 0 never trips the task watchdog.
4. **`AGENT_DISCONNECTED`**: calls `destroyEntities()`, enqueues `CMD_DISCONNECT_STOP` to Core 1 (150 ms brake + resets obstacle hold), centers `/servo` to `90 deg`, and returns to `WAITING_AGENT`. Restarting the agent on the Jetson reconnects automatically without resetting the ESP32.

---

## 7. Jetson CLI Verification & Troubleshooting

### Quick CLI Checks
```bash
# Confirm node and topics are visible
ros2 node list
ros2 topic list

# Inspect QoS endpoints on both sides
ros2 topic info -v /motor_cmd
ros2 topic info -v /motor_status

# Echo telemetry using matching BEST_EFFORT QoS
ros2 topic echo --qos-reliability best_effort /motor_status
ros2 topic echo --qos-reliability best_effort /ultrasonic

# Test actuators and safety threshold
ros2 topic pub --once /servo std_msgs/msg/Int8 "{data: -4}"
ros2 topic pub --once /LEDs std_msgs/msg/Int8 "{data: 3}"
ros2 topic pub --once /motor_cmd std_msgs/msg/String "{data: 'u 6'}"
ros2 topic pub --once /motor_cmd std_msgs/msg/String "{data: 'c 50 120'}"
ros2 topic pub --once /motor_cmd std_msgs/msg/String "{data: 'x'}"
```

### Troubleshooting

| Symptom | Likely Cause | Fix |
|---|---|---|
| Agent opens serial port but `ESP32_Robot_Node` never appears | Wrong device path, missing `dialout` group, or `Serial.print()` added to sketch | Verify port (`ls /dev/ttyUSB*`), run `usermod -aG dialout $USER`, press ESP32 EN/reset, remove any `Serial.print` |
| Topics exist in `ros2 topic list`, but `/motor_status` or `/ultrasonic` shows nothing | Jetson subscriber or `ros2 topic echo` uses default `RELIABLE` QoS | Subscribe with `ReliabilityPolicy.BEST_EFFORT` (or `--qos-reliability best_effort`) |
| Commands sent to `/motor_cmd` do not move the robot | `ROS_DOMAIN_ID` mismatch, or Jetson publisher uses `BEST_EFFORT` against ESP32 `RELIABLE` | Match `ROS_DOMAIN_ID=0`, use `RELIABLE` publisher on Jetson (or set `USE_RELIABLE_CMD_QOS 0`) |
| Robot stops early while parking between cars | Default `20 cm` ultrasonic safety still active | Send `u 6` or `u 0` on `/motor_cmd` before entering the parking slot |
| Steering turns the opposite direction | Linkage polarity | Already inverted in v3 (`90 - step * 10`); `-6` is Left (`150 deg`), `+6` is Right (`30 deg`) |

---

## 8. Hardware Pinout & Tuned Constants

| Component | GPIO Pin | Configuration |
|---|---|---|
| Buzzer | `14` | Output (`LOW`) |
| Right LED | `32` | Output |
| Left LED | `33` | Output |
| Front LED | `4` | Output |
| Steering Servo | `25` | `ESP32Servo`, timers `1..3`, 50 Hz, 1000-2000 us |
| Motor ENA (PWM) | `21` | LEDC channel `0`, 5 kHz, 8-bit (`0..255`, Core 2.x and 3.x supported) |
| Motor IN1 / IN2 | `19`, `18` | H-bridge direction |
| Encoder A / B | `22`, `23` | `INPUT_PULLUP`, 4x quadrature ISRs (`1802` ticks/rev) |
| Ultrasonic TRIG / ECHO | `27`, `26` | Non-blocking 60 ms ping, `portMUX_TYPE` ISR capture |

### Tuned Motion Defaults (Carried from v2)
- `CM_PER_DEGREE = 0.026907f`, `MAX_PID_RPM = 600.0f`, `POSITION_TOLERANCE_TICKS = 30`, `MIN_APPROACH_RPM = 25.0f`
- `PidConfig`: `pwm_min_run = 155.0f`, `kf = 0.232f`, `kp = 1.8f`, `ki = 3.0f`, `ema_alpha = 0.55f`, `accel_rpm_per_sec = 400.0f`
