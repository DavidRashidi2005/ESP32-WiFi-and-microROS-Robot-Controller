#include <micro_ros_arduino.h>
#include <rmw_microros/rmw_microros.h>
#include <ESP32Servo.h>
#include <ESP32PWM.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <std_msgs/msg/int8.h>
#include <std_msgs/msg/int16.h>
#include <std_msgs/msg/string.h>

#include "ultrasonic_safety.h"

// 1 = RELIABLE QoS for incoming command topics (retries dropped serial frames).
// Set to 0 if your Jetson publishers explicitly use BEST_EFFORT QoS.
#define USE_RELIABLE_CMD_QOS 1

#define BUZZER_PIN 14
#define RIGHT_LED_PIN 32
#define LEFT_LED_PIN 33
#define FRONT_LED_PIN 4

#define SERVO_PIN 25
#define MOTOR_ENA_PIN 21
#define MOTOR_IN1_PIN 19
#define MOTOR_IN2_PIN 18
#define ENCODER_A_PIN 22
#define ENCODER_B_PIN 23

#define PWM_CHANNEL 0
#define PWM_FREQ 5000
#define PWM_RESOLUTION 8

#define TICKS_PER_REV 1802
#define MAX_PID_RPM 600.0f
#define CM_PER_DEGREE 0.026907f
#define POSITION_TOLERANCE_TICKS 30
#define MIN_APPROACH_RPM 25.0f

#define PID_INTERVAL_MS 20
#define BRAKE_DURATION_MS 150
#define MOTOR_MSG_BUF_SIZE 64
#define CMD_QUEUE_SIZE 8

struct PidConfig {
  float pwm_min_run;
  float kf;
  float kp;
  float ki;
  float ema_alpha;
  float accel_rpm_per_sec;
};

static PidConfig cfg = {
  155.0f,
  0.232f,
  1.8f,
  3.0f,
  0.55f,
  400.0f
};

enum ControlMode {
  MODE_STOPPED = 0,
  MODE_RAW_PWM = 1,
  MODE_SPEED_PID = 2,
  MODE_POSITION = 3
};

enum MotorCmdType {
  CMD_NONE = 0,
  CMD_STOP,
  CMD_RESET,
  CMD_SPEED,
  CMD_MOVE_DEG,
  CMD_MOVE_CM,
  CMD_RAW_PWM,
  CMD_SET_SAFETY,
  CMD_DISCONNECT_STOP
};

struct MotorCmd {
  MotorCmdType type;
  float arg1;
  float arg2;
};

struct TelemetrySnapshot {
  int8_t motor_status;
  int16_t ultrasonic_cm;
  uint32_t ultrasonic_seq;
};

enum ConnectionState {
  WAITING_AGENT = 0,
  AGENT_AVAILABLE,
  AGENT_CONNECTED,
  AGENT_DISCONNECTED
};

// Cross-core command queue and telemetry snapshot (Core 0 <-> Core 1).
static portMUX_TYPE shared_mux = portMUX_INITIALIZER_UNLOCKED;
static MotorCmd cmd_queue[CMD_QUEUE_SIZE];
static uint8_t cmd_head = 0;
static uint8_t cmd_tail = 0;
static uint8_t cmd_count = 0;
static TelemetrySnapshot shared_telemetry = { 0, -1, 0 };

// Core 1 encoder and motor state.
static portMUX_TYPE encoder_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile long encoder_ticks = 0;
static volatile int last_enc_a = 0;
static volatile int last_enc_b = 0;

static ControlMode control_mode = MODE_STOPPED;
static int current_pwm = 0;
static int raw_pwm_target = 0;

static float current_rpm = 0.0f;
static float speed_desired = 0.0f;
static float speed_target = 0.0f;
static float speed_integral = 0.0f;
static long prev_speed_ticks = 0;
static unsigned long prev_speed_us = 0;
static unsigned long last_pid_ms = 0;

static long position_target = 0;
static float move_cruise_rpm = 60.0f;
static int8_t move_direction = 1;

static bool is_braking = false;
static unsigned long brake_start_ms = 0;
static bool obstacle_hold = false;

// Core 0 micro-ROS and servo/LED state.
static Servo steering_servo;
static rcl_subscription_t LEDs_subscriber;
static std_msgs__msg__Int8 LEDs_msg;
static rcl_subscription_t servo_subscriber;
static std_msgs__msg__Int8 servo_msg;
static rcl_subscription_t motor_subscriber;
static std_msgs__msg__String motor_msg;
static char motor_msg_buffer[MOTOR_MSG_BUF_SIZE];

static rcl_publisher_t motor_status_publisher;
static std_msgs__msg__Int8 motor_status_msg;
static rcl_publisher_t ultrasonic_publisher;
static std_msgs__msg__Int16 ultrasonic_msg;

static rclc_executor_t executor;
static rclc_support_t support;
static rcl_allocator_t allocator;
static rcl_node_t node;

static bool has_support = false;
static bool has_node = false;
static bool has_leds_sub = false;
static bool has_servo_sub = false;
static bool has_motor_sub = false;
static bool has_status_pub = false;
static bool has_ultra_pub = false;
static bool has_executor = false;

static unsigned long last_ros_rx_ms = 0;

static inline bool enqueueMotorCmd(MotorCmdType type, float arg1, float arg2) {
  bool pushed = false;
  portENTER_CRITICAL(&shared_mux);
  if (cmd_count < CMD_QUEUE_SIZE) {
    cmd_queue[cmd_tail] = { type, arg1, arg2 };
    cmd_tail = (cmd_tail + 1) % CMD_QUEUE_SIZE;
    cmd_count++;
    pushed = true;
  }
  portEXIT_CRITICAL(&shared_mux);
  return pushed;
}

static inline bool dequeueMotorCmd(MotorCmd* out) {
  bool popped = false;
  portENTER_CRITICAL(&shared_mux);
  if (cmd_count > 0) {
    *out = cmd_queue[cmd_head];
    cmd_head = (cmd_head + 1) % CMD_QUEUE_SIZE;
    cmd_count--;
    popped = true;
  }
  portEXIT_CRITICAL(&shared_mux);
  return popped;
}

static inline void writeMotorDuty(int duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcWriteChannel(PWM_CHANNEL, duty);
#else
  ledcWrite(PWM_CHANNEL, duty);
#endif
}

static inline long getEncoderTicks() {
  portENTER_CRITICAL(&encoder_mux);
  long val = encoder_ticks;
  portEXIT_CRITICAL(&encoder_mux);
  return val;
}

static inline void resetEncoderTicks() {
  portENTER_CRITICAL(&encoder_mux);
  encoder_ticks = 0;
  portEXIT_CRITICAL(&encoder_mux);
}

void IRAM_ATTR encoderISR_A() {
  portENTER_CRITICAL_ISR(&encoder_mux);
  int a = digitalRead(ENCODER_A_PIN);
  int b = digitalRead(ENCODER_B_PIN);
  if (a != last_enc_a) {
    encoder_ticks += (a == b) ? -1 : 1;
    last_enc_a = a;
  }
  portEXIT_CRITICAL_ISR(&encoder_mux);
}

void IRAM_ATTR encoderISR_B() {
  portENTER_CRITICAL_ISR(&encoder_mux);
  int a = digitalRead(ENCODER_A_PIN);
  int b = digitalRead(ENCODER_B_PIN);
  if (b != last_enc_b) {
    encoder_ticks += (a == b) ? 1 : -1;
    last_enc_b = b;
  }
  portEXIT_CRITICAL_ISR(&encoder_mux);
}

static void setMotorPWM(int pwm) {
  if (pwm > 255) pwm = 255;
  if (pwm < -255) pwm = -255;
  current_pwm = pwm;

  if (pwm == 0) {
    if (!is_braking) {
      digitalWrite(MOTOR_IN1_PIN, LOW);
      digitalWrite(MOTOR_IN2_PIN, LOW);
      writeMotorDuty(0);
    }
    return;
  }

  is_braking = false;
  if (pwm > 0) {
    digitalWrite(MOTOR_IN1_PIN, HIGH);
    digitalWrite(MOTOR_IN2_PIN, LOW);
    writeMotorDuty(pwm);
  } else {
    digitalWrite(MOTOR_IN1_PIN, LOW);
    digitalWrite(MOTOR_IN2_PIN, HIGH);
    writeMotorDuty(-pwm);
  }
}

static void triggerBrake() {
  is_braking = true;
  brake_start_ms = millis();
  current_pwm = 0;
  digitalWrite(MOTOR_IN1_PIN, HIGH);
  digitalWrite(MOTOR_IN2_PIN, HIGH);
  writeMotorDuty(255);
}

static void updateBrake() {
  if (is_braking && (millis() - brake_start_ms >= BRAKE_DURATION_MS)) {
    is_braking = false;
    digitalWrite(MOTOR_IN1_PIN, LOW);
    digitalWrite(MOTOR_IN2_PIN, LOW);
    writeMotorDuty(0);
  }
}

static void stopMotor(bool with_brake) {
  control_mode = MODE_STOPPED;
  raw_pwm_target = 0;
  speed_desired = 0.0f;
  speed_target = 0.0f;
  speed_integral = 0.0f;
  obstacle_hold = false;
  if (with_brake) {
    triggerBrake();
  } else {
    is_braking = false;
    setMotorPWM(0);
  }
}

static void startRawPwmMode(int pwm) {
  if (pwm == 0) {
    stopMotor(true);
    return;
  }
  if (pwm > 255) pwm = 255;
  if (pwm < -255) pwm = -255;

  control_mode = MODE_RAW_PWM;
  raw_pwm_target = pwm;
  speed_desired = 0.0f;
  speed_target = 0.0f;
  speed_integral = 0.0f;
}

static void startSpeedMode(float rpm) {
  if (fabsf(rpm) < 0.5f) {
    stopMotor(true);
    return;
  }
  if (rpm > MAX_PID_RPM) rpm = MAX_PID_RPM;
  if (rpm < -MAX_PID_RPM) rpm = -MAX_PID_RPM;

  if (control_mode != MODE_SPEED_PID) {
    speed_target = current_rpm;
    speed_integral = 0.0f;
  }
  control_mode = MODE_SPEED_PID;
  raw_pwm_target = 0;
  speed_desired = rpm;
}

static void startMoveDegrees(float degrees, float rpm) {
  float speed_mag = fabsf(rpm);
  if (speed_mag < 5.0f) speed_mag = 60.0f;
  if (speed_mag > MAX_PID_RPM) speed_mag = MAX_PID_RPM;

  resetEncoderTicks();
  prev_speed_ticks = 0;
  speed_integral = 0.0f;
  speed_target = 0.0f;
  raw_pwm_target = 0;

  position_target = (long)((degrees / 360.0f) * (float)TICKS_PER_REV);
  move_cruise_rpm = speed_mag;
  move_direction = (position_target >= 0) ? 1 : -1;

  if (labs(position_target) <= POSITION_TOLERANCE_TICKS) {
    stopMotor(true);
    return;
  }
  control_mode = MODE_POSITION;
}

static void measureSpeed() {
  unsigned long now_us = micros();
  unsigned long dt_us = now_us - prev_speed_us;
  if (dt_us == 0) return;

  long ticks = getEncoderTicks();
  long delta = ticks - prev_speed_ticks;
  float dt_sec = dt_us / 1000000.0f;
  float raw_rpm = ((float)delta / (float)TICKS_PER_REV) / (dt_sec / 60.0f);

  current_rpm = cfg.ema_alpha * raw_rpm + (1.0f - cfg.ema_alpha) * current_rpm;
  if (control_mode == MODE_STOPPED && fabsf(raw_rpm) < 1.0f && fabsf(current_rpm) < 1.0f) {
    current_rpm = 0.0f;
  }

  prev_speed_ticks = ticks;
  prev_speed_us = now_us;
}

static void updateSpeedPID(float dt_sec, float target_cmd_rpm) {
  float max_step = cfg.accel_rpm_per_sec * dt_sec;
  if (speed_target < target_cmd_rpm) {
    speed_target = fminf(speed_target + max_step, target_cmd_rpm);
  } else if (speed_target > target_cmd_rpm) {
    speed_target = fmaxf(speed_target - max_step, target_cmd_rpm);
  }

  if (fabsf(speed_target) < 0.5f && fabsf(target_cmd_rpm) < 0.5f) {
    speed_integral = 0.0f;
    setMotorPWM(0);
    return;
  }

  float dir = (speed_target >= 0.0f) ? 1.0f : -1.0f;
  float error = speed_target - current_rpm;
  float feedforward = dir * (cfg.pwm_min_run + cfg.kf * fabsf(speed_target));
  float p_term = cfg.kp * error;
  float i_term = cfg.ki * speed_integral;
  float raw_output = feedforward + p_term + i_term;

  float min_out = (dir > 0.0f) ? 0.0f : -255.0f;
  float max_out = (dir > 0.0f) ? 255.0f : 0.0f;
  float clamped = fminf(fmaxf(raw_output, min_out), max_out);

  // Conditional integration: avoid winding deeper when output is already saturated.
  bool sat_high = (raw_output > max_out) && (error > 0.0f);
  bool sat_low = (raw_output < min_out) && (error < 0.0f);
  if (!sat_high && !sat_low && cfg.ki > 0.0f) {
    speed_integral += error * dt_sec;
    float max_i = 120.0f / cfg.ki;
    if (speed_integral > max_i) speed_integral = max_i;
    if (speed_integral < -max_i) speed_integral = -max_i;
    i_term = cfg.ki * speed_integral;
    clamped = fminf(fmaxf(feedforward + p_term + i_term, min_out), max_out);
  }

  setMotorPWM((int)lroundf(clamped));
}

static void updatePositionControl(float dt_sec) {
  long remaining = (position_target - getEncoderTicks()) * move_direction;
  if (remaining <= POSITION_TOLERANCE_TICKS) {
    stopMotor(true);
    return;
  }

  // Decelerate slower than cfg.accel_rpm_per_sec so the speed ramp tracks without lag.
  float decel_rate = fmaxf(100.0f, cfg.accel_rpm_per_sec * 0.75f);
  float remaining_rev_min = ((float)remaining * 60.0f) / (float)TICKS_PER_REV;
  float decel_rpm = sqrtf(2.0f * decel_rate * remaining_rev_min);
  float min_crawl = fminf(MIN_APPROACH_RPM, move_cruise_rpm);
  float target_mag = fminf(move_cruise_rpm, fmaxf(min_crawl, decel_rpm));

  float requested_rpm = (float)move_direction * target_mag;
  float effective_rpm = (move_direction > 0) ? getForwardSpeedLimitRpm(requested_rpm) : requested_rpm;
  updateSpeedPID(dt_sec, effective_rpm);
}

static bool isForwardMotionRequested() {
  if (control_mode == MODE_RAW_PWM) return raw_pwm_target > 0;
  if (control_mode == MODE_SPEED_PID) return speed_desired > 0.0f;
  if (control_mode == MODE_POSITION) return move_direction > 0;
  return false;
}

static void processQueuedCommand(const MotorCmd& cmd) {
  switch (cmd.type) {
    case CMD_STOP:
      stopMotor(true);
      break;
    case CMD_RESET:
      stopMotor(false);
      resetEncoderTicks();
      prev_speed_ticks = 0;
      current_rpm = 0.0f;
      position_target = 0;
      break;
    case CMD_SPEED:
      startSpeedMode(cmd.arg1);
      break;
    case CMD_MOVE_DEG:
      startMoveDegrees(cmd.arg1, cmd.arg2);
      break;
    case CMD_MOVE_CM:
      startMoveDegrees(cmd.arg1 / CM_PER_DEGREE, cmd.arg2);
      break;
    case CMD_RAW_PWM:
      startRawPwmMode((int)lroundf(cmd.arg1));
      break;
    case CMD_SET_SAFETY:
      setSafetyStopCm((int16_t)lroundf(cmd.arg1));
      break;
    case CMD_DISCONNECT_STOP:
      stopMotor(true);
      resetUltrasonicSafety();
      break;
    default:
      break;
  }
}

void controlTask(void* pvParameters) {
  (void)pvParameters;

  pinMode(MOTOR_IN1_PIN, OUTPUT);
  pinMode(MOTOR_IN2_PIN, OUTPUT);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcAttachChannel(MOTOR_ENA_PIN, PWM_FREQ, PWM_RESOLUTION, PWM_CHANNEL);
#else
  ledcSetup(PWM_CHANNEL, PWM_FREQ, PWM_RESOLUTION);
  ledcAttachPin(MOTOR_ENA_PIN, PWM_CHANNEL);
#endif
  stopMotor(false);

  pinMode(ENCODER_A_PIN, INPUT_PULLUP);
  pinMode(ENCODER_B_PIN, INPUT_PULLUP);
  last_enc_a = digitalRead(ENCODER_A_PIN);
  last_enc_b = digitalRead(ENCODER_B_PIN);
  attachInterrupt(digitalPinToInterrupt(ENCODER_A_PIN), encoderISR_A, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_B_PIN), encoderISR_B, CHANGE);

  initUltrasonic();

  prev_speed_us = micros();
  last_pid_ms = millis();
  TickType_t last_wake = xTaskGetTickCount();

  for (;;) {
    MotorCmd cmd;
    while (dequeueMotorCmd(&cmd)) {
      processQueuedCommand(cmd);
    }

    updateUltrasonic();

    if (control_mode == MODE_POSITION) {
      long remaining = (position_target - getEncoderTicks()) * move_direction;
      if (remaining <= POSITION_TOLERANCE_TICKS) {
        stopMotor(true);
      }
    }

    unsigned long now_ms = millis();
    unsigned long elapsed_ms = now_ms - last_pid_ms;
    if (elapsed_ms >= PID_INTERVAL_MS) {
      last_pid_ms = now_ms;
      float dt_sec = elapsed_ms / 1000.0f;
      if (dt_sec < 0.005f) dt_sec = 0.005f;
      if (dt_sec > 0.2f) dt_sec = 0.2f;

      measureSpeed();

      // Hold forward motion while blocked without wiping position_target so moves resume cleanly.
      if (isObstacleBlocked() && isForwardMotionRequested()) {
        if (!obstacle_hold) {
          obstacle_hold = true;
          triggerBrake();
        }
        speed_integral = 0.0f;
        speed_target = 0.0f;
      } else {
        obstacle_hold = false;
        if (control_mode == MODE_RAW_PWM) {
          setMotorPWM(raw_pwm_target);
        } else if (control_mode == MODE_SPEED_PID) {
          updateSpeedPID(dt_sec, getForwardSpeedLimitRpm(speed_desired));
        } else if (control_mode == MODE_POSITION) {
          updatePositionControl(dt_sec);
        }
      }
    }

    updateBrake();

    int8_t status_code = 0;
    if (obstacle_hold) {
      status_code = 2;
    } else if (control_mode != MODE_STOPPED) {
      status_code = 1;
    }

    portENTER_CRITICAL(&shared_mux);
    shared_telemetry.motor_status = status_code;
    shared_telemetry.ultrasonic_cm = getUltrasonicDistanceCm();
    shared_telemetry.ultrasonic_seq = getUltrasonicSeq();
    portEXIT_CRITICAL(&shared_mux);

    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(2));
  }
}

static inline void applyServoStep(int step) {
  if (step < -6) step = -6;
  if (step > 6) step = 6;
  // Steering linkage is physically reversed: negative steps increase angle (left), positive decrease (right).
  steering_servo.write(90 - step * 10);
}

void LEDs_callback(const void* msgin) {
  last_ros_rx_ms = millis();
  const std_msgs__msg__Int8* msg = (const std_msgs__msg__Int8*)msgin;
  switch (msg->data) {
    case 0:
      digitalWrite(LEFT_LED_PIN, LOW);
      digitalWrite(RIGHT_LED_PIN, LOW);
      break;
    case 1:
      digitalWrite(LEFT_LED_PIN, HIGH);
      digitalWrite(RIGHT_LED_PIN, LOW);
      break;
    case 2:
      digitalWrite(LEFT_LED_PIN, LOW);
      digitalWrite(RIGHT_LED_PIN, HIGH);
      break;
    case 3:
      digitalWrite(LEFT_LED_PIN, HIGH);
      digitalWrite(RIGHT_LED_PIN, HIGH);
      break;
    case 4:
      digitalWrite(FRONT_LED_PIN, HIGH);
      break;
    case 5:
      digitalWrite(FRONT_LED_PIN, LOW);
      break;
    default:
      break;
  }
}

void servo_callback(const void* msgin) {
  last_ros_rx_ms = millis();
  const std_msgs__msg__Int8* msg = (const std_msgs__msg__Int8*)msgin;
  applyServoStep(msg->data);
}

static void parseAndEnqueueMotorCommand(const char* input) {
  if (input == NULL || input[0] == '\0') return;

  char cmd = input[0];
  float arg1 = 0.0f;
  float arg2 = 0.0f;
  bool has_arg2 = false;

  const char* p1 = strchr(input, ' ');
  if (p1 != NULL) {
    arg1 = (float)atof(p1 + 1);
    const char* p2 = strchr(p1 + 1, ' ');
    if (p2 != NULL) {
      arg2 = (float)atof(p2 + 1);
      has_arg2 = true;
    }
  }

  switch (cmd) {
    case 's':
      enqueueMotorCmd(CMD_SPEED, arg1, 0.0f);
      break;
    case 'm':
      enqueueMotorCmd(CMD_MOVE_DEG, arg1, (has_arg2 && arg2 != 0.0f) ? arg2 : 60.0f);
      break;
    case 'c':
      enqueueMotorCmd(CMD_MOVE_CM, arg1, (has_arg2 && arg2 != 0.0f) ? arg2 : 60.0f);
      break;
    case 'p':
      enqueueMotorCmd(CMD_RAW_PWM, arg1, 0.0f);
      break;
    case 'u':
      enqueueMotorCmd(CMD_SET_SAFETY, arg1, 0.0f);
      break;
    case 'x':
      enqueueMotorCmd(CMD_STOP, 0.0f, 0.0f);
      break;
    case 'r':
      enqueueMotorCmd(CMD_RESET, 0.0f, 0.0f);
      break;
    default:
      break;
  }
}

void motor_callback(const void* msgin) {
  last_ros_rx_ms = millis();
  const std_msgs__msg__String* msg = (const std_msgs__msg__String*)msgin;
  if (msg->data.data == NULL) return;
  size_t len = msg->data.size;
  if (len >= MOTOR_MSG_BUF_SIZE) len = MOTOR_MSG_BUF_SIZE - 1;
  msg->data.data[len] = '\0';
  parseAndEnqueueMotorCommand(msg->data.data);
}

static void destroyEntities() {
  if (has_support) {
    rmw_context_t* rmw_context = rcl_context_get_rmw_context(&support.context);
    if (rmw_context != NULL) {
      (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);
    }
  }

  if (has_leds_sub) { (void)rcl_subscription_fini(&LEDs_subscriber, &node); has_leds_sub = false; }
  if (has_servo_sub) { (void)rcl_subscription_fini(&servo_subscriber, &node); has_servo_sub = false; }
  if (has_motor_sub) { (void)rcl_subscription_fini(&motor_subscriber, &node); has_motor_sub = false; }
  if (has_status_pub) { (void)rcl_publisher_fini(&motor_status_publisher, &node); has_status_pub = false; }
  if (has_ultra_pub) { (void)rcl_publisher_fini(&ultrasonic_publisher, &node); has_ultra_pub = false; }
  if (has_executor) { (void)rclc_executor_fini(&executor); has_executor = false; }
  if (has_node) { (void)rcl_node_fini(&node); has_node = false; }
  if (has_support) { (void)rclc_support_fini(&support); has_support = false; }
}

static rcl_ret_t initCmdSubscription(rcl_subscription_t* sub, const rosidl_message_type_support_t* ts, const char* topic) {
#if USE_RELIABLE_CMD_QOS
  return rclc_subscription_init_default(sub, &node, ts, topic);
#else
  return rclc_subscription_init_best_effort(sub, &node, ts, topic);
#endif
}

static bool createEntities() {
  allocator = rcl_get_default_allocator();
  memset(&support, 0, sizeof(support));
  memset(&node, 0, sizeof(node));
  memset(&executor, 0, sizeof(executor));

  if (rclc_support_init(&support, 0, NULL, &allocator) != RCL_RET_OK) { destroyEntities(); return false; }
  has_support = true;

  if (rclc_node_init_default(&node, "ESP32_Robot_Node", "", &support) != RCL_RET_OK) { destroyEntities(); return false; }
  has_node = true;

  if (initCmdSubscription(&LEDs_subscriber, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int8), "LEDs") != RCL_RET_OK) { destroyEntities(); return false; }
  has_leds_sub = true;

  if (initCmdSubscription(&servo_subscriber, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int8), "/servo") != RCL_RET_OK) { destroyEntities(); return false; }
  has_servo_sub = true;

  if (initCmdSubscription(&motor_subscriber, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "/motor_cmd") != RCL_RET_OK) { destroyEntities(); return false; }
  has_motor_sub = true;

  if (rclc_publisher_init_best_effort(&motor_status_publisher, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int8), "/motor_status") != RCL_RET_OK) { destroyEntities(); return false; }
  has_status_pub = true;

  if (rclc_publisher_init_best_effort(&ultrasonic_publisher, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int16), "/ultrasonic") != RCL_RET_OK) { destroyEntities(); return false; }
  has_ultra_pub = true;

  if (rclc_executor_init(&executor, &support.context, 3, &allocator) != RCL_RET_OK) { destroyEntities(); return false; }
  has_executor = true;

  if (rclc_executor_add_subscription(&executor, &LEDs_subscriber, &LEDs_msg, &LEDs_callback, ON_NEW_DATA) != RCL_RET_OK) { destroyEntities(); return false; }
  if (rclc_executor_add_subscription(&executor, &servo_subscriber, &servo_msg, &servo_callback, ON_NEW_DATA) != RCL_RET_OK) { destroyEntities(); return false; }
  if (rclc_executor_add_subscription(&executor, &motor_subscriber, &motor_msg, &motor_callback, ON_NEW_DATA) != RCL_RET_OK) { destroyEntities(); return false; }

  return true;
}

void microRosTask(void* pvParameters) {
  (void)pvParameters;

  ConnectionState state = WAITING_AGENT;
  int8_t last_published_status = -1;
  unsigned long last_status_pub_ms = 0;
  uint32_t last_published_ultra_seq = 0;
  unsigned long last_ping_ms = 0;
  uint8_t ping_fail_count = 0;

  for (;;) {
    unsigned long now_ms = millis();

    switch (state) {
      case WAITING_AGENT:
        if (rmw_uros_ping_agent(100, 1) == RCL_RET_OK) {
          state = AGENT_AVAILABLE;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
        break;

      case AGENT_AVAILABLE:
        if (createEntities()) {
          state = AGENT_CONNECTED;
          last_ros_rx_ms = millis();
          last_ping_ms = millis();
          ping_fail_count = 0;
          last_published_status = -1;
        } else {
          state = WAITING_AGENT;
        }
        break;

      case AGENT_CONNECTED:
        {
          rcl_ret_t spin_rc = rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5));
          if (spin_rc != RCL_RET_OK && spin_rc != RCL_RET_TIMEOUT) {
            state = AGENT_DISCONNECTED;
            break;
          }

          TelemetrySnapshot snap;
          portENTER_CRITICAL(&shared_mux);
          snap = shared_telemetry;
          portEXIT_CRITICAL(&shared_mux);

          if (snap.motor_status != last_published_status || (now_ms - last_status_pub_ms >= 200)) {
            motor_status_msg.data = snap.motor_status;
            (void)rcl_publish(&motor_status_publisher, &motor_status_msg, NULL);
            last_published_status = snap.motor_status;
            last_status_pub_ms = now_ms;
          }

          if (snap.ultrasonic_seq != last_published_ultra_seq) {
            ultrasonic_msg.data = snap.ultrasonic_cm;
            (void)rcl_publish(&ultrasonic_publisher, &ultrasonic_msg, NULL);
            last_published_ultra_seq = snap.ultrasonic_seq;
          }

          // Only ping when no ROS traffic arrived recently to keep the serial bus free.
          if ((now_ms - last_ping_ms >= 2000) && (now_ms - last_ros_rx_ms >= 2000)) {
            last_ping_ms = now_ms;
            if (rmw_uros_ping_agent(50, 1) != RCL_RET_OK) {
              ping_fail_count++;
              if (ping_fail_count >= 3) {
                state = AGENT_DISCONNECTED;
                ping_fail_count = 0;
              }
            } else {
              ping_fail_count = 0;
            }
          }

          vTaskDelay(pdMS_TO_TICKS(1));
        }
        break;

      case AGENT_DISCONNECTED:
        destroyEntities();
        enqueueMotorCmd(CMD_DISCONNECT_STOP, 0.0f, 0.0f);
        applyServoStep(0);
        state = WAITING_AGENT;
        break;
    }
  }
}

void setup() {
  set_microros_transports();

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  pinMode(RIGHT_LED_PIN, OUTPUT);
  pinMode(LEFT_LED_PIN, OUTPUT);
  pinMode(FRONT_LED_PIN, OUTPUT);
  digitalWrite(RIGHT_LED_PIN, LOW);
  digitalWrite(LEFT_LED_PIN, LOW);
  digitalWrite(FRONT_LED_PIN, LOW);

  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);
  steering_servo.setPeriodHertz(50);
  steering_servo.attach(SERVO_PIN, 1000, 2000);
  applyServoStep(0);

  motor_msg.data.data = motor_msg_buffer;
  motor_msg.data.size = 0;
  motor_msg.data.capacity = MOTOR_MSG_BUF_SIZE;

  xTaskCreatePinnedToCore(controlTask, "ControlTask", 4096, NULL, 2, NULL, 1);
  xTaskCreatePinnedToCore(microRosTask, "MicroRosTask", 8192, NULL, 1, NULL, 0);
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000));
}
