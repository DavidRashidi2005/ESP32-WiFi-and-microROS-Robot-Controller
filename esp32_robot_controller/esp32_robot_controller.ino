#include <ESP32Servo.h>
//#include <analogWrite.h>
//#include <tone.h>
//#include <ESP32Tone.h>
#include <ESP32PWM.h>
#include "ultrasonic_safety.h"


#include <micro_ros_arduino.h>
#include <rmw_microros/rmw_microros.h>

#include <stdio.h>
#include <string.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <std_msgs/msg/int8.h>
#include <std_msgs/msg/int16.h>
#include <std_msgs/msg/string.h>

// ==================== micro-ROS Objects ====================
rcl_subscription_t LEDs_subscriber;
std_msgs__msg__Int8 LEDs_msg;

rcl_subscription_t servo_subscriber;
std_msgs__msg__Int8 servo_msg;

rcl_subscription_t motor_subscriber;
std_msgs__msg__String motor_msg;

rcl_publisher_t motor_status_publisher;
std_msgs__msg__Int8 motor_status_msg;

//rcl_publisher_t ultrasonic_publisher;
//std_msgs__msg__Int16 ultrasonic_msg;

//rcl_timer_t ultrasonic_timer;

rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;

// ==================== Hardware Pins ====================
#define BUZZER_PIN 14
#define Right_LED 32
#define Left_LED 33
#define Front_LED 4

Servo myservo;
int servoPin = 25;

#define ENA 21
#define IN1 19
#define IN2 18
#define ENCODER_A_PIN 22
#define ENCODER_B_PIN 23

#define TRIG_PIN 27
#define ECHO_PIN 26

#define PWM_CHANNEL 0
#define PWM_FREQ 5000
#define PWM_RESOLUTION 8
#define TICKS_PER_REV 1802
#define MIN_PWM 140

// ==================== Position Config ====================
int position_tolerance = 30;
int decel_zone = 300;

// ==================== Wheel Calibration ====================
float cm_per_degree = 0.015288;  // 60cm / 3600deg

// ==================== Encoder ====================
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
volatile long encoder_ticks = 0;
volatile int last_A = 0;
volatile int last_B = 0;

long getEncoderTicks() {
  long val;
  portENTER_CRITICAL(&mux);
  val = encoder_ticks;
  portEXIT_CRITICAL(&mux);
  return val;
}

void resetEncoderTicks() {
  portENTER_CRITICAL(&mux);
  encoder_ticks = 0;
  portEXIT_CRITICAL(&mux);
}

void IRAM_ATTR encoderISR_A() {
  portENTER_CRITICAL_ISR(&mux);
  int A = digitalRead(ENCODER_A_PIN);
  int B = digitalRead(ENCODER_B_PIN);
  if (A != last_A) {
    if (A == B) encoder_ticks--;
    else encoder_ticks++;
    last_A = A;
  }
  portEXIT_CRITICAL_ISR(&mux);
}

void IRAM_ATTR encoderISR_B() {
  portENTER_CRITICAL_ISR(&mux);
  int A = digitalRead(ENCODER_A_PIN);
  int B = digitalRead(ENCODER_B_PIN);
  if (B != last_B) {
    if (A == B) encoder_ticks++;
    else encoder_ticks--;
    last_B = B;
  }
  portEXIT_CRITICAL_ISR(&mux);
}

// ==================== Motor Variables ====================
long prev_ticks = 0;
unsigned long prev_speed_time = 0;
float current_rpm = 0.0;

int control_mode = 0;

float Kp = 0.5;
float Ki = 1.5;
float Kd = 0.0;
float Kf = 0.30;
#define ACCEL_RATE_RPM_SEC 200.0f
float speed_desired = 0.0;
float speed_target = 0.0;
float speed_integral = 0.0;
float speed_prev_error = 0.0;
int speed_output = 0;

long position_target = 0;
long intended_position = 0;
float move_speed = 0.0;
bool move_done = false;

unsigned long pid_last_time = 0;
#define PID_INTERVAL 20

// ==================== Connection State ====================
enum ConnectionState {
  WAITING_AGENT,
  AGENT_AVAILABLE,
  AGENT_CONNECTED,
  AGENT_DISCONNECTED
};

ConnectionState state = WAITING_AGENT;

bool isMicroRosConnected() {
  return (state == AGENT_CONNECTED);
}

bool verifyAgentAlive() {
  if (state != AGENT_CONNECTED) return false;
  if (rmw_uros_ping_agent(50, 1) != RMW_RET_OK) {
    state = AGENT_DISCONNECTED;
    return false;
  }
  return true;
}


// ==================== String Buffer ====================
#define MOTOR_MSG_BUF_SIZE 64
char motor_msg_buffer[MOTOR_MSG_BUF_SIZE];

// ==================== Error Handling ====================
#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){return false;}}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){}}

// ==================== Motor Dynamic Brake ====================
#define BRAKE_DURATION_MS 150
unsigned long brake_until = 0;
bool is_braking = false;

void triggerBrake() {
  brake_until = millis() + BRAKE_DURATION_MS;
  is_braking = true;
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, HIGH);
  ledcWrite(PWM_CHANNEL, 255);
}

void updateBrake() {
  if (is_braking) {
    if (millis() >= brake_until) {
      is_braking = false;
      digitalWrite(IN1, LOW);
      digitalWrite(IN2, LOW);
      ledcWrite(PWM_CHANNEL, 0);
    }
  }
}

// ==================== Motor Functions ====================
void setMotorPWM(int pwm) {
  if (pwm > 255) pwm = 255;
  if (pwm < -255) pwm = -255;

  if (pwm == 0) {
    if (!is_braking) {
      digitalWrite(IN1, LOW);
      digitalWrite(IN2, LOW);
      ledcWrite(PWM_CHANNEL, 0);
    }
  }
  else {
    is_braking = false; // Driving cancels active brake
    if (pwm > 0) {
      int actual = map(pwm, 1, 255, MIN_PWM, 255);
      digitalWrite(IN1, HIGH);
      digitalWrite(IN2, LOW);
      ledcWrite(PWM_CHANNEL, actual);
    }
    else {
      int actual = map(-pwm, 1, 255, MIN_PWM, 255);
      digitalWrite(IN1, LOW);
      digitalWrite(IN2, HIGH);
      ledcWrite(PWM_CHANNEL, actual);
    }
  }
}

void brakeMotor() {
  triggerBrake();
}

void stopAll() {
  control_mode = 0;
  speed_desired = 0;
  speed_target = 0;
  speed_integral = 0;
  speed_prev_error = 0;
  speed_output = 0;
  move_done = false;
  move_speed = 0;
  triggerBrake();
}

void measureSpeed() {
  unsigned long now = micros();
  unsigned long dt_us = now - prev_speed_time;
  if (dt_us == 0) return;
  long current = getEncoderTicks();
  long delta = current - prev_ticks;
  float dt = dt_us / 1000000.0f;
  float raw_rpm = (delta / (float)TICKS_PER_REV) / (dt / 60.0f);

  // Filter encoder noise using Exponential Moving Average (EMA)
  if (control_mode == 0) {
    current_rpm = 0.0f;
  } else {
    current_rpm = 0.75f * current_rpm + 0.25f * raw_rpm;
  }

  prev_ticks = current;
  prev_speed_time = now;
}

void updateSpeedPID() {
  // Smooth acceleration ramping: adjust speed_target towards speed_desired
  float max_step = ACCEL_RATE_RPM_SEC * (PID_INTERVAL / 1000.0f);
  if (speed_target < speed_desired) {
    speed_target += max_step;
    if (speed_target > speed_desired) speed_target = speed_desired;
  } else if (speed_target > speed_desired) {
    speed_target -= max_step;
    if (speed_target < speed_desired) speed_target = speed_desired;
  }

  float error = speed_target - current_rpm;

  // Anti-windup clamping to prevent excessive accumulation
  speed_integral += error * (PID_INTERVAL / 1000.0f);
  if (speed_integral > 50.0f) speed_integral = 50.0f;
  if (speed_integral < -50.0f) speed_integral = -50.0f;

  float derivative = (error - speed_prev_error) / (PID_INTERVAL / 1000.0f);
  speed_prev_error = error;

  // Velocity Feedforward + PID:
  // Feedforward provides the baseline power for target speed, so integral only fine-tunes.
  float feedforward = speed_target * Kf;
  float output = feedforward + (Kp * error) + (Ki * speed_integral) + (Kd * derivative);

  // Directional clamping: prevent flipping into reverse when cruising forward
  if (speed_target > 0) {
    if (output < 0) output = 0;
    if (output > 255) output = 255;
  } else if (speed_target < 0) {
    if (output > 0) output = 0;
    if (output < -255) output = -255;
  } else {
    output = 0;
  }

  speed_output = (int)output;
  setMotorPWM(speed_output);
}

void updateMoveAtSpeed() {
  long current = getEncoderTicks();
  long error = position_target - current;
  long abs_error = abs(error);

  if (abs_error <= position_tolerance) {
    brakeMotor();
    speed_integral = 0;
    speed_prev_error = 0;
    speed_output = 0;
    speed_target = 0;
    speed_desired = 0;
    control_mode = 0;
    move_done = true;
    return;
  }

  move_done = false;

  float target_speed;
  if (abs_error < decel_zone) {
    float factor = (float)abs_error / (float)decel_zone;
    if (factor < 0.25) factor = 0.25;
    target_speed = move_speed * factor;
  } else {
    target_speed = move_speed;
  }

  speed_desired = (error > 0) ? abs(target_speed) : -abs(target_speed);
  updateSpeedPID();
}

// ==================== Motor API ====================
void setSpeed(float rpm) {
  if (rpm == 0) {
    stopMotor();
    return;
  }

  if (control_mode == 1) {
    speed_desired = rpm;
    return;
  }

  stopAll();
  if (rpm != 0) {
    control_mode = 1;
    speed_desired = rpm;
    speed_target = current_rpm;
    prev_ticks = getEncoderTicks();
    prev_speed_time = micros();
  }
}

void moveDistance(float degrees, float rpm) {
  control_mode = 0;
  speed_desired = 0;
  speed_target = 0;
  setMotorPWM(0);
  move_done = false;
  move_speed = 0;

  resetEncoderTicks();
  prev_ticks = 0;

  control_mode = 2;
  intended_position = (long)(degrees / 360.0 * TICKS_PER_REV);
  position_target = intended_position;
  move_speed = rpm;
  move_done = false;
  prev_speed_time = micros();
  current_rpm = 0;
}

void stopMotor() {
  stopAll();
}

void resetMotor() {
  stopAll();
  resetEncoderTicks();
  prev_ticks = 0;
  current_rpm = 0;
  intended_position = 0;
  position_target = 0;
}

// ==================== Command Parser ====================
void processMotorCommand(const char* input) {
  if (input == NULL || strlen(input) == 0) return;

  char cmd = input[0];
  float arg1 = 0, arg2 = 0;

  const char* p1 = strchr(input, ' ');
  if (p1 != NULL) {
    arg1 = atof(p1 + 1);
    const char* p2 = strchr(p1 + 1, ' ');
    if (p2 != NULL) {
      arg2 = atof(p2 + 1);
    }
  }

  switch (cmd) {
    case 's':
      // Speed: s 60
      setSpeed(arg1);
      break;

    case 'm':
      // Move degrees: m 360 50
      moveDistance(arg1, (arg2 != 0) ? arg2 : 60);
      break;

    case 'c':
      // Move centimeters: c 50 60
      {
        float cm = arg1;
        float spd = (arg2 != 0) ? arg2 : 60;
        float degrees = cm / cm_per_degree;
        moveDistance(degrees, spd);
      }
      break;

    case 'x':
      // Stop
      stopMotor();
      break;

    case 'r':
      // Reset
      resetMotor();
      break;

    default:
      break;
  }
}
// ==================== micro-ROS Callbacks ====================
void LEDs_subscription_callback(const void* msgin) {
  const std_msgs__msg__Int8* msg = (const std_msgs__msg__Int8*)msgin;
  int8_t value = msg->data;

  switch (value) {
    case 0:
      digitalWrite(Left_LED, LOW);
      digitalWrite(Right_LED, LOW);
      break;
    case 1:
      digitalWrite(Left_LED, HIGH);
      digitalWrite(Right_LED, LOW);
      break;
    case 2:
      digitalWrite(Left_LED, LOW);
      digitalWrite(Right_LED, HIGH);
      break;
    case 3:
      digitalWrite(Left_LED, HIGH);
      digitalWrite(Right_LED, HIGH);
      break;
    case 4:
      digitalWrite(Front_LED, HIGH);
      break;
    case 5:
      digitalWrite(Front_LED, LOW);
      break;
    default:
      break;
  }
}

void servo_callback(const void* msgin) {
  const std_msgs__msg__Int8* msg = (const std_msgs__msg__Int8*)msgin;
  int8_t angle_input = msg->data;
  int8_t constrained_input = constrain(angle_input, -6, 6);
  int servo_offset = constrained_input * 10;
  int servo_position = 90 + servo_offset;
  myservo.write(servo_position);
}

void motor_callback(const void* msgin) {
  const std_msgs__msg__String* msg = (const std_msgs__msg__String*)msgin;
  if (msg->data.size < MOTOR_MSG_BUF_SIZE) {
    msg->data.data[msg->data.size] = '\0';
  } else {
    msg->data.data[MOTOR_MSG_BUF_SIZE - 1] = '\0';
  }
  handleJetsonMotorCommand(msg->data.data);
}


//void ultrasonic_timer_callback(rcl_timer_t* timer, int64_t last_call_time) {
//  (void)last_call_time;
//  if (timer != NULL) {
//    ultrasonic_msg.data = last_distance_cm;
//    RCSOFTCHECK(rcl_publish(&ultrasonic_publisher, &ultrasonic_msg, NULL));
//  }
//}

// ==================== Motor Status Publisher ====================
// Status codes:
// 0: IDLE / DONE (motor stopped or target position reached)
// 1: RUNNING (actively driving towards velocity or position goal)
// 2: OBSTACLE_HOLD (temporarily halted by local ultrasonic safety override)
int8_t getMotorStatus() {
  if (isSafetyStopActive()) {
    return 2;
  }
  if (control_mode != 0 && !move_done) {
    return 1;
  }
  return 0;
}

static int8_t last_published_status = -1;
static unsigned long last_status_publish_time = 0;

void publishMotorStatus() {
  if (state != AGENT_CONNECTED) {
    last_published_status = -1;
    return;
  }

  unsigned long now = millis();
  int8_t current_status = getMotorStatus();

  // Non-blocking Best-Effort publish:
  // Triggered immediately on status transition, or at 5 Hz (200 ms) periodic heartbeat
  if (current_status != last_published_status || (now - last_status_publish_time >= 200)) {
    motor_status_msg.data = current_status;
    RCSOFTCHECK(rcl_publish(&motor_status_publisher, &motor_status_msg, NULL));
    last_published_status = current_status;
    last_status_publish_time = now;
  }
}

// ==================== micro-ROS Entity Management ====================
bool createEntities() {
  allocator = rcl_get_default_allocator();

  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));

  RCCHECK(rclc_node_init_default(
    &node,
    "ESP32_Robot_Node",
    "",
    &support));

  RCCHECK(rclc_subscription_init_best_effort(
    &LEDs_subscriber,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int8),
    "LEDs"));

  RCCHECK(rclc_subscription_init_best_effort(
    &servo_subscriber,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int8),
    "/servo"));

  RCCHECK(rclc_subscription_init_best_effort(
    &motor_subscriber,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String),
    "/motor_cmd"));

  RCCHECK(rclc_publisher_init_best_effort(
    &motor_status_publisher,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int8),
    "/motor_status"));

//  RCCHECK(rclc_publisher_init_best_effort(
//    &ultrasonic_publisher,
//    &node,
//    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int16),
//    "/ultrasonic"));

//  RCCHECK(rclc_timer_init_default(
//    &ultrasonic_timer,
//    &support,
//    RCL_MS_TO_NS(100),
//    ultrasonic_timer_callback));

  RCCHECK(rclc_executor_init(&executor, &support.context, 3, &allocator));
  RCCHECK(rclc_executor_set_timeout(&executor, 0));

  RCCHECK(rclc_executor_add_subscription(&executor, &LEDs_subscriber, &LEDs_msg, &LEDs_subscription_callback, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(&executor, &servo_subscriber, &servo_msg, &servo_callback, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(&executor, &motor_subscriber, &motor_msg, &motor_callback, ON_NEW_DATA));
//  RCCHECK(rclc_executor_add_timer(&executor, &ultrasonic_timer));

  return true;
}

void destroyEntities() {
  rmw_context_t* rmw_context = rcl_context_get_rmw_context(&support.context);
  (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);

  rcl_subscription_fini(&LEDs_subscriber, &node);
  rcl_subscription_fini(&servo_subscriber, &node);
  rcl_subscription_fini(&motor_subscriber, &node);
  rcl_publisher_fini(&motor_status_publisher, &node);
//  rcl_publisher_fini(&ultrasonic_publisher, &node);
//  rcl_timer_fini(&ultrasonic_timer);
  rclc_executor_fini(&executor);
  rcl_node_fini(&node);
  rclc_support_fini(&support);
}

// ==================== Ultrasonic Trigger Timer ====================
//unsigned long last_ultrasonic_trigger = 0;
//#define ULTRASONIC_INTERVAL 100

// ==================== Setup ====================
void setup() {
  set_microros_transports();

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  pinMode(Right_LED, OUTPUT);
  pinMode(Left_LED, OUTPUT);
  pinMode(Front_LED, OUTPUT);

  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);
  myservo.setPeriodHertz(50);
  myservo.attach(servoPin, 1000, 2000);
  myservo.write(90);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  ledcSetup(PWM_CHANNEL, PWM_FREQ, PWM_RESOLUTION);
  ledcAttachPin(ENA, PWM_CHANNEL);
  setMotorPWM(0);

  pinMode(ENCODER_A_PIN, INPUT_PULLUP);
  pinMode(ENCODER_B_PIN, INPUT_PULLUP);
  last_A = digitalRead(ENCODER_A_PIN);
  last_B = digitalRead(ENCODER_B_PIN);
  attachInterrupt(digitalPinToInterrupt(ENCODER_A_PIN), encoderISR_A, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_B_PIN), encoderISR_B, CHANGE);

  initUltrasonicSafety();

  prev_speed_time = micros();
  pid_last_time = millis();

  motor_msg.data.data = motor_msg_buffer;
  motor_msg.data.size = 0;
  motor_msg.data.capacity = MOTOR_MSG_BUF_SIZE;

  state = WAITING_AGENT;
}

// ==================== Loop ====================
void loop() {
  unsigned long now = millis();

  switch (state) {
    case WAITING_AGENT:
      resetSafetyOverride();
      if (rmw_uros_ping_agent(100, 1) == RMW_RET_OK) {
        state = AGENT_AVAILABLE;
      }
      break;

    case AGENT_AVAILABLE:
      if (createEntities()) {
        state = AGENT_CONNECTED;
      } else {
        state = WAITING_AGENT;
      }
      break;

    case AGENT_CONNECTED:
      {
        rcl_ret_t spin_rc = rclc_executor_spin_some(&executor, 0);
        if (spin_rc != RCL_RET_OK && spin_rc != RCL_RET_TIMEOUT) {
          state = AGENT_DISCONNECTED;
        } else {
          static unsigned long lastPingTime = 0;
          static uint8_t ping_fail_count = 0;
          if (now - lastPingTime >= 1000) {
            lastPingTime = now;
            if (rmw_uros_ping_agent(150, 2) != RMW_RET_OK) {
              ping_fail_count++;
              if (ping_fail_count >= 3) {
                state = AGENT_DISCONNECTED;
                ping_fail_count = 0;
              }
            } else {
              ping_fail_count = 0;
            }
          }
        }
      }
      break;

    case AGENT_DISCONNECTED:
      destroyEntities();
      state = WAITING_AGENT;
      stopMotor();
      myservo.write(90);
      resetSafetyOverride();
      break;
  }

  // Non-blocking Ultrasonic Trigger
  static unsigned long last_ultrasonic_trigger = 0;
  if (now - last_ultrasonic_trigger >= ULTRASONIC_INTERVAL_MS) {
    if (!trig_pulse_sent) {
      triggerUltrasonicNonBlocking();
      last_ultrasonic_trigger = now;
    }
  }

  // Non-blocking Ultrasonic Echo Processing & Safety Override
  // Only evaluate safety state when a new measurement cycle finishes
  if (processUltrasonicNonBlocking()) {
    updateObstacleSafety();
  }


  // Motor speed & PID
  if (now - pid_last_time >= PID_INTERVAL) {
    pid_last_time = now;

    measureSpeed();

    if (isSafetyStopActive()) {
      // Local safety override active: obstacle closer than threshold (< 20 cm)
      setMotorPWM(0);
      speed_integral = 0;
      speed_output = 0;
      speed_target = 0;
    } else {
      if (control_mode == 1) {
        updateSpeedPID();
      }
      else if (control_mode == 2) {
        updateMoveAtSpeed();
      }
    }
  }

  // Non-blocking motor status publisher (Best-Effort QoS)
  publishMotorStatus();

  // Non-blocking dynamic brake manager
  updateBrake();

  delayMicroseconds(100);
}
