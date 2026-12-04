#ifndef ULTRASONIC_SAFETY_H
#define ULTRASONIC_SAFETY_H

#include <Arduino.h>

// =============================================================================
// Ultrasonic Safety Override Configuration
// =============================================================================

// Pins as defined in the project documentation:
// TRIG: GPIO 27 (Digital Output)
// ECHO: GPIO 26 (Interrupt Input on CHANGE)
#define ULTRASONIC_TRIG_PIN 27
#define ULTRASONIC_ECHO_PIN 26

// Distance threshold for obstacle safety stop (in centimeters)
// Base threshold at low speed is 20 cm.
#define OBSTACLE_STOP_THRESHOLD_CM 20

// Hysteresis margin (in centimeters)
// To prevent rapid start/stop chattering when hovering around threshold:
#define OBSTACLE_HYSTERESIS_CM 3

// Ultrasonic measurement sampling interval (in milliseconds)
// 60 ms (~16.6 Hz) provides fast obstacle detection while keeping CPU usage minimal
// and leaving ample margin after the 30 ms maximum echo timeout.
#define ULTRASONIC_INTERVAL_MS 60

// Speed of sound at ~20°C in cm/us
#define ULTRASONIC_SPEED_OF_SOUND 0.0343f

// Calibration factor (default 1.0; adjust if physical measurements deviate)
#define ULTRASONIC_CALIBRATION_FACTOR 1.0f

// Buffer size for storing the latest Jetson motor command
#define JETSON_CMD_BUF_SIZE 64

// =============================================================================
// External Declarations from Main Controller
// =============================================================================
void setMotorPWM(int pwm);
void triggerBrake();
void processMotorCommand(const char* input);
bool isMicroRosConnected();
bool verifyAgentAlive();
extern int control_mode;
extern float speed_target;
extern float speed_desired;
extern float speed_integral;
extern int speed_output;
extern float current_rpm;

// Speed-adaptive stopping distance:
// Threshold scales smoothly from 20 cm at 0-100 RPM up to 30 cm at 500 RPM.
// This gives high-speed momentum ample distance to safely stop without gearbox stress.
inline float getObstacleStopThreshold() {
  float spd = abs(current_rpm);
  if (spd > 500.0f) spd = 500.0f;
  return OBSTACLE_STOP_THRESHOLD_CM + (spd / 500.0f) * 10.0f;
}


// =============================================================================
// Ultrasonic State Variables
// =============================================================================
volatile unsigned long echo_pulse_start = 0;
volatile unsigned long echo_pulse_end = 0;
volatile bool echo_pulse_done = false;

bool trig_pulse_sent = false;
unsigned long last_trigger_timestamp = 0;
int16_t current_distance_cm = -1;

// Safety override state
bool safety_stop_active = false;
uint8_t clear_confirmation_count = 0;
uint8_t timeout_confirmation_count = 0;

// Stored latest Jetson command for automatic resumption
char latest_jetson_command[JETSON_CMD_BUF_SIZE] = "x";
bool has_received_jetson_cmd = false;

// =============================================================================
// Interrupt Service Routine for Ultrasonic Echo
// =============================================================================
void IRAM_ATTR ultrasonicEchoISR() {
  if (digitalRead(ULTRASONIC_ECHO_PIN) == HIGH) {
    echo_pulse_start = micros();
  } else {
    echo_pulse_end = micros();
    echo_pulse_done = true;
  }
}

// =============================================================================
// Non-Blocking Ultrasonic Trigger
// =============================================================================
void triggerUltrasonicNonBlocking() {
  echo_pulse_done = false;
  trig_pulse_sent = true;
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(ULTRASONIC_TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);
  last_trigger_timestamp = millis();
}

// =============================================================================
// Non-Blocking Ultrasonic Echo Processor
// =============================================================================
// Returns true ONLY when a measurement cycle finishes (valid distance or timeout).
bool processUltrasonicNonBlocking() {
  if (!trig_pulse_sent) return false;

  if (echo_pulse_done) {
    unsigned long duration = echo_pulse_end - echo_pulse_start;

    // Valid duration for HC-SR04: ~116 us (2 cm) to ~23300 us (400 cm)
    if (duration > 0 && duration < 25000) {
      float raw = (duration * ULTRASONIC_SPEED_OF_SOUND) / 2.0f;
      raw = raw * ULTRASONIC_CALIBRATION_FACTOR;

      if (raw < 2.0f) raw = 2.0f;
      if (raw > 400.0f) raw = 400.0f;

      current_distance_cm = (int16_t)raw;
    } else {
      current_distance_cm = -1;
    }
    trig_pulse_sent = false;
    return true; // New measurement complete!
  }
  else if (millis() - last_trigger_timestamp > 30) {
    current_distance_cm = -1;
    trig_pulse_sent = false;
    return true; // New measurement complete (timeout)!
  }

  return false;
}

// =============================================================================
// Reset Safety Override (e.g. when micro-ROS disconnects or closes)
// =============================================================================
void resetSafetyOverride() {
  safety_stop_active = false;
  clear_confirmation_count = 0;
  timeout_confirmation_count = 0;
  has_received_jetson_cmd = false;
  strncpy(latest_jetson_command, "x", JETSON_CMD_BUF_SIZE);
  latest_jetson_command[JETSON_CMD_BUF_SIZE - 1] = '\0';
  control_mode = 0;
  speed_desired = 0;
  speed_target = 0;
  triggerBrake();
  speed_integral = 0;
  speed_output = 0;
}

// =============================================================================
// Safety Override Evaluation Logic
// =============================================================================
// Only called when a new measurement cycle finishes.
void updateObstacleSafety() {
  // Always guard: if micro-ROS is not actively connected, enforce stop and never resume
  if (!isMicroRosConnected()) {
    triggerBrake();
    speed_integral = 0;
    speed_output = 0;
    return;
  }

  float stop_threshold = getObstacleStopThreshold();
  float resume_threshold = stop_threshold + OBSTACLE_HYSTERESIS_CM;

  // Check if an obstacle is closer than the speed-adaptive stop threshold
  if (current_distance_cm > 0 && current_distance_cm < (int16_t)stop_threshold) {
    clear_confirmation_count = 0;
    timeout_confirmation_count = 0;

    if (!safety_stop_active) {
      safety_stop_active = true;
      // Immediately trigger dynamic brake (electromagnetic damping) to prevent rolling forward
      triggerBrake();
      speed_integral = 0;
      speed_output = 0;
      speed_target = 0;
    }
  }
  // Obstacle cleared via valid safe distance
  else if (current_distance_cm >= (int16_t)resume_threshold) {
    timeout_confirmation_count = 0;
    if (safety_stop_active) {
      clear_confirmation_count++;

      // Require 2 consecutive confirmed clear readings (~120 ms)
      if (clear_confirmation_count >= 2) {
        // Before resuming motors, verify the micro-ROS agent is actually still alive!
        if (!verifyAgentAlive()) {
          resetSafetyOverride();
          return;
        }

        safety_stop_active = false;
        clear_confirmation_count = 0;

        // Resume the latest Jetson command stored while stopped
        if (has_received_jetson_cmd) {
          processMotorCommand(latest_jetson_command);
        }
      }
    } else {
      clear_confirmation_count = 0;
    }
  }
  // Timeout / open space (-1)
  else if (current_distance_cm == -1) {
    clear_confirmation_count = 0;
    if (safety_stop_active) {
      // While stopped, an obstacle might have an acoustic deflection for 1 cycle.
      // Require 3 consecutive timeouts (~180 ms) to confirm the obstacle is truly gone.
      timeout_confirmation_count++;
      if (timeout_confirmation_count >= 3) {
        // Before resuming motors, verify the micro-ROS agent is actually still alive!
        if (!verifyAgentAlive()) {
          resetSafetyOverride();
          return;
        }

        safety_stop_active = false;
        timeout_confirmation_count = 0;

        if (has_received_jetson_cmd) {
          processMotorCommand(latest_jetson_command);
        }
      }
    }
  }
}


// =============================================================================
// Jetson Command Interceptor / Safety Layer
// =============================================================================
void handleJetsonMotorCommand(const char* cmd) {
  if (cmd == NULL || strlen(cmd) == 0) return;

  // Store the latest Jetson command safely
  strncpy(latest_jetson_command, cmd, JETSON_CMD_BUF_SIZE - 1);
  latest_jetson_command[JETSON_CMD_BUF_SIZE - 1] = '\0';
  has_received_jetson_cmd = true;

  // Check if this is an explicit stop command: 'x', or 's 0', or 's 0.0'
  bool is_explicit_stop = (cmd[0] == 'x');
  if (cmd[0] == 's') {
    const char* p = strchr(cmd, ' ');
    if (p != NULL && atof(p + 1) == 0.0f) {
      is_explicit_stop = true;
    }
  }

  if (safety_stop_active) {
    if (is_explicit_stop || cmd[0] == 'r') {
      // Apply stop/reset immediately to internal controller modes
      processMotorCommand(cmd);
      triggerBrake();
      speed_integral = 0;
      speed_output = 0;
      speed_target = 0;
      speed_desired = 0;
    } else {
      // For movement commands, keep motors stopped physically while obstacle is present
      triggerBrake();
      speed_integral = 0;
      speed_output = 0;
      speed_target = 0;
    }
  } else {
    // Path is clear: execute command immediately
    processMotorCommand(latest_jetson_command);
  }
}

// =============================================================================
// Helper accessors
// =============================================================================
inline bool isSafetyStopActive() {
  return safety_stop_active;
}

inline int16_t getUltrasonicDistance() {
  return current_distance_cm;
}

// =============================================================================
// Ultrasonic Hardware Initialization
// =============================================================================
void initUltrasonicSafety() {
  pinMode(ULTRASONIC_TRIG_PIN, OUTPUT);
  pinMode(ULTRASONIC_ECHO_PIN, INPUT);
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);
  attachInterrupt(digitalPinToInterrupt(ULTRASONIC_ECHO_PIN), ultrasonicEchoISR, CHANGE);
}

#endif // ULTRASONIC_SAFETY_H
