#ifndef ULTRASONIC_SAFETY_H
#define ULTRASONIC_SAFETY_H

#include <Arduino.h>

#define ULTRASONIC_TRIG_PIN 27
#define ULTRASONIC_ECHO_PIN 26

#define OBSTACLE_STOP_CM 20
#define OBSTACLE_RESUME_CM 23
#define ULTRASONIC_INTERVAL_MS 60
#define ULTRASONIC_TIMEOUT_MS 30
#define ULTRASONIC_CLEAR_COUNT 2
#define ULTRASONIC_TIMEOUT_CLEAR_COUNT 3

// HC-SR04 valid echo duration: 2 cm (~116 us) to 400 cm (~23.3 ms).
#define ULTRASONIC_MAX_ECHO_US 25000UL
#define ULTRASONIC_SPEED_OF_SOUND 0.0343f

static portMUX_TYPE ultrasonic_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile unsigned long echo_start_us = 0;
static volatile unsigned long echo_end_us = 0;
static volatile bool echo_ready = false;

static bool trig_pending = false;
static unsigned long last_trigger_ms = 0;
static int16_t ultrasonic_distance_cm = -1;
static bool obstacle_blocked = false;
static uint8_t clear_count = 0;
static uint8_t timeout_clear_count = 0;

void IRAM_ATTR ultrasonicEchoISR() {
  portENTER_CRITICAL_ISR(&ultrasonic_mux);
  if (digitalRead(ULTRASONIC_ECHO_PIN) == HIGH) {
    echo_start_us = micros();
  } else {
    echo_end_us = micros();
    echo_ready = true;
  }
  portEXIT_CRITICAL_ISR(&ultrasonic_mux);
}

static inline void initUltrasonic() {
  pinMode(ULTRASONIC_TRIG_PIN, OUTPUT);
  pinMode(ULTRASONIC_ECHO_PIN, INPUT);
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);
  attachInterrupt(digitalPinToInterrupt(ULTRASONIC_ECHO_PIN), ultrasonicEchoISR, CHANGE);
}

static inline void resetUltrasonicSafety() {
  obstacle_blocked = false;
  clear_count = 0;
  timeout_clear_count = 0;
}

static inline int16_t getUltrasonicDistanceCm() {
  return ultrasonic_distance_cm;
}

static inline bool isObstacleBlocked() {
  return obstacle_blocked;
}

static inline void evaluateObstacleState() {
  if (ultrasonic_distance_cm > 0 && ultrasonic_distance_cm < OBSTACLE_STOP_CM) {
    clear_count = 0;
    timeout_clear_count = 0;
    obstacle_blocked = true;
    return;
  }

  if (ultrasonic_distance_cm >= OBSTACLE_RESUME_CM) {
    timeout_clear_count = 0;
    if (obstacle_blocked) {
      clear_count++;
      if (clear_count >= ULTRASONIC_CLEAR_COUNT) {
        obstacle_blocked = false;
        clear_count = 0;
      }
    }
    return;
  }

  if (ultrasonic_distance_cm == -1) {
    clear_count = 0;
    if (obstacle_blocked) {
      // Require consecutive timeouts so a single deflected echo does not release the stop.
      timeout_clear_count++;
      if (timeout_clear_count >= ULTRASONIC_TIMEOUT_CLEAR_COUNT) {
        obstacle_blocked = false;
        timeout_clear_count = 0;
      }
    }
  }
}

static inline void updateUltrasonic() {
  unsigned long now = millis();

  if (!trig_pending && (now - last_trigger_ms >= ULTRASONIC_INTERVAL_MS)) {
    portENTER_CRITICAL(&ultrasonic_mux);
    echo_ready = false;
    portEXIT_CRITICAL(&ultrasonic_mux);

    digitalWrite(ULTRASONIC_TRIG_PIN, LOW);
    delayMicroseconds(2);
    digitalWrite(ULTRASONIC_TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(ULTRASONIC_TRIG_PIN, LOW);

    trig_pending = true;
    last_trigger_ms = now;
    return;
  }

  if (!trig_pending) return;

  bool has_echo = false;
  unsigned long start_us = 0;
  unsigned long end_us = 0;

  portENTER_CRITICAL(&ultrasonic_mux);
  if (echo_ready) {
    has_echo = true;
    start_us = echo_start_us;
    end_us = echo_end_us;
    echo_ready = false;
  }
  portEXIT_CRITICAL(&ultrasonic_mux);

  if (has_echo) {
    unsigned long duration_us = end_us - start_us;
    if (duration_us > 0 && duration_us < ULTRASONIC_MAX_ECHO_US) {
      float cm = (duration_us * ULTRASONIC_SPEED_OF_SOUND) * 0.5f;
      if (cm < 2.0f) cm = 2.0f;
      if (cm > 400.0f) cm = 400.0f;
      ultrasonic_distance_cm = (int16_t)cm;
    } else {
      ultrasonic_distance_cm = -1;
    }
    trig_pending = false;
    evaluateObstacleState();
  } else if (now - last_trigger_ms > ULTRASONIC_TIMEOUT_MS) {
    ultrasonic_distance_cm = -1;
    trig_pending = false;
    evaluateObstacleState();
  }
}

#endif
