#ifndef ULTRASONIC_SAFETY_H
#define ULTRASONIC_SAFETY_H

#include <Arduino.h>
#include <math.h>

#define ULTRASONIC_TRIG_PIN 27
#define ULTRASONIC_ECHO_PIN 26

#define DEFAULT_SAFETY_STOP_CM 20
#define OBSTACLE_HYSTERESIS_CM 3
#define CREEP_ZONE_EXTRA_CM 15
#define CREEP_MIN_RPM 40.0f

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
static uint32_t ultrasonic_seq = 0;

static int16_t safety_stop_cm = DEFAULT_SAFETY_STOP_CM;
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

static inline void setSafetyStopCm(int16_t cm) {
  if (cm < 0) cm = 0;
  if (cm > 150) cm = 150;
  safety_stop_cm = cm;
  if (safety_stop_cm == 0) {
    resetUltrasonicSafety();
  }
}

static inline int16_t getSafetyStopCm() {
  return safety_stop_cm;
}

static inline int16_t getUltrasonicDistanceCm() {
  return ultrasonic_distance_cm;
}

static inline uint32_t getUltrasonicSeq() {
  return ultrasonic_seq;
}

static inline bool isObstacleBlocked() {
  return (safety_stop_cm > 0) && obstacle_blocked;
}

static inline float getForwardSpeedLimitRpm(float requested_rpm) {
  if (safety_stop_cm <= 0 || requested_rpm <= 0.0f) {
    return requested_rpm;
  }
  if (obstacle_blocked) {
    return 0.0f;
  }
  if (ultrasonic_distance_cm > 0 && ultrasonic_distance_cm < safety_stop_cm + CREEP_ZONE_EXTRA_CM) {
    float ratio = (float)(ultrasonic_distance_cm - safety_stop_cm) / (float)CREEP_ZONE_EXTRA_CM;
    if (ratio < 0.0f) ratio = 0.0f;
    if (ratio > 1.0f) ratio = 1.0f;
    float min_creep = fminf(requested_rpm, CREEP_MIN_RPM);
    float cap = min_creep + ratio * (requested_rpm - min_creep);
    return fminf(requested_rpm, cap);
  }
  return requested_rpm;
}

static inline void evaluateObstacleState() {
  if (safety_stop_cm <= 0) {
    resetUltrasonicSafety();
    return;
  }

  int16_t resume_cm = safety_stop_cm + OBSTACLE_HYSTERESIS_CM;

  if (ultrasonic_distance_cm > 0 && ultrasonic_distance_cm < safety_stop_cm) {
    clear_count = 0;
    timeout_clear_count = 0;
    obstacle_blocked = true;
    return;
  }

  if (ultrasonic_distance_cm >= resume_cm) {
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
    ultrasonic_seq++;
    evaluateObstacleState();
  } else if (now - last_trigger_ms > ULTRASONIC_TIMEOUT_MS) {
    ultrasonic_distance_cm = -1;
    trig_pending = false;
    ultrasonic_seq++;
    evaluateObstacleState();
  }
}

#endif
