#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <ESP32Servo.h>
#include <ESP32PWM.h>
#include <math.h>
#include "ultrasonic_safety.h"
#include "web_ui.h"

#if __has_include("secrets.h")
#include "secrets.h"
#endif

#ifndef WIFI_SSID
#define WIFI_SSID "YOUR_WIFI_NAME"
#endif
#ifndef WIFI_PASS
#define WIFI_PASS "YOUR_WIFI_PASSWORD"
#endif

const char* MDNS_HOST = "esp32-robot";

const char* AP_SSID = "ESP32-Robot";
const char* AP_PASS = "robot1234";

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
#define CLIENT_FAILSAFE_MS 3000

struct PidConfig {
  float pwm_min_run;
  float kf;
  float kp;
  float ki;
  float ema_alpha;
  float accel_rpm_per_sec;
};

PidConfig cfg = {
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

WebServer server(80);
Servo steering_servo;

portMUX_TYPE encoder_mux = portMUX_INITIALIZER_UNLOCKED;
volatile long encoder_ticks = 0;
volatile int last_enc_a = 0;
volatile int last_enc_b = 0;

ControlMode control_mode = MODE_STOPPED;
int current_pwm = 0;
int raw_pwm_target = 0;

float current_rpm = 0.0f;
float speed_desired = 0.0f;
float speed_target = 0.0f;
float speed_integral = 0.0f;
long prev_speed_ticks = 0;
unsigned long prev_speed_us = 0;
unsigned long last_pid_ms = 0;

long position_target = 0;
float move_cruise_rpm = 60.0f;
int8_t move_direction = 1;

bool is_braking = false;
unsigned long brake_start_ms = 0;

int8_t servo_angle_step = 0;
bool led_left_on = false;
bool led_right_on = false;
bool led_front_on = false;
bool safety_enabled = false;
unsigned long last_http_activity_ms = 0;

static inline void writeMotorDuty(int duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcWriteChannel(PWM_CHANNEL, duty);
#else
  ledcWrite(PWM_CHANNEL, duty);
#endif
}

long getEncoderTicks() {
  portENTER_CRITICAL(&encoder_mux);
  long val = encoder_ticks;
  portEXIT_CRITICAL(&encoder_mux);
  return val;
}

void resetEncoderTicks() {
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

void setMotorPWM(int pwm) {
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

void triggerBrake() {
  is_braking = true;
  brake_start_ms = millis();
  current_pwm = 0;
  digitalWrite(MOTOR_IN1_PIN, HIGH);
  digitalWrite(MOTOR_IN2_PIN, HIGH);
  writeMotorDuty(255);
}

void updateBrake() {
  if (is_braking && (millis() - brake_start_ms >= BRAKE_DURATION_MS)) {
    is_braking = false;
    digitalWrite(MOTOR_IN1_PIN, LOW);
    digitalWrite(MOTOR_IN2_PIN, LOW);
    writeMotorDuty(0);
  }
}

void stopMotor(bool with_brake) {
  control_mode = MODE_STOPPED;
  raw_pwm_target = 0;
  speed_desired = 0.0f;
  speed_target = 0.0f;
  speed_integral = 0.0f;
  if (with_brake) {
    triggerBrake();
  } else {
    is_braking = false;
    setMotorPWM(0);
  }
}

void startRawPwmMode(int pwm) {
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
  setMotorPWM(pwm);
}

void startSpeedMode(float rpm) {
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

void startMoveCm(float cm, float rpm) {
  float speed_mag = fabsf(rpm);
  if (speed_mag < 5.0f) speed_mag = 60.0f;
  if (speed_mag > MAX_PID_RPM) speed_mag = MAX_PID_RPM;

  resetEncoderTicks();
  prev_speed_ticks = 0;
  speed_integral = 0.0f;
  speed_target = 0.0f;
  raw_pwm_target = 0;

  float degrees = cm / CM_PER_DEGREE;
  position_target = (long)((degrees / 360.0f) * (float)TICKS_PER_REV);
  move_cruise_rpm = speed_mag;
  move_direction = (position_target >= 0) ? 1 : -1;

  if (labs(position_target) <= POSITION_TOLERANCE_TICKS) {
    stopMotor(true);
    return;
  }
  control_mode = MODE_POSITION;
}

void measureSpeed() {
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

void updateSpeedPID(float dt_sec) {
  float max_step = cfg.accel_rpm_per_sec * dt_sec;
  if (speed_target < speed_desired) {
    speed_target = fminf(speed_target + max_step, speed_desired);
  } else if (speed_target > speed_desired) {
    speed_target = fmaxf(speed_target - max_step, speed_desired);
  }

  if (fabsf(speed_target) < 0.5f && fabsf(speed_desired) < 0.5f) {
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

void updatePositionControl(float dt_sec) {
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

  speed_desired = (float)move_direction * target_mag;
  updateSpeedPID(dt_sec);
}

bool isForwardMotionRequested() {
  if (control_mode == MODE_RAW_PWM) return raw_pwm_target > 0;
  if (control_mode == MODE_SPEED_PID) return speed_desired > 0.0f;
  if (control_mode == MODE_POSITION) return (position_target - getEncoderTicks()) > 0;
  return false;
}

void applyServoStep(int step) {
  if (step < -6) step = -6;
  if (step > 6) step = 6;
  servo_angle_step = (int8_t)step;
  // Steering linkage is physically reversed: negative steps increase angle (left), positive decrease (right).
  steering_servo.write(90 - servo_angle_step * 10);
}

void applyLed(const String& which, bool on) {
  if (which == "left") {
    led_left_on = on;
    digitalWrite(LEFT_LED_PIN, on ? HIGH : LOW);
  } else if (which == "right") {
    led_right_on = on;
    digitalWrite(RIGHT_LED_PIN, on ? HIGH : LOW);
  } else if (which == "front") {
    led_front_on = on;
    digitalWrite(FRONT_LED_PIN, on ? HIGH : LOW);
  }
}

void sendStatusJson() {
  char buf[384];
  long ticks = getEncoderTicks();
  int16_t dist = getUltrasonicDistanceCm();
  bool blocked = safety_enabled && isObstacleBlocked();

  snprintf(
    buf,
    sizeof(buf),
    "{\"rpm\":%.2f,\"target\":%.2f,\"desired\":%.2f,\"pwm\":%d,\"ticks\":%ld,"
    "\"dist\":%d,\"blocked\":%s,\"mode\":%d,\"servo\":%d,"
    "\"leftLed\":%s,\"rightLed\":%s,\"frontLed\":%s,\"safety\":%s,"
    "\"cfg\":{\"minPwm\":%.1f,\"kf\":%.2f,\"kp\":%.2f,\"ki\":%.2f,\"alpha\":%.2f,\"accel\":%.0f}}",
    current_rpm,
    speed_target,
    speed_desired,
    current_pwm,
    ticks,
    (int)dist,
    blocked ? "true" : "false",
    (int)control_mode,
    (int)servo_angle_step,
    led_left_on ? "true" : "false",
    led_right_on ? "true" : "false",
    led_front_on ? "true" : "false",
    safety_enabled ? "true" : "false",
    cfg.pwm_min_run,
    cfg.kf,
    cfg.kp,
    cfg.ki,
    cfg.ema_alpha,
    cfg.accel_rpm_per_sec
  );
  server.send(200, "application/json", buf);
}

void handleRoot() {
  last_http_activity_ms = millis();
  server.send_P(200, "text/html", INDEX_HTML);
}

void handleStatus() {
  last_http_activity_ms = millis();
  sendStatusJson();
}

void handleCmd() {
  last_http_activity_ms = millis();
  String type = server.arg("type");

  if (type == "stop") {
    stopMotor(true);
  } else if (type == "reset") {
    stopMotor(false);
    resetEncoderTicks();
    prev_speed_ticks = 0;
    current_rpm = 0.0f;
  } else if (type == "speed") {
    startSpeedMode(server.arg("rpm").toFloat());
  } else if (type == "pwm") {
    startRawPwmMode(server.arg("val").toInt());
  } else if (type == "move") {
    float cm = server.arg("cm").toFloat();
    float rpm = server.hasArg("rpm") ? server.arg("rpm").toFloat() : 60.0f;
    startMoveCm(cm, rpm);
  } else if (type == "servo") {
    applyServoStep(server.arg("angle").toInt());
  } else if (type == "led") {
    applyLed(server.arg("which"), server.arg("on").toInt() != 0);
  } else if (type == "safety") {
    safety_enabled = (server.arg("en").toInt() != 0);
    if (!safety_enabled) resetUltrasonicSafety();
  } else {
    server.send(400, "application/json", "{\"ok\":false,\"error\":\"unknown_cmd\"}");
    return;
  }

  server.send(200, "application/json", "{\"ok\":true}");
}

static inline float clampFloat(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

void handleTune() {
  last_http_activity_ms = millis();
  if (server.hasArg("minPwm")) cfg.pwm_min_run = clampFloat(server.arg("minPwm").toFloat(), 0.0f, 200.0f);
  if (server.hasArg("kf")) cfg.kf = clampFloat(server.arg("kf").toFloat(), 0.0f, 5.0f);
  if (server.hasArg("kp")) cfg.kp = clampFloat(server.arg("kp").toFloat(), 0.0f, 10.0f);
  if (server.hasArg("ki")) cfg.ki = clampFloat(server.arg("ki").toFloat(), 0.0f, 10.0f);
  if (server.hasArg("alpha")) cfg.ema_alpha = clampFloat(server.arg("alpha").toFloat(), 0.1f, 1.0f);
  if (server.hasArg("accel")) cfg.accel_rpm_per_sec = clampFloat(server.arg("accel").toFloat(), 20.0f, 3000.0f);
  sendStatusJson();
}

void connectWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("Connecting to WiFi '%s'", WIFI_SSID);

  unsigned long start_ms = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - start_ms < 10000)) {
    delay(250);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("WiFi connected. Open on phone: http://");
    Serial.println(WiFi.localIP());
    if (MDNS.begin(MDNS_HOST)) {
      Serial.printf("mDNS active: http://%s.local\n", MDNS_HOST);
    }
    return;
  }

  WiFi.disconnect(true);
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.printf("WiFi STA failed. SoftAP started: SSID='%s' PASS='%s'\n", AP_SSID, AP_PASS);
  Serial.print("Open on phone: http://");
  Serial.println(WiFi.softAPIP());
}

void setup() {
  Serial.begin(115200);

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
  connectWiFi();

  server.on("/", HTTP_GET, handleRoot);
  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/cmd", HTTP_POST, handleCmd);
  server.on("/api/tune", HTTP_POST, handleTune);
  server.onNotFound([]() {
    server.send(404, "text/plain", "Not found");
  });
  server.begin();

  prev_speed_us = micros();
  last_pid_ms = millis();
  last_http_activity_ms = millis();
}

void loop() {
  server.handleClient();
  updateUltrasonic();

  if (control_mode == MODE_POSITION) {
    long remaining = (position_target - getEncoderTicks()) * move_direction;
    if (remaining <= POSITION_TOLERANCE_TICKS) {
      stopMotor(true);
    }
  }

  unsigned long now_ms = millis();

  if (control_mode != MODE_STOPPED && (now_ms - last_http_activity_ms > CLIENT_FAILSAFE_MS)) {
    stopMotor(true);
  }

  unsigned long elapsed_ms = now_ms - last_pid_ms;
  if (elapsed_ms >= PID_INTERVAL_MS) {
    last_pid_ms = now_ms;
    float dt_sec = elapsed_ms / 1000.0f;
    if (dt_sec < 0.005f) dt_sec = 0.005f;
    if (dt_sec > 0.2f) dt_sec = 0.2f;

    measureSpeed();

    // Only block forward motion when obstacle safety is enabled; reversing remains allowed.
    if (safety_enabled && isObstacleBlocked() && isForwardMotionRequested()) {
      speed_integral = 0.0f;
      speed_target = 0.0f;
      if (!is_braking && current_pwm != 0) {
        triggerBrake();
      }
    } else if (control_mode == MODE_RAW_PWM) {
      setMotorPWM(raw_pwm_target);
    } else if (control_mode == MODE_SPEED_PID) {
      updateSpeedPID(dt_sec);
    } else if (control_mode == MODE_POSITION) {
      updatePositionControl(dt_sec);
    }
  }

  updateBrake();
}
