#include <Arduino.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

// Array order: LEFT, RIGHT. Hardware channel B=left, channel A=right.
constexpr uint8_t PWM_PIN[2] = {7, 4};
constexpr uint8_t IN1_PIN[2] = {15, 5}, IN2_PIN[2] = {16, 6};
constexpr uint8_t ENC_A[2] = {42, 1}, ENC_B[2] = {41, 2};
constexpr float CPR[2] = {367.5f, 367.4f};
constexpr float KP = 0.6f, KI = 1.0f, FF = 50.0f / 55.0f;
constexpr float MAX_RPM = 30.0f, RAMP_RPM_S = 60.0f;
constexpr int MAX_PWM = 80;
constexpr uint32_t CONTROL_MS = 100, WATCHDOG_MS = 350;

constexpr uint32_t USB_LOSS_MS = 20;
bool usbLossPending = false;
uint32_t usbLossStart = 0;

volatile int32_t counts[2] = {0, 0};
portMUX_TYPE countMux = portMUX_INITIALIZER_UNLOCKED;
int32_t previous[2] = {0, 0};
float requested[2] = {0, 0}, target[2] = {0, 0};
float rpm[2] = {0, 0}, integral[2] = {0, 0};
int duty[2] = {0, 0}, drivenDirection[2] = {0, 0};
uint8_t wrongDirection[2] = {0, 0};
uint32_t lastPulse[2] = {0, 0}, lastControl = 0, lastReport = 0;
uint32_t lastCommand = 0, lastSequence = 0;
bool armed = false, haveSequence = false;
char inputLine[96];
size_t inputLength = 0;

void ARDUINO_ISR_ATTR leftPulse() {
  int step = digitalRead(ENC_B[0]) ? 1 : -1;
  portENTER_CRITICAL_ISR(&countMux);
  counts[0] += step;
  portEXIT_CRITICAL_ISR(&countMux);
}
void ARDUINO_ISR_ATTR rightPulse() {
  int step = digitalRead(ENC_B[1]) ? -1 : 1;
  portENTER_CRITICAL_ISR(&countMux);
  counts[1] += step;
  portEXIT_CRITICAL_ISR(&countMux);
}
void readCounts(int32_t out[2]) {
  portENTER_CRITICAL(&countMux);
  out[0] = counts[0]; out[1] = counts[1];
  portEXIT_CRITICAL(&countMux);
}
void off(int i) {
  ledcWrite(PWM_PIN[i], 0);
  digitalWrite(IN1_PIN[i], LOW); digitalWrite(IN2_PIN[i], LOW);
  duty[i] = 0; integral[i] = 0; drivenDirection[i] = 0;
  wrongDirection[i] = 0;
}
void stopAll(bool disarm) {
  for (int i = 0; i < 2; ++i) {
    requested[i] = target[i] = 0;
    off(i);
  }
  if (disarm) {
    armed = false;
    usbLossPending = false;
  }
}
void fault(const char *reason) {
  stopAll(true);
  Serial.printf("FAULT %s\n", reason);
}
void handleLine(const char *line) {
  if (!strcmp(line, "STOP")) {
    stopAll(false); Serial.println("ACK STOP"); return;
  }
  if (!strcmp(line, "DISARM")) {
    stopAll(true); Serial.println("ACK DISARM"); return;
  }
  if (!strcmp(line, "ARM")) {
    stopAll(true);
    // Refuse arming while wheels are still visibly moving in feedback.
    if (fabsf(rpm[0]) > 5 || fabsf(rpm[1]) > 5) {
      Serial.println("ERR wheels moving"); return;
    }
    armed = true; haveSequence = false; lastCommand = millis();
    Serial.println("ACK ARM"); return;
  }
  unsigned long seq = 0;
  float left = 0, right = 0;
  char extra;
  if (sscanf(line, "V %lu %f %f %c", &seq, &left, &right, &extra) != 3 ||
      seq > UINT32_MAX || !isfinite(left) || !isfinite(right) ||
      fabsf(left) > MAX_RPM || fabsf(right) > MAX_RPM) {
    fault("invalid command"); return;
  }
  if (!armed) { Serial.println("ERR disarmed"); return; }
  if (haveSequence && seq <= lastSequence) {
    fault("stale sequence"); return;
  }
  // Do not reverse a moving wheel immediately. Host sends STOP first.
  for (int i = 0; i < 2; ++i) {
    float next = i == 0 ? left : right;
    if (next * rpm[i] < 0 && fabsf(rpm[i]) > 5) {
      fault("stop before reverse"); return;
    }
  }
  lastSequence = uint32_t(seq); haveSequence = true;
  lastCommand = millis();
  for (int i = 0; i < 2; ++i) {
    float next = i == 0 ? left : right;
    if (requested[i] == 0 && next != 0) lastPulse[i] = millis();
    requested[i] = next;
    if (next == 0) { target[i] = 0; off(i); }
  }
  Serial.printf("ACK V %lu\n", seq);
}
void setup() {
  for (int i = 0; i < 2; ++i) {
    const uint8_t pins[] = {PWM_PIN[i], IN1_PIN[i], IN2_PIN[i]};
    for (uint8_t pin : pins) { digitalWrite(pin, LOW); pinMode(pin, OUTPUT); }
  }
  Serial.begin(115200);
  bool ok0 = ledcAttach(PWM_PIN[0], 1000, 8);
  bool ok1 = ledcAttach(PWM_PIN[1], 1000, 8);
  if (!ok0 || !ok1) {
    Serial.println("FAULT PWM setup");
    while (true) delay(1000);
  }
  stopAll(true);
  for (int i = 0; i < 2; ++i) {
    pinMode(ENC_A[i], INPUT_PULLUP); pinMode(ENC_B[i], INPUT_PULLUP);
  }
  attachInterrupt(digitalPinToInterrupt(ENC_A[0]), leftPulse, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_A[1]), rightPulse, RISING);
  lastControl = lastReport = millis();
  Serial.println("READY WASD_V1 disarmed");
}
void loop() {
  // Bound serial work so input cannot starve the motor watchdog.
  for (int n = 0; n < 128 && Serial.available(); ++n) {
    char c = char(Serial.read());
    if (c == '\r') continue;
    if (c == '\n') {
      inputLine[inputLength] = '\0';
      if (inputLength) handleLine(inputLine);
      inputLength = 0;
    } else if (c < 32 || c > 126 || inputLength >= sizeof(inputLine) - 1) {
      inputLength = 0; fault("input framing");
    } else inputLine[inputLength++] = c;
  }
  uint32_t now = millis();
  if (armed) {
    const bool usbReady = static_cast<bool>(Serial);
    const uint32_t age = now - lastCommand;
    if (usbReady) {
      usbLossPending = false;
    } else if (!usbLossPending) {
      usbLossPending = true;
      usbLossStart = now;
    }
    const uint32_t usbLossAge = usbLossPending ? now - usbLossStart : 0;
    if (usbLossAge >= USB_LOSS_MS || age >= WATCHDOG_MS) {
      stopAll(true);
      Serial.printf("FAULT communication usb_ready=%d age_ms=%lu last_seq=%lu usb_low_ms=%lu\n",
                    usbReady ? 1 : 0, (unsigned long)age, (unsigned long)lastSequence,
                    (unsigned long)usbLossAge);
    }
  }
  uint32_t elapsed = now - lastControl;
  if (elapsed >= CONTROL_MS) {
    if (elapsed > 300) fault("control timing");
    int32_t current[2]; readCounts(current);
    float dt = elapsed / 1000.0f;
    for (int i = 0; i < 2; ++i) {
      int32_t delta = current[i] - previous[i]; previous[i] = current[i];
      rpm[i] = delta * 60.0f / CPR[i] / dt;
      if (!armed || requested[i] == 0) continue;
      if (delta != 0) lastPulse[i] = now;
      if (uint32_t(now - lastPulse[i]) >= 900) {
        fault(i == 0 ? "LEFT no pulses" : "RIGHT no pulses"); break;
      }
      float step = RAMP_RPM_S * dt;
      target[i] += constrain(requested[i] - target[i], -step, step);
      int direction = target[i] > 0 ? 1 : -1;
      if (drivenDirection[i] != direction) {
        off(i);
        digitalWrite(IN1_PIN[i], direction > 0 ? LOW : HIGH);
        digitalWrite(IN2_PIN[i], direction > 0 ? HIGH : LOW);
        drivenDirection[i] = direction;
      }
      if (direction * rpm[i] < -10) wrongDirection[i]++;
      else wrongDirection[i] = 0;
      if (wrongDirection[i] >= 3) { fault("encoder direction"); break; }
      float error = fabsf(target[i]) - direction * rpm[i];
      float candidate = constrain(integral[i] + KI * error * dt, -40.0f, 40.0f);
      float raw = FF * fabsf(target[i]) + KP * error + candidate;
      if (!((raw > MAX_PWM && error > 0) || (raw < 0 && error < 0)))
        integral[i] = candidate;
      raw = FF * fabsf(target[i]) + KP * error + integral[i];
      duty[i] = int(constrain(raw, 0.0f, float(MAX_PWM)));
      ledcWrite(PWM_PIN[i], duty[i]);
    }
    lastControl = now;
  }
  if (uint32_t(now - lastReport) >= 200) {
    int32_t current[2]; readCounts(current);
    Serial.printf("STATE %lu armed=%d | Left: target=%.1f rpm=%.1f pwm=%d count=%ld"
                  " | Right: target=%.1f rpm=%.1f pwm=%d count=%ld\n",
                  (unsigned long)now, armed ? 1 : 0,
                  requested[0], rpm[0], duty[0], (long)current[0],
                  requested[1], rpm[1], duty[1], (long)current[1]);
    lastReport = now;
  }
}
