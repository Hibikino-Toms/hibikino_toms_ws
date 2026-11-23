// BENCH ONLY: disconnect the motor from the rack/robot and secure it.
// This sketch deliberately reads SPEED but stops F when the NC home switch opens.
// Use bench_limit_control.py. It sends B-prefixed commands every 50 ms.
#include <Arduino.h>
#include <stdio.h>

constexpr int LIMIT_PIN = 16; // NC -> GP16, COM -> GND.
bool limitActive = true;
unsigned long limitClosedAt = 0;
bool limitWasOpen = true;
void readLimit() {
  unsigned long now = millis();
  bool open = digitalRead(LIMIT_PIN) == HIGH;
  if (open) {
    limitActive = true;
    limitClosedAt = now;
  } else {
    if (limitWasOpen) limitClosedAt = now;
    if (now - limitClosedAt >= 50) limitActive = false;
  }
  limitWasOpen = open;
}

constexpr int SPEED_PIN = 17;  // C1815 collector, pulled up to 3.3 V externally.
constexpr unsigned long REPORT_MS = 500;
volatile uint32_t speedPulses = 0;
uint32_t previousPulses = 0;
unsigned long lastReportAt = 0;

void countSpeedPulse() {
  ++speedPulses;
}

void reportSpeed() {
  unsigned long now = millis();
  unsigned long elapsed = now - lastReportAt;
  if (elapsed < REPORT_MS) return;
  noInterrupts();
  uint32_t count = speedPulses;
  interrupts();
  uint32_t delta = count - previousPulses;
  lastReportAt = now;
  previousPulses = count;
  // One short write only, and only when there is room in the USB TX buffer.
  char report[64];
  int len = snprintf(report, sizeof(report), "P,%lu,%lu,%lu\nL,%d\n",
                     static_cast<unsigned long>(count),
                     static_cast<unsigned long>(delta), elapsed, limitActive ? 1 : 0);
  if (len > 0 && len < static_cast<int>(sizeof(report)) &&
      Serial.availableForWrite() >= len) {
    Serial.write(reinterpret_cast<const uint8_t *>(report), len);
  }
}

constexpr int F_PIN = 14;  // GP14 -> transistor -> CN2 pin 1 (CW)
constexpr int R_PIN = 15;  // GP15 -> transistor -> CN2 pin 2 (CCW)
constexpr unsigned long MAX_RUN_MS = 10000;
constexpr unsigned long REST_MS = 5000;
constexpr unsigned long LINK_TIMEOUT_MS = 250;

bool running = false;
bool resting = false;
bool released = false;
unsigned long startedAt = 0;
unsigned long stoppedAt = 0;
unsigned long lastCommandAt = 0;
char motion = 0;
char line[2];
unsigned int used = 0;
bool overflow = false;

void outputsOff() {
  digitalWrite(F_PIN, LOW);
  digitalWrite(R_PIN, LOW);
  digitalWrite(LED_BUILTIN, LOW);
}

void stopTest() {
  outputsOff();
  released = false;
  if (!running) return;
  running = false;
  resting = true;
  stoppedAt = millis();
}

void handleCommand(char command) {
  if (command == '?') {
    stopTest();
    if (Serial.availableForWrite() >= 20) Serial.println("BENCH_LIMIT_V3");
    return;
  }
  if (command == 'S' || command == 'X') {
    stopTest();
    released = command == 'S' && !resting;
    return;
  }
  readLimit();
  if (command == 'F' && limitActive) { stopTest(); return; }
  int pin;
  if (command == 'F') pin = F_PIN;
  else if (command == 'R') pin = R_PIN;
  else { stopTest(); return; }

  if (running) {
    if (command == motion) lastCommandAt = millis();
    else stopTest();  // Do not reverse directly.
    return;
  }
  if (resting || !released) return;

  outputsOff();
  released = false;
  startedAt = lastCommandAt = millis();
  motion = command;
  running = true;
  digitalWrite(pin, HIGH);
  digitalWrite(LED_BUILTIN, HIGH);
}

void setup() {
  digitalWrite(F_PIN, LOW);
  digitalWrite(R_PIN, LOW);
  pinMode(F_PIN, OUTPUT);
  pinMode(R_PIN, OUTPUT);
  pinMode(LED_BUILTIN, OUTPUT);
  outputsOff();
  pinMode(LIMIT_PIN, INPUT_PULLUP);
  pinMode(SPEED_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(SPEED_PIN), countSpeedPulse, RISING);
  lastReportAt = millis();
  Serial.begin(115200);
}

void loop() {
  unsigned long now = millis();
  readLimit();
  if (running && motion == 'F' && limitActive) stopTest();
  if (!Serial) {
    if (running || released) stopTest();
    used = 0;
    overflow = false;
    return;
  }
  if (running && (now - lastCommandAt >= LINK_TIMEOUT_MS ||
                  now - startedAt >= MAX_RUN_MS)) stopTest();
  // stopTest() may have set stoppedAt after the initial millis() sample.
  if (resting && millis() - stoppedAt >= REST_MS) resting = false;

  // Bound the receive work so the stop timer is checked even under heavy input.
  for (int n = 0; n < 16 && Serial.available(); ++n) {
    char incoming = Serial.read();
    if (incoming == '\r') continue;
    if (incoming == '\n') {
      if (!overflow && used == 2 && line[0] == 'B') handleCommand(line[1]);
      else stopTest();
      used = 0;
      overflow = false;
    } else if (used >= sizeof(line)) {
      overflow = true;
    } else {
      line[used++] = incoming;
    }
  }
  reportSpeed();
}
