#include <Arduino.h>
#include <string.h>

// ESP32-only waveform test. Connect GPIO4 to a measurement instrument,
// with the motor driver and the flywheel disconnected from this test.
constexpr uint8_t kPwmPin = 4;
constexpr uint32_t kPwmFrequencyHz = 2000;
constexpr uint8_t kPwmBits = 10;
constexpr uint32_t kMaxDuty = (1UL << kPwmBits) - 1;
constexpr unsigned long kTestDurationMs = 2000;

bool pwmReady = false;
unsigned dutyPercent = 0;
unsigned long testStartedMs = 0;
char command[16];
size_t commandLength = 0;
bool invalidLine = false;

void stopOutput() {
  dutyPercent = 0;
  if (pwmReady && !ledcWrite(kPwmPin, 0)) {
    ledcDetach(kPwmPin);
    pinMode(kPwmPin, OUTPUT);
    digitalWrite(kPwmPin, LOW);
    pwmReady = false;
  }
}

unsigned readDutyPercent(const char* value) {
  unsigned percent = 0;
  while (*value >= '0' && *value <= '9') {
    percent = percent * 10 + (*value++ - '0');
    if (percent > 99) {
      return 0;
    }
  }
  return *value == '\0' ? percent : 0;
}

void handleCommand() {
  if (strcmp(command, "STOP") == 0) {
    stopOutput();
    Serial.println(pwmReady ? "OK STOP" : "ERR PWM_UNAVAILABLE");
    return;
  }
  if (strcmp(command, "STATUS") == 0) {
    Serial.printf("PWM ready=%d duty_pct=%u freq_hz=%lu\n",
                  pwmReady, dutyPercent, static_cast<unsigned long>(kPwmFrequencyHz));
    return;
  }
  if (strncmp(command, "PWM ", 4) == 0) {
    const unsigned percent = readDutyPercent(command + 4);
    if (percent == 0) {
      Serial.println("ERR USE PWM 1..99");
      return;
    }
    if (!pwmReady || !ledcWrite(kPwmPin, (percent * kMaxDuty + 50) / 100)) {
      stopOutput();
      Serial.println("ERR PWM_UNAVAILABLE");
      return;
    }
    dutyPercent = percent;
    testStartedMs = millis();
    Serial.printf("OK PWM %u\n", dutyPercent);
    return;
  }
  Serial.println("ERR USE STATUS, PWM 1..99, STOP");
}

void setup() {
  pinMode(kPwmPin, OUTPUT);
  digitalWrite(kPwmPin, LOW);
  pwmReady = ledcAttach(kPwmPin, kPwmFrequencyHz, kPwmBits);
  stopOutput();
  Serial.begin(115200);
}

void loop() {
  if (dutyPercent != 0 && millis() - testStartedMs >= kTestDurationMs) {
    stopOutput();
  }

  const int incoming = Serial.read();
  if (incoming < 0) {
    return;
  }
  if (incoming == '\r' || incoming == '\n') {
    if (invalidLine) {
      Serial.println("ERR INVALID_LINE");
    } else if (commandLength != 0) {
      command[commandLength] = '\0';
      handleCommand();
    }
    commandLength = 0;
    invalidLine = false;
    return;
  }
  if (incoming < ' ' || incoming > '~' || commandLength == sizeof(command) - 1) {
    invalidLine = true;
  } else if (!invalidLine) {
    command[commandLength++] = static_cast<char>(incoming);
  }
}
