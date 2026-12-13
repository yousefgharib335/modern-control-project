#include <Arduino.h>
#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <util/atomic.h>

// Arduino Uno R3 pin assignments from the Furuta wiring diagram.
const uint8_t encoderA = 2;
const uint8_t encoderB = 3;
const uint8_t enableA = 6;
const uint8_t input1 = 7;
const uint8_t input2 = 8;

const uint32_t trialDurationMs = 6000;
const uint32_t sampleIntervalMs = 500;
const uint32_t settlingMs = 1000;
const uint32_t noMotionTimeoutMs = 1200;
const uint32_t restIntervalMs = 600;

// Decode each valid A/B transition, giving four counts per encoder cycle.
const int8_t transition[16] = {
    0,  1, -1,  0,
   -1,  0,  0,  1,
    1,  0,  0, -1,
    0, -1,  1,  0
};
volatile uint32_t encoderCount = 0;
uint8_t previousEncoderState;

uint32_t countOrigin = 0;
uint32_t lastObservedCount = 0;
uint32_t lastMotionAt = 0;
uint32_t stoppedAt = 0;
uint32_t trialStartedAt = 0;
uint32_t sampleStartedAt = 0;
uint32_t sampleStartCount = 0;
uint32_t trial = 0;
uint8_t pwm = 0;
char direction = 'F';
float countsPerOutputRev = 0;

char command[32];
uint8_t commandLength = 0;
bool commandOverflow = false;

uint8_t readEncoderState() {
  return (digitalRead(encoderA) == HIGH ? 2 : 0) |
         (digitalRead(encoderB) == HIGH ? 1 : 0);
}

void onEncoderChange() {
  const uint8_t state = readEncoderState();
  encoderCount += transition[(previousEncoderState << 2) | state];
  previousEncoderState = state;
}

uint32_t readEncoderCount() {
  uint32_t count;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    count = encoderCount;
  }
  return count;
}

void stopMotor() {
  analogWrite(enableA, 0);
  digitalWrite(input1, LOW);
  digitalWrite(input2, LOW);
  pwm = 0;
  stoppedAt = millis();
}

void printSample(uint32_t now, uint32_t count) {
  const uint32_t elapsedMs = now - trialStartedAt;
  const uint32_t windowMs = now - sampleStartedAt;
  const int32_t delta = static_cast<int32_t>(count - sampleStartCount);

  Serial.print(trial);
  Serial.print(',');
  Serial.print(direction);
  Serial.print(',');
  Serial.print(pwm);
  Serial.print(',');
  Serial.print(100.0f * pwm / 255.0f, 2);
  Serial.print(',');
  Serial.print(elapsedMs);
  Serial.print(',');
  Serial.print(windowMs);
  Serial.print(',');
  Serial.print(delta);
  Serial.print(',');
  Serial.print(static_cast<int32_t>(count - countOrigin));
  Serial.print(',');
  if (countsPerOutputRev > 0) {
    const float rpm = fabsf(static_cast<float>(delta)) * 60000.0f /
                      (countsPerOutputRev * windowMs);
    Serial.print(rpm, 2);
  }
  Serial.print(',');
  Serial.println(elapsedMs - windowMs >= settlingMs ? F("sample") : F("settling"));
  sampleStartedAt = now;
  sampleStartCount = count;
}

void updateMotor() {
  const uint32_t now = millis();
  const uint32_t count = readEncoderCount();
  if (count != lastObservedCount) {
    lastObservedCount = count;
    lastMotionAt = now;
  }
  if (pwm == 0) {
    return;
  }

  if (now - lastMotionAt >= noMotionTimeoutMs) {
    stopMotor();
    Serial.println(F("# stopped: no encoder motion"));
    return;
  }
  if (now - sampleStartedAt >= sampleIntervalMs) {
    printSample(now, count);
  }
  if (now - trialStartedAt >= trialDurationMs) {
    stopMotor();
    Serial.println(F("# stopped: trial complete"));
  }
}

void startTrial(char requestedDirection, uint8_t dutyPercent) {
  const uint32_t now = millis();
  if (pwm != 0 || now - stoppedAt < restIntervalMs || now - lastMotionAt < restIntervalMs) {
    Serial.println(F("# wait until the shaft has stopped before sending F or R"));
    return;
  }
  direction = requestedDirection;
  trialStartedAt = now;
  sampleStartedAt = now;
  lastMotionAt = now;
  sampleStartCount = readEncoderCount();
  lastObservedCount = sampleStartCount;
  ++trial;

  digitalWrite(input1, direction == 'F' ? HIGH : LOW);
  digitalWrite(input2, direction == 'R' ? HIGH : LOW);
  pwm = (dutyPercent * 255U + 50U) / 100U;
  analogWrite(enableA, pwm);
}

void handleCommand(char *text) {
  while (isspace(static_cast<unsigned char>(*text))) {
    ++text;
  }
  if (*text == '\0') {
    return;
  }
  const char op = toupper(static_cast<unsigned char>(*text++));
  while (isspace(static_cast<unsigned char>(*text))) {
    ++text;
  }

  if ((op == 'F' || op == 'R') && isdigit(static_cast<unsigned char>(*text))) {
    char *end;
    const unsigned long percent = strtoul(text, &end, 10);
    while (isspace(static_cast<unsigned char>(*end))) {
      ++end;
    }
    if (*end == '\0' && percent >= 1 && percent <= 100) {
      startTrial(op, static_cast<uint8_t>(percent));
      return;
    }
  } else if (op == 'C' && (isdigit(static_cast<unsigned char>(*text)) || *text == '.')) {
    char *end;
    const float cpr = strtod(text, &end);
    if (end != text) {
      while (isspace(static_cast<unsigned char>(*end))) {
        ++end;
      }
      if (*end == '\0' && (cpr == 0 || (cpr >= 1 && cpr <= 1000000.0f))) {
        if (pwm != 0) {
          Serial.println(F("# stop the motor before changing CPR"));
          return;
        }
        countsPerOutputRev = cpr;
        Serial.print(F("# output-shaft counts/rev = "));
        Serial.println(countsPerOutputRev, 3);
        return;
      }
    }
  } else if (*text == '\0') {
    if (op == 'S') {
      stopMotor();
      Serial.println(F("# stopped by command"));
      return;
    }
    if (op == 'N') {
      Serial.print(F("# encoder count = "));
      Serial.println(static_cast<int32_t>(readEncoderCount() - countOrigin));
      return;
    }
    if (op == 'Z' && pwm == 0) {
      countOrigin = readEncoderCount();
      Serial.println(F("# encoder count zeroed"));
      return;
    }
  }
  Serial.println(F("# commands: F <1-100>, R <1-100>, S, C <counts/rev>, N, Z"));
}

void setup() {
  pinMode(enableA, OUTPUT);
  pinMode(input1, OUTPUT);
  pinMode(input2, OUTPUT);
  stopMotor();
  lastMotionAt = stoppedAt;

  pinMode(encoderA, INPUT_PULLUP);
  pinMode(encoderB, INPUT_PULLUP);
  previousEncoderState = readEncoderState();
  attachInterrupt(digitalPinToInterrupt(encoderA), onEncoderChange, CHANGE);
  attachInterrupt(digitalPinToInterrupt(encoderB), onEncoderChange, CHANGE);

  Serial.begin(115200);
  Serial.println(F("# ready: F 20, R 20, S, C <counts/rev>, N, Z; end commands with Newline"));
  Serial.println(F("# RPM is blank until output-shaft counts/rev is entered"));
  Serial.println(F("trial,direction,pwm_8bit,duty_percent,t_ms,window_ms,delta_counts,total_counts,rpm,phase"));
}

void loop() {
  updateMotor();
  while (Serial.available() > 0) {
    const char incoming = Serial.read();
    if (incoming == '\n' || incoming == '\r') {
      if (commandOverflow) {
        Serial.println(F("# command too long"));
      } else if (commandLength != 0) {
        command[commandLength] = '\0';
        handleCommand(command);
      }
      commandLength = 0;
      commandOverflow = false;
    } else if (!commandOverflow) {
      if (commandLength < sizeof(command) - 1) {
        command[commandLength++] = incoming;
      } else {
        commandOverflow = true;
      }
    }
    updateMotor();
  }
}
