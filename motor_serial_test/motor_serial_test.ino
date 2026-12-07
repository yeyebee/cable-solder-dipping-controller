// Standalone motor-only serial test. No button or sensor input is read.
// Open this sketch alone. Serial monitor: 115200 baud.
// a: pallet CW 50 deg, b: pallet CCW 50 deg
// c: disk CW 50 deg, d: disk CCW 50 deg
// No endstop protection in this motor-only test.
#include <Arduino.h>

const byte A_STEP_PIN = 2;
const byte A_DIR_PIN = 3;
const byte A_EN_PIN = 8;
const byte BYJ_PINS[4] = {4, 5, 6, 7};
const byte DISK_CW_LEVEL = LOW;
const int BYJ_CW_SEQUENCE_INCREMENT = 1;
const unsigned long A_HALF_PERIOD_US = 8000;
const unsigned long BYJ_STEP_INTERVAL_US = 1500;
const float DISK_STEPS_PER_REV = 200.0f; // Full step, direct drive.
const float PALLET_STEPS_PER_REV = 4096.0f; // Nominal half steps, direct drive.
const float MOVE_DEGREES = 50.0f;
const unsigned long MOTOR_CHANGE_GAP_MS = 500;
const byte HALF_STEP_SEQUENCE[8][4] = {
  {1,0,0,0}, {1,1,0,0}, {0,1,0,0}, {0,1,1,0},
  {0,0,1,0}, {0,0,1,1}, {0,0,0,1}, {1,0,0,1}
};

class Motion {
public:
  bool disk;
  int direction = 0; // +1 CW, -1 CCW, 0 stopped.
  long remaining = 0; // -1 means seek continuously.
  long position = 0;
  bool stepHigh = false;
  byte phase = 0;
  unsigned long previousUs = 0;

  Motion(bool diskMotor) : disk(diskMotor) {}

  bool busy() const { return direction != 0; }

  void writePhase() {
    for (byte i = 0; i < 4; ++i) {
      digitalWrite(BYJ_PINS[i], HALF_STEP_SEQUENCE[phase][i]);
    }
  }

  void stop() {
    if (disk && stepHigh) {
      delayMicroseconds(2); // Preserve A4988 minimum HIGH pulse width.
      digitalWrite(A_STEP_PIN, LOW);
    }
    stepHigh = false;
    direction = 0;
    remaining = 0;
    // Keep coils energized: preserve position during READY and wait.
  }

  void start(int requestedDirection, long pulseCount) {
    stop();
    if (pulseCount == 0) return;
    direction = requestedDirection;
    remaining = pulseCount;
    previousUs = micros();
    if (disk) {
      digitalWrite(A_DIR_PIN, direction > 0 ? DISK_CW_LEVEL :
                   (DISK_CW_LEVEL == HIGH ? LOW : HIGH));
      digitalWrite(A_EN_PIN, LOW);
    } else {
      writePhase();
    }
  }

  void moveTo(long target) {
    long delta = target - position;
    start(delta >= 0 ? 1 : -1, delta >= 0 ? delta : -delta);
  }

  void tick(unsigned long nowUs) {
    if (!busy()) return;
    unsigned long interval = disk ? A_HALF_PERIOD_US : BYJ_STEP_INTERVAL_US;
    if (nowUs - previousUs < interval) return;
    previousUs = nowUs;

    if (disk) {
      if (stepHigh) {
        digitalWrite(A_STEP_PIN, LOW);
        stepHigh = false;
        if (remaining == 0) direction = 0;
        return;
      }
      digitalWrite(A_STEP_PIN, HIGH);
      stepHigh = true;
    } else {
      int increment = direction * BYJ_CW_SEQUENCE_INCREMENT;
      phase = (phase + (increment > 0 ? 1 : 7)) % 8;
      writePhase();
    }
    position += direction;
    if (remaining > 0) --remaining;
    if (!disk && remaining == 0) direction = 0;
  }
};

Motion diskMotor(true);
Motion palletMotor(false);
byte activeMotor = 0; // 1 disk, 2 pallet.
byte lastMotor = 0;
int pendingDirection = 0;
bool started = false;
unsigned long lastStoppedMs = 0;

void readCommand() {
  if (Serial.available() <= 0) return;
  char command = (char)Serial.read();
  if (command == '\r' || command == '\n' || command == ' ') return;
  if (command < 'a' || command > 'd') {
    Serial.println(F("Use a/b: pallet CW/CCW; c/d: disk CW/CCW"));
    return;
  }
  if (activeMotor != 0) {
    Serial.println(F("BUSY: command ignored, send again after DONE"));
    return;
  }
  activeMotor = (command == 'a' || command == 'b') ? 2 : 1;
  pendingDirection = (command == 'a' || command == 'c') ? 1 : -1;
  started = false;
  Serial.print(F("COMMAND "));
  Serial.print(command);
  Serial.println(F(": 50 deg"));
}

void setup() {
  digitalWrite(A_STEP_PIN, LOW);
  digitalWrite(A_DIR_PIN, DISK_CW_LEVEL);
  digitalWrite(A_EN_PIN, HIGH);
  pinMode(A_STEP_PIN, OUTPUT);
  pinMode(A_DIR_PIN, OUTPUT);
  pinMode(A_EN_PIN, OUTPUT);
  for (byte i = 0; i < 4; ++i) {
    digitalWrite(BYJ_PINS[i], LOW);
    pinMode(BYJ_PINS[i], OUTPUT);
  }
  Serial.begin(115200);
  Serial.println(F("MOTOR TEST: a/b pallet CW/CCW, c/d disk CW/CCW; 50 deg"));
}

void loop() {
  readCommand();
  if (activeMotor == 0) return;
  if (!started) {
    if (lastMotor != 0 && lastMotor != activeMotor &&
        millis() - lastStoppedMs < MOTOR_CHANGE_GAP_MS) return;
    float stepsPerRev = activeMotor == 1 ? DISK_STEPS_PER_REV : PALLET_STEPS_PER_REV;
    long pulses = (long)(MOVE_DEGREES * stepsPerRev / 360.0f + 0.5f);
    if (activeMotor == 1) diskMotor.start(pendingDirection, pulses);
    else palletMotor.start(pendingDirection, pulses);
    started = true;
  }
  unsigned long nowUs = micros();
  diskMotor.tick(nowUs);
  palletMotor.tick(nowUs);
  if (!diskMotor.busy() && !palletMotor.busy()) {
    lastMotor = activeMotor;
    lastStoppedMs = millis();
    activeMotor = 0;
    Serial.println(F("DONE: holding position"));
  }
}
