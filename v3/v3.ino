// v3 = v2 + SET/UP/DOWN buttons, SETTING LED, EEPROM-saved pallet dip angle.
// TB6600 (disk): D2=PUL+, D3=DIR+, D8=ENA+; PUL-/DIR-/ENA- to GND.
// TB6600 DIP: SW1 OFF, SW2 ON, SW3 OFF (microstep 8), SW4 ON, SW5 ON, SW6 OFF (1.5 A).
// Buttons to GND (INPUT_PULLUP): D11 WORK, D12 HOME, D10 SET, A3 UP, A2 DOWN.
// Single LED on A4 (to GND via resistor/module): on while in SETTING.
// While running: D12 pauses; then D11 resumes or D12 discards and homes.
// Disk motor holds torque whenever stopped, except during pause; idle pallet is de-energized.
// D9 is unused while its stuck-LOW input is investigated.
// Endstop: A1 to GND when pressed (INPUT_PULLUP). Hall: A0 analog.
// HOME: pallet CCW to Hall + CCW 10 degrees, then disk CCW to endstop
// + CW 135 degrees. WORK from IDLE homes only; press again at READY.
// Every HOME clears an already-active Hall sensor before seeking it again.
// SETTING (SET pressed at READY): runs 2-A (pallet CW 140) and moves the disk
// CCW 60 to the first dip station, then UP = pallet CCW 20 (max 120 total),
// DOWN = CW 20 (never below 0). SET again saves the accumulated CCW angle to
// EEPROM as the dip angle used by all four dip moves. Exit order: lift the
// pallet back to the aligned position (a loaded pallet may be dipped), disk
// CW to the discharge angle (as 2-D), then home. Saving at 0 cancels instead
// (accidental entry keeps the old value). WORK/HOME are ignored during SETTING.
#include <Arduino.h>
#include <EEPROM.h>

const byte A_STEP_PIN = 2;
const byte A_DIR_PIN = 3;
const byte A_EN_PIN = 8;
const byte BYJ_PINS[4] = {4, 5, 6, 7};
const byte WORK_PIN = 11;
const byte HOME_PIN = 12;
const byte SET_PIN = 10;   // Former spare button.
const byte UP_PIN = A3;   // Swapped with DOWN at user request.
const byte DOWN_PIN = A2;
const byte LED_PIN = A4; // Lit while in SETTING mode.
const byte HALL_PIN = A0;
const byte ENDSTOP_PIN = A1;

// Directions from v1: disk D9/HIGH = CCW, pallet positive sequence = CW.
const byte DISK_CW_LEVEL = HIGH;
const int BYJ_CW_SEQUENCE_INCREMENT = 1; // Change to -1 if physically reversed.

// IMPORTANT: match actual microstep wiring and mechanical gear ratios.
const float DISK_FULL_STEPS_PER_REV = 200.0f;
const unsigned int DISK_MICROSTEPS = 8; // TB6600 DIP: SW1 OFF, SW2 ON, SW3 OFF.
const float DISK_MOTOR_REVS_PER_DISK_REV = 1.0f;
const float PALLET_HALF_STEPS_PER_OUTPUT_REV = 4096.0f; // Nominal; calibrate.
const float BYJ_OUTPUT_REVS_PER_PALLET_REV = 1.0f;
const float DISK_STEPS_PER_REV =
    DISK_FULL_STEPS_PER_REV * DISK_MICROSTEPS * DISK_MOTOR_REVS_PER_DISK_REV;
const float PALLET_STEPS_PER_REV =
    PALLET_HALF_STEPS_PER_OUTPUT_REV * BYJ_OUTPUT_REVS_PER_PALLET_REV;

const unsigned long A_HALF_PERIOD_US = 1000; // 8000 / 8: same disk speed as full-step 8000. Larger value = slower disk.
const unsigned long BYJ_STEP_INTERVAL_US = 1500;
const unsigned long DEBOUNCE_MS = 30;
const unsigned long MOTOR_CHANGE_GAP_MS = 500;
const float HOME_BACKOFF_DEGREES = 135.0f;
const float PALLET_HOME_OFFSET_DEGREES = -10.0f; // CW positive, CCW negative.
const unsigned long HOME_TIMEOUT_MS = 60000;
const int HALL_ON_THRESHOLD = 800;
const int HALL_OFF_THRESHOLD = 740;

// Pallet dip angle: the four +/-80 moves of 2-B and 2-C share this value.
// Adjusted in SETTING mode and persisted in EEPROM across reboots.
const int PALLET_ALIGN_DEGREES = 140;         // 2-A, also SETTING start position.
const int DISK_FIRST_DIP_DEGREES = -60;       // 2-B disk station, also used by SETTING.
const int DISK_DISCHARGE_DEGREES = 18;        // 2-D absolute angle, also SETTING exit.
const int DIP_WAIT_MS = 1000;                 // Dip dwell time (2-B and 2-C).
const float SETTING_STEP_DEGREES = 20.0f;     // One UP/DOWN press.
const byte SETTING_MAX_INCREMENTS = 6;        // 6 * 20 = 120 degrees max.
const byte DIP_DEFAULT_DEGREES = 80;
float palletDipDegrees = DIP_DEFAULT_DEGREES;

const uint16_t EEPROM_MAGIC = 0xB6A3;
const int EEPROM_ADDR = 0;
struct DipRecord {
  uint16_t magic;
  byte dip;
  byte check;
};

const byte HALF_STEP_SEQUENCE[8][4] = {
  {1, 0, 0, 0}, {1, 1, 0, 0}, {0, 1, 0, 0}, {0, 1, 1, 0},
  {0, 0, 1, 0}, {0, 0, 1, 1}, {0, 0, 0, 1}, {1, 0, 0, 1}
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

  void releaseTorque() {
    if (disk && stepHigh) {
      delayMicroseconds(2); // Preserve driver minimum HIGH pulse width.
      digitalWrite(A_STEP_PIN, LOW);
    }
    stepHigh = false;
    // Disk keeps holding torque (A_EN_PIN stays LOW); only the pallet is released.
    if (!disk) {
      for (byte i = 0; i < 4; ++i) digitalWrite(BYJ_PINS[i], LOW);
    }
  }

  void resume() {
    if (!busy()) return;
    if (remaining == 0) {
      stop(); // The last step was already counted before the pause.
      return;
    }
    previousUs = micros(); // No catch-up steps after a pause.
    if (disk) digitalWrite(A_EN_PIN, LOW);
    else writePhase();
  }

  void stop() {
    releaseTorque();
    direction = 0;
    remaining = 0;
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
        if (remaining == 0) stop();
        return;
      }
      digitalWrite(A_STEP_PIN, HIGH);
      stepHigh = true;
    } else {
      // Give the final coil phase a full interval before releasing torque.
      if (remaining == 0) {
        stop();
        return;
      }
      int increment = direction * BYJ_CW_SEQUENCE_INCREMENT;
      phase = (phase + (increment > 0 ? 1 : 7)) % 8;
      writePhase();
    }
    position += direction;
    if (remaining > 0) --remaining;
  }
};

void printButtonEvent(byte pin, bool down) {
  Serial.print(F("BUTTON D"));
  Serial.print(pin); // A2=16, A3=17 on the Uno.
  Serial.println(down ? F(" PRESSED (LOW)") : F(" RELEASED (HIGH)"));
}

class Button {
public:
  byte pin;
  bool rawDown = false;
  bool stableDown = false;
  unsigned long changedMs = 0;
  Button(byte buttonPin) : pin(buttonPin) {}

  bool pressed(unsigned long nowMs) {
    bool down = digitalRead(pin) == LOW;
    if (down != rawDown) {
      rawDown = down;
      changedMs = nowMs;
    }
    if (stableDown != rawDown && nowMs - changedMs >= DEBOUNCE_MS) {
      stableDown = rawDown;
      printButtonEvent(pin, stableDown);
      return stableDown;
    }
    return false;
  }
};

Motion diskMotor(true);
Motion palletMotor(false);
Button workButton(WORK_PIN);
Button homeButton(HOME_PIN);
Button setButton(SET_PIN);
Button upButton(UP_PIN);
Button downButton(DOWN_PIN);

enum State { IDLE, HOMING, READY, WORKING, SETTING, FAULT };
State state = IDLE;
bool paused = false;
bool hallDetected = false;
bool endstopPressed = false;
// 0 pallet seek, 1 start offset, 2 wait offset, 3 disk seek,
// 4 start disk backoff, 5 wait disk backoff.
byte homeStage = 0;
bool palletMustClearHall = false; // Every HOME must leave an active sensor first.
byte lastMotor = 0; // 0 none, 1 disk, 2 pallet.
unsigned long lastMotorActivityMs = 0;
unsigned long activeMs = 0;
unsigned long lastWallMs = 0;
unsigned long homeStartedMs = 0;

// SETTING stages: 0 pallet align (2-A), 1 disk CCW 60 to the dip station,
// 2 interactive UP/DOWN/SET, 3 pallet lift back, 4 disk CW back, then home.
byte settingStage = 0;
bool settingMoveStarted = false;
byte settingIncrements = 0; // Number of accumulated CCW 20-degree presses.

enum ActionType { DISK_MOVE, PALLET_MOVE, WAIT, DISK_READY, PALLET_DIP };
struct Action {
  byte type;
  int value; // Signed degrees (CW positive) or milliseconds.
  // DISK_READY uses an absolute angle relative to READY, not a relative move.
  // PALLET_DIP uses value as a +/-1 sign multiplied by palletDipDegrees.
};

// Exact user sequence. Initial HOME and final HOME are managed separately.
const Action WORK_SEQUENCE[] = {
  // 2-A: pallet alignment.
  {PALLET_MOVE, PALLET_ALIGN_DEGREES},
  // 2-B: first dip.
  {DISK_MOVE, DISK_FIRST_DIP_DEGREES},
  {PALLET_DIP, -1},
  {WAIT, DIP_WAIT_MS},
  {PALLET_DIP, 1},
  // 2-C: second dip.
  {DISK_MOVE, 185},
  {PALLET_DIP, 1},
  {WAIT, DIP_WAIT_MS},
  {PALLET_DIP, -1},
  // 2-D: disk to the discharge angle (absolute, from READY), then discharge.
  {DISK_READY, DISK_DISCHARGE_DEGREES},
  {PALLET_MOVE, -160}
};
const byte ACTION_COUNT = sizeof(WORK_SEQUENCE) / sizeof(WORK_SEQUENCE[0]);
byte actionIndex = 0;
bool actionStarted = false;
unsigned long waitStartedMs = 0;
float diskTargetDegrees = 0;
float palletTargetDegrees = 0;

long degreesToSteps(float degrees, float stepsPerRev) {
  float steps = degrees * stepsPerRev / 360.0f;
  return (long)(steps >= 0 ? steps + 0.5f : steps - 0.5f);
}

void loadDipFromEeprom() {
  DipRecord record;
  EEPROM.get(EEPROM_ADDR, record);
  if (record.magic == EEPROM_MAGIC && record.dip <= 120 &&
      record.check == (byte)(record.dip ^ 0xA5)) {
    palletDipDegrees = record.dip;
  } // Otherwise keep DIP_DEFAULT_DEGREES (first boot or corrupted record).
  Serial.print(F("Pallet dip degrees: "));
  Serial.println(palletDipDegrees);
}

void saveDipToEeprom(byte dip) {
  DipRecord record = {EEPROM_MAGIC, dip, (byte)(dip ^ 0xA5)};
  EEPROM.put(EEPROM_ADDR, record); // put() only rewrites changed bytes.
}

void updateLed() {
  digitalWrite(LED_PIN, state == SETTING ? HIGH : LOW);
}

void sampleSensors() {
  int value = analogRead(HALL_PIN);
  if (!hallDetected && value >= HALL_ON_THRESHOLD) hallDetected = true;
  else if (hallDetected && value <= HALL_OFF_THRESHOLD) hallDetected = false;
  endstopPressed = digitalRead(ENDSTOP_PIN) == LOW;

  // Print the sensor value once per second without a blocking delay.
  static unsigned long lastHallPrintMs = 0;
  unsigned long nowMs = millis();
  if (nowMs - lastHallPrintMs >= 1000) {
    lastHallPrintMs = nowMs;
    Serial.print(F("Hall analog: "));
    Serial.print(value);
    Serial.print(F("  Endstop A1: "));
    Serial.println(endstopPressed ? F("PRESSED (LOW)") : F("open (HIGH)"));
  }
}

// Track actual activity (including the final falling STEP edge).
// Record the last motor activity to enforce the motor-change gap.
void rememberMotorActivity() {
  if (diskMotor.busy()) {
    lastMotor = 1;
    lastMotorActivityMs = activeMs;
  } else if (palletMotor.busy()) {
    lastMotor = 2;
    lastMotorActivityMs = activeMs;
  }
}

void stopAllMotion() {
  rememberMotorActivity();
  diskMotor.stop();
  palletMotor.stop();
}

// Every motor start must pass this gate: never overlap different motors.
bool canStartMotor(byte motor) {
  if (diskMotor.busy() || palletMotor.busy()) return false;
  return lastMotor == 0 || lastMotor == motor ||
      activeMs - lastMotorActivityMs >= MOTOR_CHANGE_GAP_MS;
}

bool startSeek(byte motor, int direction) {
  if (!canStartMotor(motor)) return false;
  if (motor == 1) diskMotor.start(direction, -1);
  else palletMotor.start(direction, -1);
  rememberMotorActivity();
  return true;
}

bool startPositionMove(byte motor, long target) {
  if (!canStartMotor(motor)) return false;
  if (motor == 1) diskMotor.moveTo(target);
  else palletMotor.moveTo(target);
  rememberMotorActivity();
  return true;
}

void failHome() {
  stopAllMotion();
  state = FAULT;
  Serial.println(F("FAULT: home timeout. Check sensors; press HOME to retry."));
}

void beginHome() {
  stopAllMotion();
  paused = false;
  digitalWrite(A_EN_PIN, LOW); // Re-hold the disk when HOME abandons a pause.
  actionIndex = 0;
  actionStarted = false;
  waitStartedMs = 0;
  homeStage = 0;
  palletMustClearHall = hallDetected;
  homeStartedMs = activeMs;
  state = HOMING; // Invalidates READY until both axes finish.
  Serial.println(F("HOMING: pallet first, then disk"));
}

void finishHome() {
  diskMotor.position = 0;
  palletMotor.position = 0;
  diskTargetDegrees = 0;
  palletTargetDegrees = 0;
  state = READY;
  Serial.println(F("READY: press WORK to start, SET to adjust dip"));
}

void beginWork() {
  actionIndex = 0;
  actionStarted = false;
  state = WORKING; // READY is no longer valid during an interrupted cycle.
  Serial.println(F("WORK START"));
}

void printSettingValue() {
  Serial.print(F("SETTING: dip = "));
  Serial.print(settingIncrements * (int)SETTING_STEP_DEGREES);
  Serial.println(F(" degrees (UP/DOWN adjust, SET saves)"));
}

void enterSetting() {
  stopAllMotion();
  settingStage = 0;
  settingMoveStarted = false;
  settingIncrements = 0;
  state = SETTING; // WORK and HOME buttons are ignored until saved.
  Serial.println(F("SETTING: pallet 2-A, then disk to dip station"));
}

void advanceSettingStage(byte next) {
  settingStage = next;
  settingMoveStarted = false;
}

void finishSetting() {
  byte dip = settingIncrements * (byte)SETTING_STEP_DEGREES;
  if (dip == 0) {
    // Accidental entry: keep the stored value untouched.
    Serial.print(F("SETTING CANCELLED: dip stays "));
    Serial.print(palletDipDegrees);
    Serial.println(F(" degrees"));
  } else {
    palletDipDegrees = dip;
    saveDipToEeprom(dip);
    Serial.print(F("SETTING SAVED: dip = "));
    Serial.print(dip);
    Serial.println(F(" degrees"));
  }
  // A loaded pallet may be dipped right now: lift it back to the aligned
  // position first, return the disk to the READY angle, then home.
  advanceSettingStage(3);
  Serial.println(F("SETTING: lifting pallet, disk back, then homing"));
}

void updateSetting() {
  switch (settingStage) {
    case 0: // Pallet to the aligned position (2-A).
      if (!settingMoveStarted) {
        if (startPositionMove(2, degreesToSteps(PALLET_ALIGN_DEGREES,
                                                PALLET_STEPS_PER_REV)))
          settingMoveStarted = true;
      } else if (!palletMotor.busy()) advanceSettingStage(1);
      break;

    case 1: // Disk CCW 60 to the first dip station (waits out the motor gap).
      if (!settingMoveStarted) {
        if (startPositionMove(1, degreesToSteps(DISK_FIRST_DIP_DEGREES,
                                                DISK_STEPS_PER_REV)))
          settingMoveStarted = true;
      } else if (!diskMotor.busy()) {
        advanceSettingStage(2);
        printSettingValue();
      }
      break;

    case 2: // Interactive: driven by UP/DOWN/SET presses in loop().
      break;

    case 3: // Lift the pallet back to the aligned position (no-op at value 0).
      if (!settingMoveStarted) {
        if (startPositionMove(2, degreesToSteps(PALLET_ALIGN_DEGREES,
                                                PALLET_STEPS_PER_REV)))
          settingMoveStarted = true;
      } else if (!palletMotor.busy()) advanceSettingStage(4);
      break;

    case 4: // Disk CW to the discharge angle (same as 2-D), then home.
      // Homing then starts from the same geometry as a normal end of work.
      if (!settingMoveStarted) {
        if (startPositionMove(1, degreesToSteps(DISK_DISCHARGE_DEGREES,
                                                DISK_STEPS_PER_REV)))
          settingMoveStarted = true;
      } else if (!diskMotor.busy()) {
        beginHome();
      }
      break;
  }
}

void updateHome() {
  if (activeMs - homeStartedMs >= HOME_TIMEOUT_MS) {
    failHome();
    return;
  }

  switch (homeStage) {
    case 0: // Seek pallet Hall sensor counterclockwise.
      if (palletMustClearHall) {
        if (!hallDetected) {
          palletMustClearHall = false;
          Serial.println(F("HOME: Hall cleared, seeking next detection"));
        }
        if (!palletMotor.busy()) startSeek(2, -1);
        break; // Keep moving CCW; accept a new detection on a later loop.
      }
      if (hallDetected) {
        palletMotor.stop();
        palletMotor.position = 0;
        homeStage = 1;
        Serial.println(F("HOME: pallet sensor found"));
      } else if (!palletMotor.busy()) {
        startSeek(2, -1); // May wait for a previous disk move to settle.
      }
      break;

    case 1: // Move another 10 degrees CCW from the detected Hall position.
      if (startPositionMove(2, degreesToSteps(PALLET_HOME_OFFSET_DEGREES,
                                             PALLET_STEPS_PER_REV))) {
        homeStage = 2;
        Serial.println(F("HOME: pallet CCW offset"));
      }
      break;

    case 2:
      if (!palletMotor.busy()) homeStage = 3;
      break;

    case 3: // Seek disk endstop counterclockwise, after the motor gap.
      if (endstopPressed) {
        diskMotor.stop();
        diskMotor.position = 0;
        homeStage = 4;
        Serial.println(F("HOME: endstop found"));
      } else if (!diskMotor.busy()) {
        startSeek(1, -1);
      }
      break;

    case 4: // Same motor reverses away from the endstop.
      if (startPositionMove(1, degreesToSteps(HOME_BACKOFF_DEGREES,
                                             DISK_STEPS_PER_REV))) {
        homeStage = 5;
        Serial.println(F("HOME: disk CW backoff"));
      }
      break;

    case 5:
      if (!diskMotor.busy()) finishHome();
      break;
  }
}

void updateWork() {
  if (actionIndex >= ACTION_COUNT) {
    Serial.println(F("WORK COMPLETE: returning home"));
    beginHome(); // Clear an active Hall sensor, then find its next detection.
    return;
  }

  const Action &action = WORK_SEQUENCE[actionIndex];
  if (!actionStarted) {
    if (action.type == DISK_MOVE || action.type == DISK_READY) {
      // finishHome() defines the actual READY step position as zero.
      float target = action.type == DISK_READY ? action.value : diskTargetDegrees + action.value;
      if (!startPositionMove(1, degreesToSteps(target, DISK_STEPS_PER_REV)))
        return; // Still waiting for the 0.5-second motor-change gap.
      diskTargetDegrees = target;
    } else if (action.type == PALLET_MOVE || action.type == PALLET_DIP) {
      float delta = action.type == PALLET_DIP ?
          action.value * palletDipDegrees : (float)action.value;
      float target = palletTargetDegrees + delta;
      if (!startPositionMove(2, degreesToSteps(target, PALLET_STEPS_PER_REV)))
        return;
      palletTargetDegrees = target;
    } else {
      waitStartedMs = activeMs;
    }
    actionStarted = true;
    Serial.print(F("ACTION "));
    Serial.print(actionIndex + 1);
    Serial.print(F("/"));
    Serial.println(ACTION_COUNT);
  }

  bool done = action.type == WAIT ?
      activeMs - waitStartedMs >= (unsigned long)action.value :
      ((action.type == DISK_MOVE || action.type == DISK_READY) ?
       !diskMotor.busy() : !palletMotor.busy());
  if (done) {
    ++actionIndex;
    actionStarted = false;
  }
}

void setup() {
  digitalWrite(A_STEP_PIN, LOW);
  digitalWrite(A_DIR_PIN, DISK_CW_LEVEL);
  digitalWrite(A_EN_PIN, LOW); // Disk holds torque from power-up.
  pinMode(A_STEP_PIN, OUTPUT);
  pinMode(A_DIR_PIN, OUTPUT);
  pinMode(A_EN_PIN, OUTPUT);
  for (byte i = 0; i < 4; ++i) {
    digitalWrite(BYJ_PINS[i], LOW);
    pinMode(BYJ_PINS[i], OUTPUT);
  }
  pinMode(WORK_PIN, INPUT_PULLUP);
  pinMode(HOME_PIN, INPUT_PULLUP);
  pinMode(SET_PIN, INPUT_PULLUP);
  pinMode(UP_PIN, INPUT_PULLUP);
  pinMode(DOWN_PIN, INPUT_PULLUP);
  pinMode(HALL_PIN, INPUT_PULLUP); // Preserve v1 measurement conditions.
  pinMode(ENDSTOP_PIN, INPUT_PULLUP);
  digitalWrite(LED_PIN, LOW);
  pinMode(LED_PIN, OUTPUT);
  Serial.begin(115200);
  loadDipFromEeprom();
  sampleSensors();
  lastWallMs = millis();
  Serial.println(F("D11 WORK/RESUME / D12 PAUSE/HOME / D10 SET / A3 UP / A2 DOWN"));
}

void loop() {
  unsigned long wallMs = millis();
  if (!paused) activeMs += wallMs - lastWallMs;
  lastWallMs = wallMs;

  rememberMotorActivity();
  bool homePressed = homeButton.pressed(wallMs);
  bool workPressed = workButton.pressed(wallMs);
  bool setPressed = setButton.pressed(wallMs);
  bool upPressed = upButton.pressed(wallMs);
  bool downPressed = downButton.pressed(wallMs);
  sampleSensors();
  updateLed();

  if (state == SETTING) {
    // WORK and HOME are ignored here. Buttons act only between moves.
    if (settingStage == 2 && !palletMotor.busy()) {
      if (setPressed) {
        finishSetting();
      } else if (upPressed && settingIncrements < SETTING_MAX_INCREMENTS) {
        float target = PALLET_ALIGN_DEGREES -
            (settingIncrements + 1) * SETTING_STEP_DEGREES;
        if (startPositionMove(2, degreesToSteps(target, PALLET_STEPS_PER_REV))) {
          ++settingIncrements;
          printSettingValue();
        }
      } else if (downPressed && settingIncrements > 0) {
        float target = PALLET_ALIGN_DEGREES -
            (settingIncrements - 1) * SETTING_STEP_DEGREES;
        if (startPositionMove(2, degreesToSteps(target, PALLET_STEPS_PER_REV))) {
          --settingIncrements;
          printSettingValue();
        }
      }
    }
  } else if (homePressed) {
    if (!paused && (state == WORKING || state == HOMING)) {
      paused = true;
      // Keep remaining steps, phase, sequence index, and active-time timers.
      diskMotor.releaseTorque();
      palletMotor.releaseTorque();
      digitalWrite(A_EN_PIN, HIGH); // Pause is the only time the disk is released.
      Serial.println(F("PAUSED: D11 resume / D12 reset-home; torque released"));
    } else {
      beginHome(); // Abandon paused work, or home directly from idle/READY.
    }
  } else if (workPressed) {
    if (paused) {
      paused = false;
      digitalWrite(A_EN_PIN, LOW); // Re-hold the disk even if it is not moving next.
      diskMotor.resume();
      palletMotor.resume();
      Serial.println(F("RESUMED"));
    } else if (state == READY) beginWork();
    else if (state == IDLE || state == FAULT) beginHome();
    // WORK during HOMING/WORKING is ignored, never queued.
  } else if (setPressed && state == READY) {
    enterSetting();
  }

  if (paused) return;
  if (state == HOMING) updateHome();
  else if (state == WORKING) updateWork();
  else if (state == SETTING) updateSetting();

  // Normal work: disk nominal positions from endstop = 135, 75, 260, 155 deg.
  // Endstop is the home reference; READY assumes no missed steps/manual movement.
  unsigned long nowUs = micros();
  rememberMotorActivity();
  diskMotor.tick(nowUs);
  palletMotor.tick(nowUs);
}
