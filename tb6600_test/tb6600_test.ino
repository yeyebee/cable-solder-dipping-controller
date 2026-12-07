// TB6600 serial test: D2=PUL+, D3=DIR+, D8=ENA+.
// PUL-, DIR-, ENA- connect to Arduino GND (5 V board).
// Serial (115200): 'a' = forward continuous, 'b' = reverse continuous, 's' = stop.
const byte STEP_PIN = 2;
const byte DIR_PIN = 3;
const byte EN_PIN = 8;

// Matches the existing sketch. Change to HIGH if your driver
// requires HIGH to enable with the wiring above.
const byte ENABLE_LEVEL = LOW;
const byte FORWARD_LEVEL = HIGH;

// Step speed: one pulse every 2 * HALF_PERIOD_US (8 ms = 125 pulses/s).
const unsigned int HALF_PERIOD_US = 4000;

enum Mode { STOPPED, FORWARD, REVERSE };
Mode mode = STOPPED;

bool stepLevel = LOW;
unsigned long lastToggleUs = 0;

void setMode(Mode newMode)
{
  if (newMode == mode) {
    return;
  }

  // Finish any pulse in progress before changing direction.
  digitalWrite(STEP_PIN, LOW);
  stepLevel = LOW;

  if (newMode != STOPPED) {
    digitalWrite(DIR_PIN, newMode == FORWARD ? FORWARD_LEVEL : !FORWARD_LEVEL);
    delay(5); // Allow direction signal to settle.
    lastToggleUs = micros();
  }
  // Driver stays enabled when stopped so the motor holds position.

  mode = newMode;
  Serial.println(mode == FORWARD ? "FORWARD" : mode == REVERSE ? "REVERSE" : "STOP");
}

void setup()
{
  digitalWrite(STEP_PIN, LOW);
  digitalWrite(DIR_PIN, FORWARD_LEVEL);
  digitalWrite(EN_PIN, ENABLE_LEVEL);
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  pinMode(EN_PIN, OUTPUT);

  // De-energize the existing ULN2003 / 28BYJ motor.
  for (byte pin = 4; pin <= 7; ++pin) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }

  Serial.begin(115200);
  Serial.println("TB6600 serial test: a=forward, b=reverse, s=stop");
}

void loop()
{
  if (Serial.available() > 0) {
    char c = Serial.read();
    if (c == 'a' || c == 'A') {
      setMode(FORWARD);
    } else if (c == 'b' || c == 'B') {
      setMode(REVERSE);
    } else if (c == 's' || c == 'S') {
      setMode(STOPPED);
    }
    // Other characters (newline etc.) are ignored.
  }

  // Non-blocking pulse generation so serial commands respond immediately.
  if (mode != STOPPED) {
    unsigned long now = micros();
    if (now - lastToggleUs >= HALF_PERIOD_US) {
      lastToggleUs += HALF_PERIOD_US;
      stepLevel = !stepLevel;
      digitalWrite(STEP_PIN, stepLevel);
    }
  }
}
