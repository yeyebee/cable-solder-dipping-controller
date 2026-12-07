// =====================================================
// A4988 + 17HS4401
// =====================================================
const byte A_STEP_PIN = 2;
const byte A_DIR_PIN  = 3;
const byte A_EN_PIN   = 8;

const byte A_FORWARD_BUTTON = 9;
const byte A_REVERSE_BUTTON = 10;

// 기존 속도의 절반
const unsigned long A_HALF_PERIOD_US = 4000;


// =====================================================
// 28BYJ-48 + ULN2003
// =====================================================
const byte BYJ_PINS[4] = {4, 5, 6, 7};

const byte BYJ_FORWARD_BUTTON = 11;
const byte BYJ_REVERSE_BUTTON = 12;

const unsigned long BYJ_STEP_INTERVAL_US = 1500;


// =====================================================
// 홀센서와 내장 LED
// =====================================================
const byte HALL_PIN = A0;
const byte LED_PIN  = LED_BUILTIN;

// 실측값:
// 미감지 약 670
// 감지 약 870
const int HALL_ON_THRESHOLD  = 800;
const int HALL_OFF_THRESHOLD = 740;

bool hallDetected = false;


// =====================================================
// 28BYJ-48 반스텝 시퀀스
// =====================================================
const byte HALF_STEP_SEQUENCE[8][4] = {
  {1, 0, 0, 0},
  {1, 1, 0, 0},
  {0, 1, 0, 0},
  {0, 1, 1, 0},
  {0, 0, 1, 0},
  {0, 0, 1, 1},
  {0, 0, 0, 1},
  {1, 0, 0, 1}
};


// =====================================================
// 모터 상태
// =====================================================
int A_direction = 0;
int BYJ_direction = 0;

bool A_stepLevel = false;
byte BYJ_stepIndex = 0;

unsigned long A_previousTime = 0;
unsigned long BYJ_previousTime = 0;


// =====================================================
// 버튼 방향 판정
// =====================================================
int readDirection(byte forwardButton, byte reverseButton)
{
  bool forwardPressed =
    digitalRead(forwardButton) == LOW;

  bool reversePressed =
    digitalRead(reverseButton) == LOW;

  // 둘 다 누르거나 둘 다 안 누르면 정지
  if (forwardPressed == reversePressed) {
    return 0;
  }

  return forwardPressed ? 1 : -1;
}


// =====================================================
// 28BYJ-48 코일 출력
// =====================================================
void writeBYJStep(byte stepIndex)
{
  for (byte i = 0; i < 4; i++) {
    digitalWrite(
      BYJ_PINS[i],
      HALF_STEP_SEQUENCE[stepIndex][i]
    );
  }
}


void releaseBYJ()
{
  for (byte i = 0; i < 4; i++) {
    digitalWrite(BYJ_PINS[i], LOW);
  }
}


// =====================================================
// 홀센서 업데이트
// =====================================================
void updateHallSensor()
{
  int hallValue = analogRead(HALL_PIN);

  // 히스테리시스 적용
  if (!hallDetected &&
      hallValue >= HALL_ON_THRESHOLD) {

    hallDetected = true;
  }
  else if (hallDetected &&
           hallValue <= HALL_OFF_THRESHOLD) {

    hallDetected = false;
  }

  digitalWrite(
    LED_PIN,
    hallDetected ? HIGH : LOW
  );

  // 250ms 간격으로 시리얼 출력
  static unsigned long previousPrintTime = 0;

  if (millis() - previousPrintTime >= 250) {
    previousPrintTime = millis();

    Serial.print("Hall analog: ");
    Serial.print(hallValue);

    Serial.print(" / detected: ");
    Serial.println(
      hallDetected ? "YES" : "NO"
    );
  }
}


// =====================================================
// A4988 업데이트
// =====================================================
void updateA4988(
  int requestedDirection,
  unsigned long currentTime
)
{
  if (requestedDirection != A_direction) {
    A_direction = requestedDirection;

    A_stepLevel = false;
    digitalWrite(A_STEP_PIN, LOW);
    A_previousTime = currentTime;

    if (A_direction == 0) {
      digitalWrite(A_EN_PIN, HIGH);
    }
    else {
      digitalWrite(
        A_DIR_PIN,
        A_direction > 0 ? HIGH : LOW
      );

      digitalWrite(A_EN_PIN, LOW);
    }
  }

  if (A_direction == 0) {
    return;
  }

  if (currentTime - A_previousTime >=
      A_HALF_PERIOD_US) {

    A_previousTime = currentTime;
    A_stepLevel = !A_stepLevel;

    digitalWrite(A_STEP_PIN, A_stepLevel);
  }
}


// =====================================================
// 28BYJ-48 업데이트
// =====================================================
void updateBYJ(
  int requestedDirection,
  unsigned long currentTime
)
{
  if (requestedDirection != BYJ_direction) {
    BYJ_direction = requestedDirection;
    BYJ_previousTime = currentTime;

    if (BYJ_direction == 0) {
      releaseBYJ();
    }
    else {
      writeBYJStep(BYJ_stepIndex);
    }
  }

  if (BYJ_direction == 0) {
    return;
  }

  if (currentTime - BYJ_previousTime >=
      BYJ_STEP_INTERVAL_US) {

    BYJ_previousTime = currentTime;

    if (BYJ_direction > 0) {
      BYJ_stepIndex =
        (BYJ_stepIndex + 1) % 8;
    }
    else {
      BYJ_stepIndex =
        (BYJ_stepIndex + 7) % 8;
    }

    writeBYJStep(BYJ_stepIndex);
  }
}


// =====================================================
// 초기화
// =====================================================
void setup()
{
  // A4988
  pinMode(A_STEP_PIN, OUTPUT);
  pinMode(A_DIR_PIN, OUTPUT);
  pinMode(A_EN_PIN, OUTPUT);

  digitalWrite(A_STEP_PIN, LOW);
  digitalWrite(A_DIR_PIN, LOW);
  digitalWrite(A_EN_PIN, HIGH);

  // 28BYJ-48
  for (byte i = 0; i < 4; i++) {
    pinMode(BYJ_PINS[i], OUTPUT);
  }

  releaseBYJ();

  // 버튼
  pinMode(A_FORWARD_BUTTON, INPUT_PULLUP);
  pinMode(A_REVERSE_BUTTON, INPUT_PULLUP);
  pinMode(BYJ_FORWARD_BUTTON, INPUT_PULLUP);
  pinMode(BYJ_REVERSE_BUTTON, INPUT_PULLUP);

  // 홀센서
  // 측정 당시와 같은 조건을 유지
  pinMode(HALL_PIN, INPUT_PULLUP);

  // 내장 LED
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  Serial.begin(115200);
  Serial.println("System ready");
}


// =====================================================
// 메인 루프
// =====================================================
void loop()
{
  unsigned long currentTime = micros();

  // 홀센서 및 LED 처리
  updateHallSensor();

  // 버튼 상태 확인
  int requestedADirection =
    readDirection(
      A_FORWARD_BUTTON,
      A_REVERSE_BUTTON
    );

  int requestedBYJDirection =
    readDirection(
      BYJ_FORWARD_BUTTON,
      BYJ_REVERSE_BUTTON
    );

  // 두 모터를 독립적으로 제어
  updateA4988(
    requestedADirection,
    currentTime
  );

  updateBYJ(
    requestedBYJDirection,
    currentTime
  );
}