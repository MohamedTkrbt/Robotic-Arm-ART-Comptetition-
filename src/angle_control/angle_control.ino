#include <Servo.h>
#include <SoftwareSerial.h>

// --- Pin Definitions ---
#define BASE_PIN      9
#define SHOULDER_PIN  10
#define ELBOW_PIN     11
#define GRIPPER_PIN   5
#define BUZZER_PIN    2
#define BT_RX_ARDUINO 0
#define BT_TX_ARDUINO 1
#define LED_PIN       13
#define BT_STATE_PIN  7

// --- Objects ---
Servo baseServo;
Servo shoulderServo;
Servo elbowServo;
Servo gripperServo;
SoftwareSerial btSerial(BT_RX_ARDUINO, BT_TX_ARDUINO);

// --- Current Angles ---
int baseAngle     = 90;
int shoulderAngle = 90;
int elbowAngle    = 0;
int gripperAngle  = 85;

// --- Gripper State ---
#define GRIPPER_OPEN   85
#define GRIPPER_CLOSED 5
int gripperTarget = GRIPPER_OPEN;

// --- Movement States ---
bool moveBaseR     = false;
bool moveBaseL     = false;
bool moveShoulderF = false;
bool moveShoulderM = false;
bool moveElbowZ    = false;
bool moveElbowY    = false;
bool buzzerCmd     = false;   // renamed from buzzerOn to avoid confusion

// --- Speed Timer ---
unsigned long lastMoveTime = 0;
const int moveSpeed = 15;

// --- LED Blink Timer ---
unsigned long lastBlinkTime = 0;
bool ledState = false;

// --- Buzzer BT Status ---
bool prevBtConnected        = false;   // tracks last known BT state
unsigned long buzzerOnTime  = 0;       // when the 3s beep started
bool buzzerBeeping          = false;   // true during the 3s connected beep
unsigned long lastBuzzTime  = 0;       // blink-style buzz timer (disconnected)
bool buzzState              = false;   // current buzz blink state

void setup() {
  Serial.begin(9600);
  btSerial.begin(9600);

  baseServo.attach(BASE_PIN);
  shoulderServo.attach(SHOULDER_PIN);
  elbowServo.attach(ELBOW_PIN);
  gripperServo.attach(GRIPPER_PIN);

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  pinMode(BT_STATE_PIN, INPUT);

  baseServo.write(baseAngle);
  shoulderServo.write(shoulderAngle);
  elbowServo.write(elbowAngle);
  gripperServo.write(gripperAngle);

  Serial.println("Robot Ready!");
}

void loop() {
  // ==========================================
  // 1. READ BLUETOOTH COMMANDS
  // ==========================================
  while (btSerial.available() > 0) {
    char cmd = btSerial.read();
    Serial.print("CMD: "); Serial.println(cmd);

    if      (cmd == 'L') { moveBaseR     = true;  }
    else if (cmd == 'R') { moveBaseL     = true;  }
    else if (cmd == 'F') { moveShoulderF = true;  }
    else if (cmd == 'M') { moveShoulderM = true;  }
    else if (cmd == 'Y') { moveElbowZ    = true;  }
    else if (cmd == 'Z') { moveElbowY    = true;  }
    else if (cmd == 'E') { buzzerCmd     = true;  }
    else if (cmd == 'P') { gripperTarget = GRIPPER_CLOSED; }
    else if (cmd == 'p') { gripperTarget = GRIPPER_OPEN;   }
    else if (cmd == 'S') {
      moveBaseR     = false;
      moveBaseL     = false;
      moveShoulderF = false;
      moveShoulderM = false;
      moveElbowZ    = false;
      moveElbowY    = false;
      buzzerCmd     = false;
    }
  }

  // ==========================================
  // 2. BT STATE — detect connection changes
  // ==========================================
  bool btConnected = digitalRead(BT_STATE_PIN);

  // Rising edge: just connected → trigger 3s beep
  if (btConnected && !prevBtConnected) {
    buzzerBeeping = true;
    buzzerOnTime  = millis();
    buzzState     = false;   // reset disconnect-blink state
  }

  // Falling edge: just disconnected → stop beep immediately
  if (!btConnected && prevBtConnected) {
    buzzerBeeping = false;
    digitalWrite(BUZZER_PIN, LOW);
  }

  prevBtConnected = btConnected;

  // ==========================================
  // 3. LED STATUS
  // ==========================================
  if (btConnected) {
    digitalWrite(LED_PIN, HIGH);
    ledState = true;
  } else {
    if (millis() - lastBlinkTime >= 1000) {
      lastBlinkTime = millis();
      ledState = !ledState;
      digitalWrite(LED_PIN, ledState ? HIGH : LOW);
    }
  }

  // ==========================================
  // 4. BUZZER LOGIC
  // ==========================================
  if (buzzerCmd) {
    // Manual buzzer command from BT app always wins
    digitalWrite(BUZZER_PIN, HIGH);

  } else if (btConnected) {
    if (buzzerBeeping) {
      // 3-second beep on connection
      if (millis() - buzzerOnTime <= 3000) {
        digitalWrite(BUZZER_PIN, HIGH);
      } else {
        buzzerBeeping = false;
        digitalWrite(BUZZER_PIN, LOW);
      }
    } else {
      // Connected, no beep active → silent
      digitalWrite(BUZZER_PIN, LOW);
    }

  } else {
    // Disconnected → blink buzzer same rhythm as LED (1s ON / 1s OFF)
    if (millis() - lastBuzzTime >= 1000) {
      lastBuzzTime = millis();
      buzzState = !buzzState;
      digitalWrite(BUZZER_PIN, buzzState ? HIGH : LOW);
    }
  }

  // ==========================================
  // 5. SMOOTH SERVO MOVEMENT
  // ==========================================
  if (millis() - lastMoveTime > moveSpeed) {
    lastMoveTime = millis();

    if (moveBaseR)     baseAngle++;
    if (moveBaseL)     baseAngle--;
    if (moveShoulderF) shoulderAngle++;
    if (moveShoulderM) shoulderAngle--;
    if (moveElbowZ)    elbowAngle++;
    if (moveElbowY)    elbowAngle--;

    if      (gripperAngle < gripperTarget) gripperAngle++;
    else if (gripperAngle > gripperTarget) gripperAngle--;

    baseAngle     = constrain(baseAngle,     0, 180);
    shoulderAngle = constrain(shoulderAngle, 0, 180);
    elbowAngle    = constrain(elbowAngle,    0, 180);
    gripperAngle  = constrain(gripperAngle,  0, 200);

    baseServo.write(baseAngle);
    shoulderServo.write(shoulderAngle);
    elbowServo.write(elbowAngle);
    gripperServo.write(gripperAngle);
  }
}
