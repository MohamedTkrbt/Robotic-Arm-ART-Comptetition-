#include <Servo.h>
#include <SoftwareSerial.h>

// ================= BLUETOOTH =================
SoftwareSerial BT(0, 1);

// ================= SERVOS =================
Servo base, shoulder, elbow, gripper;

// ================= POSITIONS =================
int posBase     = 90;
int posShoulder = 90;
int posElbow    = 90;
int posGripper  = 90;

int targetBase     = 90;
int targetShoulder = 90;
int targetElbow    = 90;
int targetGripper  = 90;

// ================= ROBOT DIMENSIONS =================
float L1 = 14.0;
float L2 = 24.0;

// ================= BASE HEIGHT OFFSET =================
#define BASE_HEIGHT_CM 6.0

// ================= SMOOTH CONTROL =================
#define STEP_INTERVAL_MS 60
#define DEADZONE 2
#define MAX_STEP 3

unsigned long lastStepTime = 0;

// ================= SETUP =================
void setup() {
  BT.begin(9600);

  base.attach(9);
  shoulder.attach(10);
  elbow.attach(11);
  gripper.attach(5);

  base.write(90);
  shoulder.write(90);
  elbow.write(90);
  gripper.write(90);

  BT.println("=== ROBOT READY (IK MODE) ===");
  BT.println("Send: x,y,z  (z=0 is ground level)");
}

// ================= LOOP =================
void loop() {

  // -------- BLUETOOTH — read x,y,z string --------
  if (BT.available()) {
    String cmd = BT.readStringUntil('\n');
    cmd.trim();

    int x, y, z;
    if (sscanf(cmd.c_str(), "%d,%d,%d", &x, &y, &z) == 3) {
      computeIK(x, y, z);
    } else {
      BT.print("Invalid input: ");
      BT.println(cmd);
      BT.println("Expected format: x,y,z");
    }
  }

  // -------- SMOOTH MOVEMENT --------
  if (millis() - lastStepTime >= STEP_INTERVAL_MS) {
    lastStepTime = millis();

    updateServo(base,     posBase,     targetBase);
    updateServo(shoulder, posShoulder, targetShoulder);
    updateServo(elbow,    posElbow,    targetElbow);
    updateServo(gripper,  posGripper,  targetGripper);
  }
}

// ================= SMOOTH SERVO =================
void updateServo(Servo &servo, int &current, int target) {
  target = constrain(target, 0, 180);
  int diff = target - current;

  if (abs(diff) <= DEADZONE) return;

  int step = min(abs(diff) / 4 + 1, MAX_STEP);

  if (diff > 0) current += step;
  else          current -= step;

  current = constrain(current, 0, 180);
  servo.write(current);
}

// ================= IK =================
void computeIK(float x, float y, float z) {
  // Adjust z: convert from ground frame to servo base frame
  z -= BASE_HEIGHT_CM;

  float baseAngle = atan2(y, x) * 180.0 / PI;
  if (baseAngle < 0) baseAngle += 180;

  float r = sqrt(x * x + y * y);
  if (r < 0.01) r = 0.01;

  float d = sqrt(r * r + z * z);

  if (d > (L1 + L2)) {
    BT.println("IK: Out of reach");
    return;
  }

  float cosA = (L1 * L1 + d * d - L2 * L2) / (2 * L1 * d);
  cosA = constrain(cosA, -1, 1);
  float shoulderAngle = (acos(cosA) + atan2(z, r)) * 180.0 / PI;

  float cosC = (L1 * L1 + L2 * L2 - d * d) / (2 * L1 * L2);
  cosC = constrain(cosC, -1, 1);
  float elbowAngle = acos(cosC) * 180.0 / PI;

  if (isnan(baseAngle) || isnan(shoulderAngle) || isnan(elbowAngle)) {
    BT.println("IK Error: NaN detected");
    return;
  }

  targetBase     = constrain((int)baseAngle,     0,   180);
  targetShoulder = constrain((int)shoulderAngle, 20,  160);
  targetElbow    = constrain((int)elbowAngle,     30,  150);

  BT.print("IK OK → B:"); BT.print(targetBase);
  BT.print(" S:");         BT.print(targetShoulder);
  BT.print(" E:");         BT.println(targetElbow);
}
