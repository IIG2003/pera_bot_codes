// ESP32 WROOM + TB6612FNG + 2x N20 Gearmotor Test & Telemetry Sketch
// Serial Protocol (115200 baud):
//   'w'       : Both motors clockwise (forward)
//   's'       : Both motors anticlockwise (reverse)
//   'a'       : Turn left  (left motor slower, right motor faster)
//   'd'       : Turn right (right motor slower, left motor faster)
//   'x' / ' ' : Stop both motors
//   '+' / '-' : Increase / decrease base speed by 20
//   'V<0-255>\n' : Set exact base speed (updates live while moving)
//   'r' / 'R' : Reset encoder counts to 0
//   'e'       : Print encoder ticks once
//   'h'       : Print help menu
//
// Periodic telemetry (20 Hz):
//   T,<millis>,<leftTicks>,<rightTicks>,<leftPWM>,<rightPWM>,<baseSpeed>

#include <Arduino.h>

// ---------------- Pin Definitions ----------------
// Left Motor (TB6612FNG Channel A)
constexpr int PIN_PWMA = 25;
constexpr int PIN_AIN1 = 26;
constexpr int PIN_AIN2 = 27;

// Right Motor (TB6612FNG Channel B)
constexpr int PIN_PWMB = 14;
constexpr int PIN_BIN1 = 32;
constexpr int PIN_BIN2 = 33;

// TB6612FNG Standby Pin (HIGH = active, LOW = standby)
constexpr int PIN_STBY = 13;

// Optional Encoder Pins (powered from 3.3V regulator OUT)
constexpr int PIN_ENC_L_A = 18;
constexpr int PIN_ENC_L_B = 19;
constexpr int PIN_ENC_R_A = 21;
constexpr int PIN_ENC_R_B = 22;

// ---------------- Speed & Telemetry Settings ----------------
int baseSpeed = 160;                  // Normal speed (0 - 255)
constexpr int TURN_SLOW_DELTA = 70;   // Slow inner wheel by this amount
constexpr int TURN_FAST_DELTA = 60;   // Speed up outer wheel by this amount
constexpr unsigned long TELEMETRY_INTERVAL_MS = 50;  // 20 Hz

char activeMode = 'x';  // 'w', 's', 'a', 'd', or 'x'
int currentLeftPWM = 0;
int currentRightPWM = 0;

// Non-blocking buffer for 'V<num>\n' speed command
bool readingSpeed = false;
int speedAccum = 0;

unsigned long lastTelemetryMs = 0;

// ---------------- Encoder Counters ----------------
volatile long leftTicks = 0;
volatile long rightTicks = 0;

void IRAM_ATTR onLeftEncoderA() {
  if (digitalRead(PIN_ENC_L_B) == HIGH) {
    leftTicks++;
  } else {
    leftTicks--;
  }
}

void IRAM_ATTR onRightEncoderA() {
  if (digitalRead(PIN_ENC_R_B) == HIGH) {
    rightTicks++;
  } else {
    rightTicks--;
  }
}

// ---------------- Motor Control Helpers ----------------
void setLeftMotor(int speed) {
  speed = constrain(speed, -255, 255);
  currentLeftPWM = speed;
  if (speed > 0) {
    digitalWrite(PIN_AIN1, LOW);
    digitalWrite(PIN_AIN2, HIGH);
    analogWrite(PIN_PWMA, speed);
  } else if (speed < 0) {
    digitalWrite(PIN_AIN1, HIGH);
    digitalWrite(PIN_AIN2, LOW);
    analogWrite(PIN_PWMA, -speed);
  } else {
    digitalWrite(PIN_AIN1, LOW);
    digitalWrite(PIN_AIN2, LOW);
    analogWrite(PIN_PWMA, 0);
  }
}

void setRightMotor(int speed) {
  speed = constrain(speed, -255, 255);
  currentRightPWM = speed;
  if (speed > 0) {
    digitalWrite(PIN_BIN1, LOW);
    digitalWrite(PIN_BIN2, HIGH);
    analogWrite(PIN_PWMB, speed);
  } else if (speed < 0) {
    digitalWrite(PIN_BIN1, HIGH);
    digitalWrite(PIN_BIN2, LOW);
    analogWrite(PIN_PWMB, -speed);
  } else {
    digitalWrite(PIN_BIN1, LOW);
    digitalWrite(PIN_BIN2, LOW);
    analogWrite(PIN_PWMB, 0);
  }
}

void applyDriveMode(char mode) {
  activeMode = mode;
  switch (mode) {
    case 'w':
      setLeftMotor(baseSpeed);
      setRightMotor(baseSpeed);
      break;
    case 's':
      setLeftMotor(-baseSpeed);
      setRightMotor(-baseSpeed);
      break;
    case 'a': {
      int leftSpd = max(0, baseSpeed - TURN_SLOW_DELTA);
      int rightSpd = min(255, baseSpeed + TURN_FAST_DELTA);
      setLeftMotor(leftSpd);
      setRightMotor(rightSpd);
      break;
    }
    case 'd': {
      int leftSpd = min(255, baseSpeed + TURN_FAST_DELTA);
      int rightSpd = max(0, baseSpeed - TURN_SLOW_DELTA);
      setLeftMotor(leftSpd);
      setRightMotor(rightSpd);
      break;
    }
    default:
      activeMode = 'x';
      setLeftMotor(0);
      setRightMotor(0);
      break;
  }
}

void printHelp() {
  Serial.println();
  Serial.println("=== ESP32 TB6612FNG Motor Test ===");
  Serial.println("  w / s / a / d : Forward / Reverse / Left / Right");
  Serial.println("  x or space    : Stop both motors");
  Serial.println("  + / -         : Increase / decrease base speed");
  Serial.println("  V<0-255>      : Set exact base speed");
  Serial.println("  r             : Reset encoder counts");
  Serial.println("  e             : Show encoder ticks");
}

void sendTelemetry() {
  noInterrupts();
  long l = leftTicks;
  long r = rightTicks;
  interrupts();
  Serial.printf("T,%lu,%ld,%ld,%d,%d,%d\n",
                millis(), l, r, currentLeftPWM, currentRightPWM, baseSpeed);
}

void handleCommandChar(char raw) {
  // Handle numeric argument after 'V'
  if (readingSpeed) {
    if (raw >= '0' && raw <= '9') {
      speedAccum = speedAccum * 10 + (raw - '0');
      return;
    }
    readingSpeed = false;
    baseSpeed = constrain(speedAccum, 0, 255);
    if (activeMode != 'x') {
      applyDriveMode(activeMode);
    }
    if (raw == '\n' || raw == '\r' || raw == ' ') {
      return;
    }
    // Otherwise fall through to process the next command character
  }

  if (raw == '\r' || raw == '\n') {
    return;
  }

  if (raw == 'V' || raw == 'v') {
    readingSpeed = true;
    speedAccum = 0;
    return;
  }

  char cmd = raw;
  if (cmd >= 'A' && cmd <= 'Z') {
    cmd = cmd - 'A' + 'a';
  }

  switch (cmd) {
    case 'w':
    case 's':
    case 'a':
    case 'd':
      applyDriveMode(cmd);
      break;
    case 'x':
    case ' ':
      applyDriveMode('x');
      break;
    case '+':
    case '=':
      baseSpeed = min(255, baseSpeed + 20);
      if (activeMode != 'x') {
        applyDriveMode(activeMode);
      }
      break;
    case '-':
      baseSpeed = max(0, baseSpeed - 20);
      if (activeMode != 'x') {
        applyDriveMode(activeMode);
      }
      break;
    case 'r':
      noInterrupts();
      leftTicks = 0;
      rightTicks = 0;
      interrupts();
      break;
    case 'e': {
      noInterrupts();
      long l = leftTicks;
      long r = rightTicks;
      interrupts();
      Serial.printf("Encoders | Left=%ld  Right=%ld\n", l, r);
      break;
    }
    case 'h':
    case '?':
      printHelp();
      break;
    default:
      break;
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);

  pinMode(PIN_PWMA, OUTPUT);
  pinMode(PIN_AIN1, OUTPUT);
  pinMode(PIN_AIN2, OUTPUT);

  pinMode(PIN_PWMB, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT);
  pinMode(PIN_BIN2, OUTPUT);

  pinMode(PIN_STBY, OUTPUT);
  digitalWrite(PIN_STBY, HIGH);

  pinMode(PIN_ENC_L_A, INPUT_PULLUP);
  pinMode(PIN_ENC_L_B, INPUT_PULLUP);
  pinMode(PIN_ENC_R_A, INPUT_PULLUP);
  pinMode(PIN_ENC_R_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), onLeftEncoderA, RISING);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), onRightEncoderA, RISING);

  applyDriveMode('x');
  printHelp();
}

void loop() {
  while (Serial.available()) {
    handleCommandChar((char)Serial.read());
  }

  unsigned long now = millis();
  if (now - lastTelemetryMs >= TELEMETRY_INTERVAL_MS) {
    lastTelemetryMs = now;
    sendTelemetry();
  }
}
