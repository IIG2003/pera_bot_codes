// ESP32 WROOM + TB6612FNG + 2x N20 Gearmotor Test Sketch
// Controls over Serial (115200 baud):
//   'w' : Both motors clockwise (forward)
//   's' : Both motors anticlockwise (reverse)
//   'a' : Turn left  (left motor slower, right motor faster)
//   'd' : Turn right (right motor slower, left motor faster)
//   'x' or space : Stop both motors
//   '+' / '-'    : Increase / decrease base speed
//   'e'          : Print encoder counts (optional, if encoders are wired)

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

// ---------------- Speed Settings (0 - 255) ----------------
int baseSpeed = 160;        // Normal speed for 'w' and 's'
constexpr int TURN_SLOW_DELTA = 70;  // Slow inner wheel by this amount
constexpr int TURN_FAST_DELTA = 60;  // Speed up outer wheel by this amount

// ---------------- Optional Encoder Counters ----------------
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
// speed: -255 (full anticlockwise) to +255 (full clockwise), 0 = stop
void setLeftMotor(int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0) {
    // Clockwise
    digitalWrite(PIN_AIN1, HIGH);
    digitalWrite(PIN_AIN2, LOW);
    analogWrite(PIN_PWMA, speed);
  } else if (speed < 0) {
    // Anticlockwise
    digitalWrite(PIN_AIN1, LOW);
    digitalWrite(PIN_AIN2, HIGH);
    analogWrite(PIN_PWMA, -speed);
  } else {
    // Brake / Stop
    digitalWrite(PIN_AIN1, LOW);
    digitalWrite(PIN_AIN2, LOW);
    analogWrite(PIN_PWMA, 0);
  }
}

void setRightMotor(int speed) {
  speed = constrain(speed, -255, 255);
  if (speed > 0) {
    // Clockwise
    digitalWrite(PIN_BIN1, HIGH);
    digitalWrite(PIN_BIN2, LOW);
    analogWrite(PIN_PWMB, speed);
  } else if (speed < 0) {
    // Anticlockwise
    digitalWrite(PIN_BIN1, LOW);
    digitalWrite(PIN_BIN2, HIGH);
    analogWrite(PIN_PWMB, -speed);
  } else {
    // Brake / Stop
    digitalWrite(PIN_BIN1, LOW);
    digitalWrite(PIN_BIN2, LOW);
    analogWrite(PIN_PWMB, 0);
  }
}

void stopMotors() {
  setLeftMotor(0);
  setRightMotor(0);
}

void printHelp() {
  Serial.println();
  Serial.println("=== ESP32 TB6612FNG Motor Test ===");
  Serial.println("  w     : Clockwise (both motors)");
  Serial.println("  s     : Anticlockwise (both motors)");
  Serial.println("  a     : Turn Left  (left slower, right faster)");
  Serial.println("  d     : Turn Right (right slower, left faster)");
  Serial.println("  x / _ : Stop both motors");
  Serial.println("  + / - : Increase / decrease base speed");
  Serial.println("  e     : Show encoder ticks");
  Serial.print("Current base speed: ");
  Serial.println(baseSpeed);
}

void setup() {
  Serial.begin(115200);
  delay(300);

  pinMode(PIN_PWMA, OUTPUT);
  pinMode(PIN_AIN1, OUTPUT);
  pinMode(PIN_AIN2, OUTPUT);

  pinMode(PIN_PWMB, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT);
  pinMode(PIN_BIN2, OUTPUT);

  pinMode(PIN_STBY, OUTPUT);
  digitalWrite(PIN_STBY, HIGH);  // Enable TB6612FNG driver

  // Optional encoder pins
  pinMode(PIN_ENC_L_A, INPUT_PULLUP);
  pinMode(PIN_ENC_L_B, INPUT_PULLUP);
  pinMode(PIN_ENC_R_A, INPUT_PULLUP);
  pinMode(PIN_ENC_R_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), onLeftEncoderA, RISING);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), onRightEncoderA, RISING);

  stopMotors();
  printHelp();
}

void loop() {
  if (!Serial.available()) {
    return;
  }

  char cmd = Serial.read();
  if (cmd == '\r' || cmd == '\n') {
    return;
  }

  // Normalize uppercase to lowercase
  if (cmd >= 'A' && cmd <= 'Z') {
    cmd = cmd - 'A' + 'a';
  }

  switch (cmd) {
    case 'w': {
      setLeftMotor(baseSpeed);
      setRightMotor(baseSpeed);
      Serial.printf("[W] Clockwise     | L=%d  R=%d\n", baseSpeed, baseSpeed);
      break;
    }
    case 's': {
      setLeftMotor(-baseSpeed);
      setRightMotor(-baseSpeed);
      Serial.printf("[S] Anticlockwise | L=%d  R=%d\n", -baseSpeed, -baseSpeed);
      break;
    }
    case 'a': {
      int leftSpd = max(0, baseSpeed - TURN_SLOW_DELTA);
      int rightSpd = min(255, baseSpeed + TURN_FAST_DELTA);
      setLeftMotor(leftSpd);
      setRightMotor(rightSpd);
      Serial.printf("[A] Turn Left     | L=%d  R=%d\n", leftSpd, rightSpd);
      break;
    }
    case 'd': {
      int leftSpd = min(255, baseSpeed + TURN_FAST_DELTA);
      int rightSpd = max(0, baseSpeed - TURN_SLOW_DELTA);
      setLeftMotor(leftSpd);
      setRightMotor(rightSpd);
      Serial.printf("[D] Turn Right    | L=%d  R=%d\n", leftSpd, rightSpd);
      break;
    }
    case 'x':
    case ' ': {
      stopMotors();
      Serial.println("[STOP] Motors stopped");
      break;
    }
    case '+':
    case '=': {
      baseSpeed = min(255, baseSpeed + 20);
      Serial.printf("Base speed increased to %d\n", baseSpeed);
      break;
    }
    case '-': {
      baseSpeed = max(60, baseSpeed - 20);
      Serial.printf("Base speed decreased to %d\n", baseSpeed);
      break;
    }
    case 'e': {
      noInterrupts();
      long l = leftTicks;
      long r = rightTicks;
      interrupts();
      Serial.printf("Encoders | Left=%ld  Right=%ld\n", l, r);
      break;
    }
    case 'h':
    case '?': {
      printHelp();
      break;
    }
    default:
      Serial.printf("Unknown command '%c' (press 'h' for help)\n", cmd);
      break;
  }
}
