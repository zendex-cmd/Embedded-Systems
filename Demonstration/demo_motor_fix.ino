#include <Wire.h>
#include <LiquidCrystal.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

LiquidCrystal lcd(37, 36, 35, 34, 33, 32);

// ==================================================
// MODE SWITCH
// ==================================================
const byte MODE_BUTTON_PIN = 4;      // button between pin 4 and GND
volatile bool joystickMode = false;  // false = ESP/serial mode, true = joystick mode
bool modeChanged = true;             // forces the screen to draw at startup

// ==================================================
// COMPASS
// ==================================================
const byte COMPASS_ADDRESS = 0x60;

// ==================================================
// MOTORS
// ==================================================
const int MOTOR_L_DIR = 7;
const int MOTOR_R_DIR = 8;
const int MOTOR_L_PWM = 9;
const int MOTOR_R_PWM = 10;

// NOTE: your two original programs used opposite direction levels.
// ESP code:      forward = HIGH
// Joystick code: forward = LOW (Motor_forward 0)
// Both are kept as originals. If one mode drives backwards, flip its pair.
const int FORWARD  = HIGH;
const int BACKWARD = LOW;

const int JOY_FORWARD  = LOW;
const int JOY_BACKWARD = HIGH;

const int DRIVE_SPEED = 255;
const int TURN_SPEED = 130;

// ==================================================
// ENCODERS
// ==================================================
const int ENCA_RIGHT = 2;
const int ENCA_LEFT = 3;

volatile unsigned long pulseCount_L = 0;
volatile unsigned long pulseCount_R = 0;

// Debounce: ignore pulses closer together than this (microseconds)
const unsigned long MIN_PULSE_US = 300;
volatile unsigned long lastPulseL = 0;
volatile unsigned long lastPulseR = 0;

const float PULSES_PER_CM = 13.2;
const float MAX_DISTANCE_CM = 50.0;
const float TURN_TOLERANCE = 4.0;

const unsigned long DRIVE_TIMEOUT = 10000;
const unsigned long TURN_TIMEOUT = 15000;

// Stall detection (driveDistance)
const unsigned long STALL_GRACE_MS = 400;   // ignore stalls during start-up
const unsigned long STALL_LIMIT_MS = 300;   // encoder silent this long = stalled
const unsigned long DEBUG_PRINT_MS = 100;   // how often to print counts

// ==================================================
// JOYSTICK
// ==================================================
const byte xPin = A8;
const byte yPin = A9;

const int ADC_MAX = 1023;

const int X_DEADZONE_LOW = 470;
const int X_DEADZONE_HIGH = 570;
const int Y_DEADZONE_LOW = 470;
const int Y_DEADZONE_HIGH = 570;

// ==================================================
// SERIAL COMMAND BUFFER
// ==================================================
const byte CMD_BUF_SIZE = 40;
char cmdBuf[CMD_BUF_SIZE];
byte cmdLen = 0;

// ==================================================
// BASIC HELPERS
// ==================================================
void stopMotors() {
  analogWrite(MOTOR_L_PWM, 0);
  analogWrite(MOTOR_R_PWM, 0);
}

void countPulse_L() {
  unsigned long t = micros();
  if (t - lastPulseL > MIN_PULSE_US) {
    pulseCount_L++;
    lastPulseL = t;
  }
}

void countPulse_R() {
  unsigned long t = micros();
  if (t - lastPulseR > MIN_PULSE_US) {
    pulseCount_R++;
    lastPulseR = t;
  }
}

void lcdPrintLine(byte row, const char *text) {
  lcd.setCursor(0, row);

  byte i = 0;
  while (text[i] != '\0' && i < 20) {
    lcd.print(text[i]);
    i++;
  }

  while (i < 20) {
    lcd.print(' ');
    i++;
  }
}

void showText(const char *text) {
  lcd.clear();

  byte row = 0;
  byte col = 0;

  while (*text != '\0' && row < 4) {
    if (*text == '\n') {
      row++;
      col = 0;
      text++;
      continue;
    }

    lcd.setCursor(col, row);
    lcd.print(*text);

    text++;
    col++;

    if (col >= 20) {
      col = 0;
      row++;
    }
  }
}

void showCounts(unsigned long leftCount, unsigned long rightCount) {
  lcd.setCursor(0, 2);
  lcd.print("Left: ");
  lcd.print(leftCount);
  lcd.print("          ");

  lcd.setCursor(0, 3);
  lcd.print("Right: ");
  lcd.print(rightCount);
  lcd.print("          ");
}

// ==================================================
// MODE BUTTON (polled + debounced)
// Called from loop() AND from inside blocking loops,
// so pressing it aborts a drive/turn in progress.
// ==================================================
void checkModeButton() {
  static bool lastState = HIGH;
  static unsigned long lastChange = 0;

  bool state = digitalRead(MODE_BUTTON_PIN);

  if (state != lastState && millis() - lastChange > 50) {
    lastChange = millis();
    lastState = state;

    if (state == LOW) {            // pressed
      joystickMode = !joystickMode;
      modeChanged = true;
      stopMotors();
    }
  }
}

void showMode() {
  lcd.clear();
  if (joystickMode) {
    lcdPrintLine(0, "MODE: JOYSTICK");
    Serial.println("Mode: JOYSTICK");
  } else {
    lcdPrintLine(0, "MODE: ESP/SERIAL");
    lcdPrintLine(1, "Send command");
    Serial.println("Mode: ESP/SERIAL");
  }
}

// ==================================================
// ESP MODE: DRIVE
// Both wheels stop together when the AVERAGE pulse count
// reaches the target, so one bad encoder can't leave a
// single wheel running. A stall check stops everything if
// either encoder stops counting.
// ==================================================
void driveDistance(float distanceCm) {
  bool forward = (distanceCm >= 0);
  float absCm = fabs(distanceCm);

  unsigned long targetPulses = (unsigned long)(absCm * PULSES_PER_CM + 0.5);

  Serial.print("Driving ");
  Serial.print(forward ? "forward " : "backward ");
  Serial.print(absCm, 1);
  Serial.println(" cm");

  Serial.print("Target pulses: ");
  Serial.println(targetPulses);

  if (targetPulses == 0) {
    Serial.println("Distance is zero.");
    return;
  }

  noInterrupts();
  pulseCount_L = 0;
  pulseCount_R = 0;
  interrupts();

  digitalWrite(MOTOR_L_DIR, forward ? FORWARD : BACKWARD);
  digitalWrite(MOTOR_R_DIR, forward ? FORWARD : BACKWARD);

  unsigned long startTime = millis();
  bool timedOut = false;
  bool aborted = false;
  bool stalled = false;
  char stalledSide = ' ';

  unsigned long lastL = 0, lastR = 0;
  unsigned long lastChangeL = startTime, lastChangeR = startTime;
  unsigned long lastPrint = 0;

  analogWrite(MOTOR_L_PWM, DRIVE_SPEED);
  analogWrite(MOTOR_R_PWM, DRIVE_SPEED);

  while (true) {
    checkModeButton();
    if (joystickMode) {            // button pressed: abort
      aborted = true;
      break;
    }

    noInterrupts();
    unsigned long leftNow = pulseCount_L;
    unsigned long rightNow = pulseCount_R;
    interrupts();

    unsigned long now = millis();

    // track when each encoder last moved
    if (leftNow != lastL)  { lastL = leftNow;  lastChangeL = now; }
    if (rightNow != lastR) { lastR = rightNow; lastChangeR = now; }

    // debug print
    if (now - lastPrint >= DEBUG_PRINT_MS) {
      lastPrint = now;
      Serial.print(now - startTime);
      Serial.print(" ms  L=");
      Serial.print(leftNow);
      Serial.print("  R=");
      Serial.println(rightNow);
    }

    // stop BOTH wheels together when the average reaches the target
    if ((leftNow + rightNow) / 2 >= targetPulses) break;

    // stall check (after start-up grace period)
    if (now - startTime > STALL_GRACE_MS) {
      if (now - lastChangeL > STALL_LIMIT_MS) { stalled = true; stalledSide = 'L'; break; }
      if (now - lastChangeR > STALL_LIMIT_MS) { stalled = true; stalledSide = 'R'; break; }
    }

    if (now - startTime >= DRIVE_TIMEOUT) {
      timedOut = true;
      break;
    }
  }

  stopMotors();

  noInterrupts();
  unsigned long finalL = pulseCount_L;
  unsigned long finalR = pulseCount_R;
  interrupts();

  if (aborted) {
    Serial.println("Drive aborted: switched to joystick mode.");
    return;
  }

  showCounts(finalL, finalR);

  Serial.print("Left pulses: ");
  Serial.println(finalL);
  Serial.print("Right pulses: ");
  Serial.println(finalR);

  if (stalled) {
    Serial.print("Drive stopped: ");
    Serial.print(stalledSide);
    Serial.println(" encoder stopped counting.");
    lcdPrintLine(1, stalledSide == 'L' ? "Left stalled" : "Right stalled");
  } else if (timedOut) {
    Serial.println("Drive stopped: timeout.");
  } else {
    Serial.println("Drive complete.");
  }
}

// ==================================================
// ESP MODE: COMPASS / TURN
// ==================================================
float normalizeHeading(float heading) {
  while (heading < 0) heading += 360;
  while (heading >= 360) heading -= 360;
  return heading;
}

float headingDifference(float target, float current) {
  float difference = target - current;
  while (difference > 180) difference -= 360;
  while (difference < -180) difference += 360;
  return difference;
}

float readHeading() {
  Wire.beginTransmission(COMPASS_ADDRESS);
  Wire.write(2);

  if (Wire.endTransmission() != 0) {
    return -1;
  }

  Wire.requestFrom(COMPASS_ADDRESS, (byte)2);

  if (Wire.available() < 2) {
    return -1;
  }

  unsigned int upperByte = Wire.read();
  unsigned int lowerByte = Wire.read();

  unsigned int raw = upperByte * 256 + lowerByte;

  if (raw > 3599) {
    return -1;
  }

  return raw / 10.0;
}

bool turnToHeading(float targetHeading) {
  stopMotors();

  unsigned long startTime = millis();
  unsigned long settledSince = 0;
  bool settling = false;

  while (millis() - startTime < TURN_TIMEOUT) {
    checkModeButton();
    if (joystickMode) {            // button pressed: abort
      stopMotors();
      return false;
    }

    float heading = readHeading();

    if (heading < 0) {
      stopMotors();
      return false;
    }

    float error = headingDifference(targetHeading, heading);

    if (error >= -TURN_TOLERANCE && error <= TURN_TOLERANCE) {
      stopMotors();

      if (!settling) {
        settledSince = millis();
        settling = true;
      }

      if (millis() - settledSince >= 250) {
        return true;
      }
    } else {
      settling = false;

      if (error > 0) {
        digitalWrite(MOTOR_L_DIR, FORWARD);
        digitalWrite(MOTOR_R_DIR, BACKWARD);
      } else {
        digitalWrite(MOTOR_L_DIR, BACKWARD);
        digitalWrite(MOTOR_R_DIR, FORWARD);
      }

      analogWrite(MOTOR_L_PWM, TURN_SPEED);
      analogWrite(MOTOR_R_PWM, TURN_SPEED);
    }

    delay(20);
  }

  stopMotors();
  return false;
}

// ==================================================
// ESP MODE: COMMAND PROCESSING
// ==================================================
void processCommand(char *cmd) {

  // Find North command
  if (strcmp(cmd, "find:North") == 0) {
    showText(cmd);

    Serial.println("Finding North...");
    lcdPrintLine(2, "Finding North...");

    bool ok = turnToHeading(0.0);
    stopMotors();

    if (ok) {
      Serial.println("Now facing North!");
      lcdPrintLine(2, "Facing North!");
    } else {
      Serial.println("Failed to find North.");
      lcdPrintLine(2, "North failed");
    }

    return;
  }

  if (strncmp(cmd, "LCD:", 4) == 0) {
    showText(cmd + 4);
    Serial.println("LCD message displayed.");
    return;
  }

  showText(cmd);

  if (strncmp(cmd, "Move:", 5) == 0) {
    char *numStr = cmd + 5;
    char *endPtr;

    float value = strtod(numStr, &endPtr);

    if (endPtr == numStr || *endPtr != '\0' || isnan(value) || isinf(value)) {
      Serial.println("Error: invalid distance.");
      lcdPrintLine(2, "Invalid distance");
      return;
    }

    if (value < -MAX_DISTANCE_CM || value > MAX_DISTANCE_CM) {
      Serial.println("Error: allowed -50 to 50 cm.");
      lcdPrintLine(2, "Out of range");
      return;
    }

    driveDistance(value);
    return;
  }

  if (strncmp(cmd, "Turn:", 5) == 0) {
    char *numStr = cmd + 5;
    char *endPtr;

    float value = strtod(numStr, &endPtr);

    if (endPtr == numStr || *endPtr != '\0' || isnan(value) || isinf(value)) {
      Serial.println("Error: invalid heading.");
      lcdPrintLine(2, "Invalid heading");
      return;
    }

    if (value < -360 || value > 360) {
      Serial.println("Error: allowed -360 to 360 degrees.");
      lcdPrintLine(2, "Out of range");
      return;
    }

    float targetHeading = (value >= 0)
        ? normalizeHeading(value)
        : normalizeHeading(-value + 180);
    float currentHeading = readHeading();

    if (currentHeading < 0) {
      Serial.println("Error: compass reading failed.");
      lcdPrintLine(2, "Compass error");
      return;
    }

    Serial.print("Current heading: ");
    Serial.println(currentHeading, 1);

    Serial.print("Target heading: ");
    Serial.println(targetHeading, 1);

    lcdPrintLine(2, "Turning...");

    bool ok = turnToHeading(targetHeading);
    stopMotors();

    if (ok) {
      float finalHeading = readHeading();

      if (finalHeading < 0) {
        Serial.println("Turn complete, but final compass read failed.");
        lcdPrintLine(2, "Compass error");
      } else {
        Serial.print("Now facing: ");
        Serial.println(finalHeading, 1);

        lcd.setCursor(0, 2);
        lcd.print("Facing: ");
        lcd.print(finalHeading, 1);
        lcd.print("       ");
      }
    } else {
      Serial.println("Turn failed (timeout, compass error or mode switch).");
      lcdPrintLine(2, "Turn failed");
    }

    return;
  }

  Serial.println("Error: unknown command.");
  Serial.println("Use Move:, Turn:, find:North or LCD:");
  lcdPrintLine(2, "Unknown command");
}

void readSerialCommand() {
  static bool overflow = false;

  while (Serial.available() > 0) {
    char c = Serial.read();

    if (c == '\n' || c == '\r') {
      if (overflow) {
        Serial.println("Error: command too long.");
      } else if (cmdLen > 0) {
        cmdBuf[cmdLen] = '\0';
        processCommand(cmdBuf);
      }

      cmdLen = 0;
      overflow = false;
    } else {
      if (!overflow && cmdLen < CMD_BUF_SIZE - 1) {
        cmdBuf[cmdLen++] = c;
      } else {
        overflow = true;
      }
    }
  }
}

// ==================================================
// JOYSTICK MODE
// ==================================================
void controlMotors(int xValue, int yValue) {
  // Y centered: stop the car
  if (yValue >= Y_DEADZONE_LOW && yValue <= Y_DEADZONE_HIGH) {
    stopMotors();
    return;
  }

  int baseSpeed;

  if (yValue > Y_DEADZONE_HIGH) {
    baseSpeed = map(yValue, Y_DEADZONE_HIGH, ADC_MAX, 0, 255);
    digitalWrite(MOTOR_L_DIR, JOY_FORWARD);
    digitalWrite(MOTOR_R_DIR, JOY_FORWARD);
  } else {
    baseSpeed = map(yValue, Y_DEADZONE_LOW, 0, 0, 255);
    digitalWrite(MOTOR_L_DIR, JOY_BACKWARD);
    digitalWrite(MOTOR_R_DIR, JOY_BACKWARD);
  }

  baseSpeed = constrain(baseSpeed, 0, 255);

  int leftSpeed = baseSpeed;
  int rightSpeed = baseSpeed;

  if (xValue < X_DEADZONE_LOW) {
    int turnAmount = map(xValue, X_DEADZONE_LOW, 0, 0, baseSpeed);
    leftSpeed -= constrain(turnAmount, 0, baseSpeed);
  } else if (xValue > X_DEADZONE_HIGH) {
    int turnAmount = map(xValue, X_DEADZONE_HIGH, ADC_MAX, 0, baseSpeed);
    rightSpeed -= constrain(turnAmount, 0, baseSpeed);
  }

  analogWrite(MOTOR_L_PWM, leftSpeed);
  analogWrite(MOTOR_R_PWM, rightSpeed);
}

void joystickLoop() {
  static unsigned long lastMotorUpdate = 0;
  static unsigned long lastLcdUpdate = 0;

  unsigned long now = millis();

  if (now - lastMotorUpdate >= 30) {
    lastMotorUpdate = now;
    int xValue = analogRead(xPin);
    int yValue = analogRead(yPin);
    controlMotors(xValue, yValue);

    // LCD refreshed less often to avoid flicker
    if (now - lastLcdUpdate >= 200) {
      lastLcdUpdate = now;

      int xPercent = (xValue * 100L) / ADC_MAX;
      int yPercent = (yValue * 100L) / ADC_MAX;

      lcd.setCursor(0, 1);
      lcd.print("X: ");
      lcd.print(xValue);
      lcd.print(" (");
      lcd.print(xPercent);
      lcd.print("%)    ");

      lcd.setCursor(0, 2);
      lcd.print("Y: ");
      lcd.print(yValue);
      lcd.print(" (");
      lcd.print(yPercent);
      lcd.print("%)    ");
    }
  }
}

// ==================================================
// SETUP / LOOP
// ==================================================
void setup() {
  Serial.begin(9600);
  Wire.begin();

  lcd.begin(20, 4);
  lcd.clear();

  pinMode(MODE_BUTTON_PIN, INPUT_PULLUP);

  // If your encoder outputs are open-collector, change these to INPUT_PULLUP
  pinMode(ENCA_LEFT, INPUT);
  pinMode(ENCA_RIGHT, INPUT);

  pinMode(MOTOR_L_DIR, OUTPUT);
  pinMode(MOTOR_R_DIR, OUTPUT);
  pinMode(MOTOR_L_PWM, OUTPUT);
  pinMode(MOTOR_R_PWM, OUTPUT);

  stopMotors();

  attachInterrupt(digitalPinToInterrupt(ENCA_LEFT), countPulse_L, RISING);
  attachInterrupt(digitalPinToInterrupt(ENCA_RIGHT), countPulse_R, RISING);

  Serial.println("Ready!");
  Serial.println("Press button to switch ESP/JOYSTICK mode.");
  Serial.println("Commands: Move:N (-50..50), Turn:N (-360..360),");
  Serial.println("          find:North, LCD:your text");
}

void loop() {
  checkModeButton();

  if (modeChanged) {
    modeChanged = false;
    stopMotors();
    cmdLen = 0;                    // drop any half-received command
    showMode();
  }

  if (joystickMode) {
    // Ignore serial commands while the joystick is in control
    while (Serial.available() > 0) Serial.read();
    joystickLoop();
  } else {
    readSerialCommand();
  }
}
