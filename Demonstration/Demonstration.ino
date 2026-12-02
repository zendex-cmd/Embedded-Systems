#include <Wire.h>
#include <LiquidCrystal.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

LiquidCrystal lcd(37, 36, 35, 34, 33, 32);

//Pins and settings
const byte MODE_BUTTON_PIN = 5;
volatile bool joystickMode = false;
bool modeChanged = true;

const byte COMPASS_ADDRESS = 0x60;

float compassOffset = 0.0;
bool compassCalibrated = false;

const int MOTOR_L_DIR = 7;
const int MOTOR_R_DIR = 8;
const int MOTOR_L_PWM = 9;
const int MOTOR_R_PWM = 10;

const int FORWARD  = HIGH;
const int BACKWARD = LOW;

const int JOY_FORWARD  = LOW;
const int JOY_BACKWARD = HIGH;

int driveSpeed = 200;
const int TURN_SPEED = 130;

const int ENCA_RIGHT = 2;
const int ENCA_LEFT = 3;

volatile unsigned long pulseCount_L = 0;
volatile unsigned long pulseCount_R = 0;

const float PULSES_PER_CM = 13.2;
const float MAX_DISTANCE_CM = 50.0;
const float TURN_TOLERANCE = 4.0;

const unsigned long DRIVE_TIMEOUT = 30000;
const unsigned long DRIVE_STALL_TIMEOUT = 2000;
const unsigned long MAX_WHEEL_GAP_PULSES = 80;
const unsigned long TURN_TIMEOUT = 15000;

const byte xPin = A8;
const byte yPin = A9;

const int ADC_MAX = 1023;

const int X_DEADZONE_LOW = 470;
const int X_DEADZONE_HIGH = 570;
const int Y_DEADZONE_LOW = 470;
const int Y_DEADZONE_HIGH = 570;

const byte CMD_BUF_SIZE = 40;
char cmdBuf[CMD_BUF_SIZE];
byte cmdLen = 0;

// Motors and LCD
// Stop both wheels
void stopMotors() {
  analogWrite(MOTOR_L_PWM, 0);
  analogWrite(MOTOR_R_PWM, 0);
}

void countPulse_L() { pulseCount_L++; }
void countPulse_R() { pulseCount_R++; }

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

// Mode button (ESP/joystick)
void checkModeButton() {
  static bool lastState = HIGH;
  static unsigned long lastChange = 0;

  bool state = digitalRead(MODE_BUTTON_PIN);

  if (state != lastState && millis() - lastChange > 50) {
    lastChange = millis();
    lastState = state;

    if (state == LOW) {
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
  Serial.print("Selected speed: ");
  Serial.println(driveSpeed);

  if (targetPulses == 0) {
    Serial.println("Distance is zero.");
    return;
  }
  if (driveSpeed == 0) {
    lcdPrintLine(2, "Speed is zero");
    stopMotors();
    return;
  }

  noInterrupts();
  pulseCount_L = 0;
  pulseCount_R = 0;
  interrupts();

  digitalWrite(MOTOR_L_DIR, forward ? FORWARD : BACKWARD);
  digitalWrite(MOTOR_R_DIR, forward ? FORWARD : BACKWARD);

  unsigned long startTime = millis();
  unsigned long lastProgressTime = startTime;
  unsigned long previousL = 0;
  unsigned long previousR = 0;
  bool reachedTarget = false;
  bool aborted = false;
  const char *failure = NULL;

  analogWrite(MOTOR_L_PWM, driveSpeed);
  analogWrite(MOTOR_R_PWM, driveSpeed);

  while (true) {
    checkModeButton();
    if (joystickMode) {
      aborted = true;
      break;
    }

    noInterrupts();
    unsigned long leftNow = pulseCount_L;
    unsigned long rightNow = pulseCount_R;
    interrupts();

    unsigned long now = millis();
    if (leftNow != previousL || rightNow != previousR) {
      lastProgressTime = now;
      previousL = leftNow;
      previousR = rightNow;
    }

    if (leftNow >= targetPulses || rightNow >= targetPulses) {
      reachedTarget = true;
      break;
    }

    unsigned long gap = (leftNow > rightNow) ?
                        (leftNow - rightNow) : (rightNow - leftNow);
    if (gap > MAX_WHEEL_GAP_PULSES) {
      failure = "Wheel mismatch";
      break;
    }
    if (now - lastProgressTime >= DRIVE_STALL_TIMEOUT) {
      failure = "Encoder stall";
      break;
    }
    if (now - startTime >= DRIVE_TIMEOUT) {
      failure = "Drive timeout";
      break;
    }
  }

  stopMotors();

  delay(100);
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

  if (failure != NULL) {
    Serial.print("Drive stopped: ");
    Serial.println(failure);
    lcdPrintLine(1, failure);
  } else if (reachedTarget) {
    Serial.println("Drive completed (safe synchronized stop).");
  }
}

// Compass
// Keep a compass angle between 0 and 359
float normalizeHeading(float heading) {
  while (heading < 0) heading += 360;
  while (heading >= 360) heading -= 360;
  return heading;
}

// Find the shortest difference between two compass headings
float headingDifference(float target, float current) {
  float difference = target - current;
  while (difference > 180) difference -= 360;
  while (difference < -180) difference += 360;
  return difference;
}

// Read the compass before applying the North calibration
float readRawHeading() {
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

// Read the compass with the North calibration applied
float readHeading() {
  if (!compassCalibrated) {
    return -1;
  }

  float rawHeading = readRawHeading();
  if (rawHeading < 0) {
    return -1;
  }

  return normalizeHeading(rawHeading + compassOffset);
}

// The car must face North when it starts!!
bool calibrateCompass() {
  stopMotors();
  delay(300);

  float initialHeading = readRawHeading();

  if (initialHeading < 0) {
    compassCalibrated = false;
    lcdPrintLine(2, "Compass error");
    Serial.println("Compass calibration failed.");
    return false;
  }

  compassOffset = -initialHeading;
  compassCalibrated = true;

  Serial.print("Raw North reading: ");
  Serial.println(initialHeading, 1);
  Serial.print("Compass offset: ");
  Serial.println(compassOffset, 1);
  Serial.print("Corrected heading: ");
  Serial.println(readHeading(), 1);
  lcdPrintLine(2, "Compass calibrated");
  return true;
}

// Used by the North/East/South/West buttons.
bool turnToHeading(float targetHeading) {
  stopMotors();

  unsigned long startTime = millis();
  unsigned long settledSince = 0;
  bool settling = false;

  while (millis() - startTime < TURN_TIMEOUT) {
    checkModeButton();
    if (joystickMode) {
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

// Used by the slider
bool turnRelative(float requestedDegrees) {
  stopMotors();
  if (fabs(requestedDegrees) <= TURN_TOLERANCE) return true;

  float previousHeading = readHeading();
  if (previousHeading < 0) {
    lcdPrintLine(2, "Compass error");
    return false;
  }

  const bool clockwise = requestedDegrees > 0;
  const float targetTravel = fabs(requestedDegrees);
  float traveled = 0.0;
  unsigned long started = millis();
  unsigned long lastProgress = started;
  const unsigned long relativeTimeout = 30000UL;

  digitalWrite(MOTOR_L_DIR, clockwise ? FORWARD : BACKWARD);
  digitalWrite(MOTOR_R_DIR, clockwise ? BACKWARD : FORWARD);
  analogWrite(MOTOR_L_PWM, TURN_SPEED);
  analogWrite(MOTOR_R_PWM, TURN_SPEED);

  while (millis() - started < relativeTimeout) {
    checkModeButton();
    if (joystickMode) {
      stopMotors();
      return false;
    }

    float heading = readHeading();
    if (heading < 0) {
      stopMotors();
      lcdPrintLine(2, "Compass error");
      return false;
    }

    float change = headingDifference(heading, previousHeading);
    previousHeading = heading;

    if (fabs(change) > 60.0) {
      stopMotors();
      lcdPrintLine(2, "Compass jump");
      return false;
    }

    traveled += clockwise ? change : -change;
    if (traveled < 0) traveled = 0;
    if (fabs(change) > 0.2) lastProgress = millis();

    if (traveled >= targetTravel - TURN_TOLERANCE) {
      stopMotors();
      Serial.print("Relative turn completed, measured: ");
      Serial.println(traveled, 1);
      return true;
    }
    if (millis() - lastProgress > 2500UL) {
      stopMotors();
      lcdPrintLine(2, "Turn stalled");
      return false;
    }
    delay(20);
  }

  stopMotors();
  lcdPrintLine(2, "Turn timeout");
  return false;
}

// Web page and serial commands
void processCommand(char *cmd) {

  if (strncmp(cmd, "Speed:", 6) == 0) {
    const char *number = cmd + 6;
    if (*number == '\0' || strlen(number) > 3) {
      lcdPrintLine(2, "Invalid speed");
      return;
    }
    for (const char *p = number; *p; ++p) {
      if (*p < '0' || *p > '9') {
        lcdPrintLine(2, "Invalid speed");
        return;
      }
    }
    int requestedSpeed = atoi(number);
    if (requestedSpeed > 255) {
      lcdPrintLine(2, "Speed out of range");
      return;
    }
    driveSpeed = requestedSpeed;
    showText(cmd);
    lcdPrintLine(2, "Speed updated");
    return;
  }

  if (strncmp(cmd, "find:", 5) == 0) {
    float destination;
    if (strcmp(cmd, "find:North") == 0) destination = 0.0;
    else if (strcmp(cmd, "find:East") == 0) destination = 90.0;
    else if (strcmp(cmd, "find:South") == 0) destination = 180.0;
    else if (strcmp(cmd, "find:West") == 0) destination = 270.0;
    else {
      lcdPrintLine(2, "Invalid direction");
      return;
    }
    lcdPrintLine(0, "MODE: ESP/SERIAL");
    lcdPrintLine(1, cmd);
    lcdPrintLine(2, "Heading: --");
    lcdPrintLine(3, "Finding direction");

    bool ok = turnToHeading(destination);
    stopMotors();
    if (modeChanged) return;

    float actualHeading = readHeading();
    if (actualHeading >= 0) {
      const char *directions[] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};
      int directionIndex = ((int)((actualHeading + 22.5) / 45.0)) % 8;
      lcdPrintLine(2, "Heading:");
      lcd.setCursor(9, 2);
      lcd.print(actualHeading, 1);
      lcd.print(" ");
      lcd.print(directions[directionIndex]);
    } else {
      lcdPrintLine(2, "Compass error");
    }

    lcdPrintLine(3, ok ? "Direction found" : "Turn failed");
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

    float currentHeading = readHeading();

    if (currentHeading < 0) {
      Serial.println("Error: compass reading failed.");
      lcdPrintLine(2, "Compass error");
      return;
    }

    Serial.print("Current heading: ");
    Serial.println(currentHeading, 1);
    Serial.print("Requested relative turn: ");
    Serial.println(value, 1);

    lcdPrintLine(2, "Turning...");

    bool ok = turnRelative(value);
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
  Serial.println("Use Move:, Turn:, Speed:, find:North/East/South/West or LCD:");
  lcdPrintLine(2, "Unknown command");
}

// Read one complete message at a time from the ESP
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

// Joystick
// Use joystick position to choose direction and speed
void controlMotors(int xValue, int yValue) {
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

// Read the joystick and refresh its LCD numbers
void joystickLoop() {
  static unsigned long lastMotorUpdate = 0;
  static unsigned long lastLcdUpdate = 0;

  unsigned long now = millis();

  if (now - lastMotorUpdate >= 30) {
    lastMotorUpdate = now;
    int xValue = analogRead(xPin);
    int yValue = analogRead(yPin);
    controlMotors(xValue, yValue);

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

// Setup and main loop
void setup() {
  Serial.begin(9600);
  Wire.begin();

  lcd.begin(20, 4);
  lcd.clear();

  pinMode(MODE_BUTTON_PIN, INPUT_PULLUP);

  pinMode(ENCA_LEFT, INPUT);
  pinMode(ENCA_RIGHT, INPUT);

  pinMode(MOTOR_L_DIR, OUTPUT);
  pinMode(MOTOR_R_DIR, OUTPUT);
  pinMode(MOTOR_L_PWM, OUTPUT);
  pinMode(MOTOR_R_PWM, OUTPUT);

  stopMotors();

  calibrateCompass();

  attachInterrupt(digitalPinToInterrupt(ENCA_LEFT), countPulse_L, RISING);
  attachInterrupt(digitalPinToInterrupt(ENCA_RIGHT), countPulse_R, RISING);

  Serial.println("Ready!");
  Serial.println("Press button to switch ESP/JOYSTICK mode.");
  Serial.println("Commands: Move:N (-50..50), Turn:N (-360..360)");
  Serial.println("Speed:N (0..255), find:North/East/South/West");
}

void loop() {
  checkModeButton();

  if (modeChanged) {
    modeChanged = false;
    stopMotors();
    cmdLen = 0;
    showMode();
  }

  if (joystickMode) {
    while (Serial.available() > 0) Serial.read();
    joystickLoop();
  } else {
    readSerialCommand();
  }
}
