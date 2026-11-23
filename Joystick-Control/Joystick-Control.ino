#include <Wire.h>
#include <LiquidCrystal.h>

LiquidCrystal lcd(37, 36, 35, 34, 33, 32);

const byte COMPASS_ADDRESS = 0x60;

const int BUTTON_PIN = 19;

const int ENCA_RIGHT = 2;
const int ENCA_LEFT = 3;

const int MOTOR_L_DIR = 7;
const int MOTOR_R_DIR = 8;
const int MOTOR_L_PWM = 9;
const int MOTOR_R_PWM = 10;

const int L_FORWARD = HIGH;
const int R_FORWARD = HIGH;

// Run diagnostic test 'c' and rotate the robot to the RIGHT by hand.
//  Heading increases -> COMPASS_SIGN = 1
//  Heading decreases -> COMPASS_SIGN = -1
const int COMPASS_SIGN = 1;
// =============================================================

const int L_BACKWARD = (L_FORWARD == HIGH) ? LOW : HIGH;
const int R_BACKWARD = (R_FORWARD == HIGH) ? LOW : HIGH;

volatile unsigned long pulsesLeft = 0;
volatile unsigned long pulsesRight = 0;

const float PULSES_PER_CM = 833.0 / 67.0;

const int SPEED_75 = 191;
const int SPEED_25 = 64;
const int SPEED_50 = 128;

// Turning: speed ramps from MIN to MAX as the heading error grows.
const int MIN_TURN_PWM = 100;
const int MAX_TURN_PWM = 150;

const float STEER_GAIN = 1.0;  // PWM units per degree of heading error

const float TURN_TOLERANCE = 4.0;
const unsigned long MOVE_TIMEOUT = 15000;

// Set whenever a step fails, so the display and Serial say why.
const char* failReason = "";

void setup() {
  pinMode(MOTOR_L_DIR, OUTPUT);
  pinMode(MOTOR_R_DIR, OUTPUT);
  pinMode(MOTOR_L_PWM, OUTPUT);
  pinMode(MOTOR_R_PWM, OUTPUT);

  stopMotors();

  // Assumes the button connects pin 19 to GND when pressed.
  pinMode(BUTTON_PIN, INPUT_PULLUP);

  pinMode(ENCA_LEFT, INPUT);
  pinMode(ENCA_RIGHT, INPUT);

  attachInterrupt(digitalPinToInterrupt(ENCA_LEFT), countLeft, RISING);
  attachInterrupt(digitalPinToInterrupt(ENCA_RIGHT), countRight, RISING);

  Wire.begin();
  Serial.begin(9600);

  lcd.begin(16, 2);
  showMessage("Ready", "Press joystick");
}

void loop() {
  if (digitalRead(BUTTON_PIN) == LOW) {
    delay(30);  // Debounce the button

    if (digitalRead(BUTTON_PIN) == LOW) {
      // Wait for release before starting.
      while (digitalRead(BUTTON_PIN) == LOW) {
        delay(10);
      }

      delay(30);

      failReason = "";
      bool completed = runRoute();
      stopMotors();

      if (completed) {
        showMessage("Route finished", "Press again");
      } else {
        showMessage("Route stopped", failReason);
        Serial.print(F("Route stopped: "));
        Serial.println(failReason);
      }

      // Ignore any press held at the end of the route.
      while (digitalRead(BUTTON_PIN) == LOW) {
        delay(10);
      }

      delay(100);
    }
  }
}

void countLeft() {
  pulsesLeft++;
}

void countRight() {
  pulsesRight++;
}

void stopMotors() {
  analogWrite(MOTOR_L_PWM, 0);
  analogWrite(MOTOR_R_PWM, 0);
}

void showMessage(const char* first, const char* second) {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(first);
  lcd.setCursor(0, 1);
  lcd.print(second);
}

float normalizeHeading(float heading) {
  while (heading < 0) {
    heading += 360;
  }

  while (heading >= 360) {
    heading -= 360;
  }

  return heading;
}

float headingDifference(float target, float current) {
  float difference = target - current;

  while (difference > 180) {
    difference -= 360;
  }

  while (difference < -180) {
    difference += 360;
  }

  return difference;
}

// Single attempt at reading the compass. Returns -1 on failure.
float readHeadingOnce() {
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

// Tries up to 3 times so one glitch does not abort the route.
float readHeading() {
  for (int i = 0; i < 3; i++) {
    float heading = readHeadingOnce();

    if (heading >= 0) {
      return heading;
    }

    delay(3);
  }

  return -1;
}

bool driveDistance(float distanceCM, int speed, float targetHeading) {
  stopMotors();

  noInterrupts();
  pulsesLeft = 0;
  pulsesRight = 0;
  interrupts();

  unsigned long targetPulses =
    (unsigned long)(distanceCM * PULSES_PER_CM + 0.5);

  digitalWrite(MOTOR_L_DIR, L_FORWARD);
  digitalWrite(MOTOR_R_DIR, R_FORWARD);

  // Limit steering to a fraction of the speed so slow runs
  // (25%) are not dominated by the correction.
  int maxCorrection = speed / 4;

  unsigned long startTime = millis();

  while (millis() - startTime < MOVE_TIMEOUT) {
    noInterrupts();
    unsigned long leftNow = pulsesLeft;
    unsigned long rightNow = pulsesRight;
    interrupts();

    // Average wheel travel determines the distance.
    float averagePulses = (leftNow + rightNow) / 2.0;

    if (averagePulses >= targetPulses) {
      stopMotors();
      delay(250);
      return true;
    }

    float heading = readHeading();

    if (heading < 0) {
      stopMotors();
      failReason = "Compass read";
      return false;
    }

    // Positive error * COMPASS_SIGN means the target is to the right.
    float error = headingDifference(targetHeading, heading) * COMPASS_SIGN;

    int correction = constrain((int)(error * STEER_GAIN),
                               -maxCorrection, maxCorrection);

    // Target to the right: left wheel faster, right wheel slower.
    int leftSpeed = constrain(speed + correction, 0, 255);
    int rightSpeed = constrain(speed - correction, 0, 255);

    analogWrite(MOTOR_L_PWM, leftSpeed);
    analogWrite(MOTOR_R_PWM, rightSpeed);

    delay(10);
  }

  stopMotors();
  failReason = "Drive timeout";
  return false;
}

bool turnToHeading(float targetHeading) {
  stopMotors();

  unsigned long startTime = millis();
  unsigned long settledSince = 0;
  bool settling = false;

  while (millis() - startTime < MOVE_TIMEOUT) {
    float heading = readHeading();

    if (heading < 0) {
      stopMotors();
      failReason = "Compass read";
      return false;
    }

    float rawError = headingDifference(targetHeading, heading);

    if (rawError >= -TURN_TOLERANCE &&
        rawError <= TURN_TOLERANCE) {
      stopMotors();

      if (!settling) {
        settledSince = millis();
        settling = true;
      }

      // Confirm it remains near the target after stopping.
      if (millis() - settledSince >= 250) {
        return true;
      }
    } else {
      settling = false;

      // Positive error * COMPASS_SIGN means the target is to the right.
      if (rawError * COMPASS_SIGN > 0) {
        // Turn right
        digitalWrite(MOTOR_L_DIR, L_FORWARD);
        digitalWrite(MOTOR_R_DIR, R_BACKWARD);
      } else {
        // Turn left
        digitalWrite(MOTOR_L_DIR, L_BACKWARD);
        digitalWrite(MOTOR_R_DIR, R_FORWARD);
      }

      // Slow down as the target gets closer to reduce overshoot.
      int pwm = constrain((int)(MIN_TURN_PWM + abs(rawError) * 0.8),
                          MIN_TURN_PWM, MAX_TURN_PWM);

      analogWrite(MOTOR_L_PWM, pwm);
      analogWrite(MOTOR_R_PWM, pwm);
    }

    delay(20);
  }

  stopMotors();
  failReason = "Turn timeout";
  return false;
}

bool runRoute() {
  float startHeading = readHeading();

  if (startHeading < 0) {
    failReason = "Compass read";
    return false;
  }

  // A left turn changes the heading by -110 when the compass increases
  // clockwise (COMPASS_SIGN = 1), and by +110 when it does not.
  float secondHeading = normalizeHeading(startHeading - COMPASS_SIGN * 110.0);
  float thirdHeading = normalizeHeading(startHeading - COMPASS_SIGN * 220.0);

  showMessage("Step 1", "20 cm at 75%");
  if (!driveDistance(20, SPEED_75, startHeading)) {
    return false;
  }

  showMessage("Step 2", "Left 110 deg");
  if (!turnToHeading(secondHeading)) {
    return false;
  }

  showMessage("Step 3", "13 cm at 25%");
  if (!driveDistance(13, SPEED_25, secondHeading)) {
    return false;
  }

  showMessage("Step 4", "Left 110 deg");
  if (!turnToHeading(thirdHeading)) {
    return false;
  }

  showMessage("Step 5", "20 cm at 50%");
  if (!driveDistance(20, SPEED_50, thirdHeading)) {
    return false;
  }

  return true;
}