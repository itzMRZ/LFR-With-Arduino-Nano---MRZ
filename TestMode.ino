// TCRT5000 LFR - Test Mode for Arduino Nano with TB6612FNG Motor Driver
// Use this mode for testing without LiPo battery - USB power only
// Control via Serial Monitor at 9600 baud

int sensorPins[] = {A0, A1, A2, A3, A4, A5};
int sensorValues[6];
int sensorMin[6] = {1023, 1023, 1023, 1023, 1023, 1023};
int sensorMax[6] = {0, 0, 0, 0, 0, 0};
// Sensor calibration offsets to compensate for hardware differences
int sensorOffsets[6] = {0, 0, 15, 40, 0, 0}; // Sensor 2 reads ~15 lower, Sensor 3 reads ~40 lower
bool isCalibrated = false;

// Fixed threshold for consistent behavior - all sensors use same threshold
int sensorThreshold = 500; // Adjustable threshold for line detection

// TB6612FNG Motor Driver Pins
const int leftMotorPWM = 10;   // PWMA - Left motor speed control (D10)
const int leftMotorDir1 = 3;   // AIN1 - Left motor direction 1 (D3)
const int leftMotorDir2 = 2;   // AIN2 - Left motor direction 2 (D2)
const int rightMotorPWM = 9;   // PWMB - Right motor speed control (D9)
const int rightMotorDir1 = 5;  // BIN1 - Right motor direction 1 (D5)
const int rightMotorDir2 = 6;  // BIN2 - Right motor direction 2 (D6)
const int motorStandby = 4;    // STBY - Standby pin (D4) (HIGH = enabled)

// Test mode variables (optimized for memory)
byte testSpeed = 100; // Default test speed (reduced for USB power)
unsigned long lastSensorPrint = 0;
bool continuousSensorMode = false;
bool predictionMode = false; // New: prediction mode for decision analysis
bool motorsEnabled = false;

// PID variables (use smaller data types)
byte Kp = 30, Ki = 0, Kd = 15;
int error = 0, lastError = 0, integral = 0, derivative = 0, PID_value = 0;

byte baseSpeed = 150, maxSpeed = 200, minSpeed = 80;
int leftMotorSpeed = 0, rightMotorSpeed = 0;

enum RobotState {
  FOLLOWING, SHARP_LEFT, SHARP_RIGHT, MEDIUM_LEFT, MEDIUM_RIGHT,
  LOST_LINE, RECOVERY, T_INTERSECTION, Y_INTERSECTION,
  INTERSECTION_DECISION, TRACK_ENDED
};

// State variables (optimized)
byte currentState = 0; // Use byte instead of enum
int lastValidPosition = 2500, lastPosition = 2500;
bool lineDetected = false;
byte consecutiveLostReadings = 0, recoveryDirection = 0;

unsigned long intersectionStartTime = 0;
char intersectionDecision = 0;
byte consecutiveIntersectionReadings = 0;
bool justExitedIntersection = false;
unsigned long intersectionExitTime = 0;
byte continuousTurnCounter = 0;
bool inLongCurve = false;
byte consecutiveSharpTurns = 0;
char lastTurnDirection = 0;
unsigned long lastTurnTime = 0;
unsigned long totalRecoveryTime = 0;
byte trackWidthSamples[5] = {0}; // Reduced array size
byte sampleIndex = 0;
byte intersectionThreshold = 4;

void setup() {
  Serial.begin(9600);
  for (int i = 0; i < 6; i++) pinMode(sensorPins[i], INPUT);

  // TB6612FNG Motor Driver Pin Setup
  pinMode(leftMotorPWM, OUTPUT);
  pinMode(leftMotorDir1, OUTPUT);
  pinMode(leftMotorDir2, OUTPUT);
  pinMode(rightMotorPWM, OUTPUT);
  pinMode(rightMotorDir1, OUTPUT);
  pinMode(rightMotorDir2, OUTPUT);
  pinMode(motorStandby, OUTPUT);

  // Start with motors disabled for safety
  digitalWrite(motorStandby, LOW);
  motorsEnabled = false;

  pinMode(13, OUTPUT);
  digitalWrite(13, HIGH);

  // Test mode startup message
  Serial.println(F("============================"));
  Serial.println(F("  LFR TEST MODE - USB Only"));
  Serial.println(F("============================"));
  Serial.println();
  printHelp();
  Serial.println(F("Motors DISABLED. Type 'enable'."));
  Serial.println();
}

void calibrateSensors() {
  digitalWrite(13, HIGH);

  for (int i = 0; i < 3; i++) {
    digitalWrite(13, LOW);
    delay(100);
    digitalWrite(13, HIGH);
    delay(100);
  }

  // TB6612FNG calibration with improved motor control
  for (int i = 0; i < 600; i++) {
    if (i < 200) {
      // Oscillation phase - left/right turns
      if (i % 100 < 50) moveMotors(80, -80);
      else moveMotors(-80, 80);
    } else if (i < 400) {
      // Forward/backward phase
      if (i % 100 < 50) moveMotors(100, 100);
      else moveMotors(-100, -100);
    } else {
      // Fine oscillation phase
      if (i % 60 < 30) moveMotors(60, -60);
      else moveMotors(-60, 60);
    }

    for (int j = 0; j < 6; j++) {
      int value = analogRead(sensorPins[j]);
      // Apply offset during calibration too
      value += sensorOffsets[j];
      value = constrain(value, 0, 1023);
      if (value < sensorMin[j]) sensorMin[j] = value;
      if (value > sensorMax[j]) sensorMax[j] = value;
    }
    delay(10);
  }

  moveMotors(0, 0);

  // CRITICAL: Validate calibration results
  for (int i = 0; i < 6; i++) {
    if (sensorMax[i] <= sensorMin[i]) {
      // Invalid calibration - use safe defaults
      sensorMin[i] = 200;  // Typical dark reading
      sensorMax[i] = 800;  // Typical light reading
    }
  }

  isCalibrated = true;
  digitalWrite(13, LOW);
}

void loop() {
  // Handle serial commands
  if (Serial.available()) {
    handleSerialCommand();
  }

  // Continuous sensor monitoring if enabled
  if (continuousSensorMode && (millis() - lastSensorPrint > 500)) {
    if (predictionMode) {
      readAndAnalyzeSensors(); // Enhanced version with predictions
    } else {
      readAndPrintSensors(); // Standard sensor reading
    }
    lastSensorPrint = millis();
  }

  delay(10); // Small delay to prevent overwhelming serial
}

void readSensors() {
  static int lastSensorValues[6] = {0, 0, 0, 0, 0, 0};
  static unsigned long lastReadTime = 0;

  lineDetected = false;
  for (int i = 0; i < 6; i++) {
    int rawValue = analogRead(sensorPins[i]);

    // Apply calibration offset to compensate for sensor differences
    rawValue += sensorOffsets[i];

    // CRITICAL: Ensure valid analog reading
    rawValue = constrain(rawValue, 0, 1023);

    sensorValues[i] = (rawValue < sensorThreshold) ? 1 : 0;
    if (sensorValues[i] == 1) lineDetected = true;
  }

  // Noise filtering for TCRT5000 sensors - prevent rapid changes
  if (millis() - lastReadTime < 5) {
    for (int i = 0; i < 6; i++) {
      if (sensorValues[i] != lastSensorValues[i]) {
        sensorValues[i] = lastSensorValues[i];
      }
    }
  } else {
    // Only update stored values if sufficient time has passed
    for (int i = 0; i < 6; i++) {
      lastSensorValues[i] = sensorValues[i];
    }
  }
  lastReadTime = millis();
}

void calculatePosition() {
  int position = 0, activeSensors = 0;

  for (int i = 0; i < 6; i++) {
    if (sensorValues[i] == 1) {
      position += i * 1000;
      activeSensors++;
    }
  }

  if (activeSensors > 0) {
    position = position / activeSensors;
    lastValidPosition = position;
    consecutiveLostReadings = 0;
  } else {
    consecutiveLostReadings++;
    position = lastValidPosition;
  }

  error = position - 2500;

  // Enhanced error calculation for better PID control
  if (activeSensors == 0 && consecutiveLostReadings > 10) {
    error = error * 0.8; // Gradually reduce error influence when lost
  }

  // CRITICAL: Prevent extreme error values that could cause erratic behavior
  error = constrain(error, -2500, 2500);
}

void determineState() {
  if (justExitedIntersection && (millis() - intersectionExitTime < 1000)) {
    consecutiveIntersectionReadings = 0;
  }

  int activeSensors = 0, leftSensors = 0, rightSensors = 0, centerSensors = 0;
  int pattern = 0;

  for (int i = 0; i < 6; i++) {
    if (sensorValues[i] == 1) {
      activeSensors++;
      pattern |= (1 << i);
      if (i <= 1) leftSensors++;
      else if (i >= 4) rightSensors++;
      else centerSensors++;
    }
  }

  // Track width sampling for adaptive intersection detection
  if (currentState == FOLLOWING && lineDetected) {
    trackWidthSamples[sampleIndex] = activeSensors;
    sampleIndex = (sampleIndex + 1) % 5; // Reduced array size

    int avgWidth = 0;
    for (int i = 0; i < 5; i++) {
      avgWidth += trackWidthSamples[i];
    }
    avgWidth /= 5;

    intersectionThreshold = (avgWidth <= 2) ? 3 : 5;
  }

  bool isIntersection = false;

  // True T-Intersection detection: Must have 5+ sensors (almost all active)
  if (activeSensors >= 5) {
    isIntersection = true;
    consecutiveIntersectionReadings++;
    intersectionDecision = (centerSensors >= 2) ? 0 : -1;
  }
  // Y-Intersection patterns: Clear left, right, and center branches
  else if (activeSensors >= 4 && leftSensors >= 1 && rightSensors >= 1 && centerSensors >= 1) {
    isIntersection = true;
    consecutiveIntersectionReadings++;
    intersectionDecision = -1; // Always go left in Y-intersections
  }
  // CRITICAL: Reject false positives like [1][1][0][0][1][1] - wide line/curve
  else if (activeSensors == 4 && leftSensors == 2 && rightSensors == 2 && centerSensors == 0) {
    isIntersection = false;
    consecutiveIntersectionReadings = 0;
  }
  // Strong single-side branch detection (partial Y-intersections)
  else if ((leftSensors >= 2 && centerSensors >= 1) ||
           (rightSensors >= 2 && centerSensors >= 1)) {
    isIntersection = true;
    consecutiveIntersectionReadings++;
    intersectionDecision = (leftSensors >= rightSensors) ? -1 : 1;
  }
  else {
    consecutiveIntersectionReadings = 0;
  }

  // State determination with priority order (most critical first)
  if (!lineDetected && consecutiveLostReadings > 5) {
    currentState = LOST_LINE;
  }
  else if (isIntersection && consecutiveIntersectionReadings >= 3 && !justExitedIntersection) {
    if (activeSensors >= 5) {
      currentState = T_INTERSECTION;
    } else if (activeSensors >= 4 && leftSensors > 0 && rightSensors > 0) {
      currentState = Y_INTERSECTION;
    } else {
      currentState = INTERSECTION_DECISION;
    }

    if (intersectionStartTime == 0) {
      intersectionStartTime = millis();
      // Fallback decision logic if intersection detection didn't set it
      if (intersectionDecision == 0) {
        if (leftSensors > rightSensors) {
          intersectionDecision = -1;
        } else if (rightSensors > leftSensors) {
          intersectionDecision = 1;
        } else {
          intersectionDecision = 0; // Default: straight
        }
      }
    }
  }
  // Turn detection (only if not in intersection)
  else if (leftSensors > 0 && rightSensors == 0 && centerSensors == 0 && activeSensors <= 3) {
    currentState = (abs(error) > 2000 || activeSensors <= 1) ? SHARP_LEFT : MEDIUM_LEFT;
    recoveryDirection = -1;
    updateTurnTracking(-1);
  }
  else if (rightSensors > 0 && leftSensors == 0 && centerSensors == 0 && activeSensors <= 3) {
    currentState = (abs(error) > 2000 || activeSensors <= 1) ? SHARP_RIGHT : MEDIUM_RIGHT;
    recoveryDirection = 1;
    updateTurnTracking(1);
  }
  // Line following (lowest priority)
  else if (lineDetected) {
    if (currentState == T_INTERSECTION || currentState == Y_INTERSECTION || currentState == INTERSECTION_DECISION) {
      justExitedIntersection = true;
      intersectionExitTime = millis();
    }
    currentState = FOLLOWING;
    intersectionStartTime = 0;
    consecutiveIntersectionReadings = 0;
    continuousTurnCounter = 0;
    inLongCurve = false;
  }
}

void executeMovement() {
  switch (currentState) {
    case FOLLOWING:
      followLineWithPID();
      digitalWrite(13, HIGH);
      break;
    case SHARP_LEFT:
      executeSharpTurn(-1);
      break;
    case SHARP_RIGHT:
      executeSharpTurn(1);
      break;
    case MEDIUM_LEFT:
      executeMediumTurn(-1);
      break;
    case MEDIUM_RIGHT:
      executeMediumTurn(1);
      break;
    case T_INTERSECTION:
      executeTIntersection();
      break;
    case Y_INTERSECTION:
      executeYIntersection();
      break;
    case INTERSECTION_DECISION:
      executeIntersectionDecision();
      break;
    case LOST_LINE:
      executeLostLineRecovery();
      digitalWrite(13, LOW);
      break;
    case RECOVERY:
      executeRecovery();
      break;
    case TRACK_ENDED:
      executeTrackEnd();
      break;
    default:
      // Safety fallback - should never reach here
      currentState = FOLLOWING;
      break;
  }
}

void followLineWithPID() {
  byte adaptiveKp = Kp, adaptiveKd = Kd;

  if (abs(error) > 2000) {
    adaptiveKp = Kp + (Kp * 3) / 10; // 1.3x
    adaptiveKd = Kd - (Kd * 3) / 10; // 0.7x
  } else if (abs(error) < 500) {
    adaptiveKp = Kp - (Kp * 2) / 10; // 0.8x
    adaptiveKd = Kd + (Kd * 2) / 10; // 1.2x
  }

  integral += error;
  derivative = error - lastError;
  integral = constrain(integral, -3000, 3000);

  PID_value = (adaptiveKp * error) + (Ki * integral) + (adaptiveKd * derivative);
  lastError = error;

  if (error < 0) {
    leftMotorSpeed = baseSpeed - abs(PID_value) * 0.9;
    rightMotorSpeed = baseSpeed + abs(PID_value) * 1.1;
  } else {
    leftMotorSpeed = baseSpeed - abs(PID_value) * 1.1;
    rightMotorSpeed = baseSpeed + abs(PID_value) * 0.9;
  }

  leftMotorSpeed = constrain(leftMotorSpeed, minSpeed, maxSpeed);
  rightMotorSpeed = constrain(rightMotorSpeed, minSpeed, maxSpeed);

  // Adaptive speed based on error magnitude
  if (abs(error) > 1500 || abs(derivative) > 1000) {
    int adaptiveMax = maxSpeed - map(abs(error), 0, 2500, 0, 70);
    leftMotorSpeed = constrain(leftMotorSpeed, minSpeed, adaptiveMax);
    rightMotorSpeed = constrain(rightMotorSpeed, minSpeed, adaptiveMax);
  }

  setMotorSpeeds(leftMotorSpeed, rightMotorSpeed);
}

void executeSharpTurn(int direction) {
  continuousTurnCounter++;

  if (continuousTurnCounter > 50) {
    inLongCurve = true;
    if (direction < 0) {
      setMotorSpeeds(minSpeed - 20, baseSpeed - 30);
    } else {
      setMotorSpeeds(baseSpeed - 30, minSpeed - 20);
    }
  } else {
    if (direction < 0) {
      setMotorSpeeds(0, baseSpeed + 30);
    } else {
      setMotorSpeeds(baseSpeed + 30, 0);
    }
  }
}

void executeMediumTurn(int direction) {
  if (direction < 0) {
    setMotorSpeeds(minSpeed + 20, baseSpeed - 10);
  } else {
    setMotorSpeeds(baseSpeed - 10, minSpeed + 20);
  }
}

void updateTurnTracking(int direction) {
  if (millis() - lastTurnTime > 2000) {
    consecutiveSharpTurns = 0;
  }

  consecutiveSharpTurns++;
  lastTurnDirection = direction;
  lastTurnTime = millis();

  if (consecutiveSharpTurns >= 2) {
    recoveryDirection = lastTurnDirection;
  }
}

void executeTIntersection() {
  unsigned long elapsedTime = millis() - intersectionStartTime;

  if (elapsedTime < 300) {
    setMotorSpeeds(baseSpeed - 50, baseSpeed - 50);
  } else if (elapsedTime < 800) {
    if (intersectionDecision < 0) {
      setMotorSpeeds(0, baseSpeed);
    } else if (intersectionDecision > 0) {
      setMotorSpeeds(baseSpeed, 0);
    } else {
      setMotorSpeeds(baseSpeed, baseSpeed);
    }
  } else {
    if (lineDetected) {
      currentState = FOLLOWING;
      intersectionStartTime = 0;
    } else if (elapsedTime > 1500) {
      currentState = LOST_LINE;
      intersectionStartTime = 0;
    }
  }
}

void executeYIntersection() {
  unsigned long elapsedTime = millis() - intersectionStartTime;

  if (elapsedTime < 200) {
    setMotorSpeeds(baseSpeed - 30, baseSpeed - 30);
  } else if (elapsedTime < 700) {
    if (intersectionDecision < 0) {
      setMotorSpeeds(minSpeed, baseSpeed + 20);
    } else if (intersectionDecision > 0) {
      setMotorSpeeds(baseSpeed + 20, minSpeed);
    } else {
      setMotorSpeeds(baseSpeed, baseSpeed);
    }
  } else {
    if (lineDetected) {
      currentState = FOLLOWING;
      intersectionStartTime = 0;
    } else if (elapsedTime > 1200) {
      currentState = LOST_LINE;
      intersectionStartTime = 0;
    }
  }
}

void executeIntersectionDecision() {
  unsigned long elapsedTime = millis() - intersectionStartTime;

  if (elapsedTime < 250) {
    setMotorSpeeds(baseSpeed - 40, baseSpeed - 40);
  } else if (elapsedTime < 600) {
    if (intersectionDecision < 0) {
      setMotorSpeeds(0, baseSpeed - 20);
    } else if (intersectionDecision > 0) {
      setMotorSpeeds(baseSpeed - 20, 0);
    } else {
      setMotorSpeeds(baseSpeed - 20, baseSpeed - 20);
    }
  } else {
    if (lineDetected) {
      currentState = FOLLOWING;
      intersectionStartTime = 0;
    } else if (elapsedTime > 1000) {
      currentState = LOST_LINE;
      intersectionStartTime = 0;
    }
  }
}

void executeLostLineRecovery() {
  static unsigned long recoveryStartTime = 0;
  static int recoveryAttempts = 0;
  static int searchRadius = 0;

  if (recoveryStartTime == 0) {
    recoveryStartTime = millis();
    if (recoveryAttempts < 3) {
      searchRadius = recoveryAttempts * 200;
    } else {
      recoveryAttempts = 0;
      searchRadius = 0;
    }
    recoveryAttempts++;
  }

  unsigned long elapsedTime = millis() - recoveryStartTime;
  totalRecoveryTime += 20;

  if (totalRecoveryTime > 10000) {
    currentState = TRACK_ENDED;
    return;
  }

  if (elapsedTime < 200) {
    setMotorSpeeds(0, 0);
    // Quick check if line reappeared during pause
    if (lineDetected) {
      recoveryStartTime = 0;
      recoveryAttempts = 0;
      totalRecoveryTime = 0;
      currentState = FOLLOWING;
      return;
    }
  }
  else if (elapsedTime < (600 + searchRadius)) {
    int searchDirection = (consecutiveSharpTurns >= 2) ? lastTurnDirection : recoveryDirection;

    if (searchDirection < 0) {
      setMotorSpeeds(-minSpeed, minSpeed + 30);
    } else if (searchDirection > 0) {
      setMotorSpeeds(minSpeed + 30, -minSpeed);
    } else {
      // No preferred direction - try forward/backward
      if (elapsedTime < 350) {
        setMotorSpeeds(-minSpeed, -minSpeed);
      } else {
        setMotorSpeeds(minSpeed, minSpeed);
      }
    }
  }
  else if (elapsedTime < (1200 + searchRadius * 2)) {
    // Search in opposite direction
    if (recoveryDirection < 0) {
      setMotorSpeeds(minSpeed + 30, -minSpeed);
    } else {
      setMotorSpeeds(-minSpeed, minSpeed + 30);
    }
  }
  else if (elapsedTime < (1800 + searchRadius * 3)) {
    // Spiral search pattern
    int spiralSpeed = minSpeed + 20;
    int turnRatio = (elapsedTime - 1200 - searchRadius * 2) / 100;

    if (turnRatio % 2 == 0) {
      setMotorSpeeds(spiralSpeed - turnRatio, spiralSpeed);
    } else {
      setMotorSpeeds(spiralSpeed, spiralSpeed - turnRatio);
    }
  }
  else {
    // Final attempt - move forward
    setMotorSpeeds(minSpeed, minSpeed);
    if (elapsedTime > (2400 + searchRadius * 3)) {
      recoveryStartTime = 0;
      recoveryDirection = (recoveryDirection == 0) ? 1 : -recoveryDirection;
    }
  }

  // CRITICAL: Always check for line detection at end of each phase
  if (lineDetected) {
    recoveryStartTime = 0;
    recoveryAttempts = 0;
    totalRecoveryTime = 0;
    currentState = FOLLOWING;
  }
}

void executeRecovery() {
  setMotorSpeeds(minSpeed, minSpeed);
  if (lineDetected) {
    currentState = FOLLOWING;
  }
}

void executeTrackEnd() {
  // Use emergency stop for immediate and secure stopping
  static bool stopExecuted = false;
  if (!stopExecuted) {
    emergencyStop();
    stopExecuted = true;
  }

  static unsigned long lastBlinkTime = 0;
  if (millis() - lastBlinkTime > 500) {
    digitalWrite(13, !digitalRead(13));
    lastBlinkTime = millis();
  }
}

void setMotorSpeeds(int leftSpeed, int rightSpeed) {
  // CRITICAL: Constrain motor speeds to safe PWM range
  leftSpeed = constrain(leftSpeed, -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  // TB6612FNG Left Motor Control
  if (leftSpeed > 0) {
    // Forward direction
    digitalWrite(leftMotorDir1, HIGH);
    digitalWrite(leftMotorDir2, LOW);
    analogWrite(leftMotorPWM, leftSpeed);
  } else if (leftSpeed < 0) {
    // Reverse direction
    digitalWrite(leftMotorDir1, LOW);
    digitalWrite(leftMotorDir2, HIGH);
    analogWrite(leftMotorPWM, abs(leftSpeed));
  } else {
    // Stop (brake)
    digitalWrite(leftMotorDir1, HIGH);
    digitalWrite(leftMotorDir2, HIGH);
    analogWrite(leftMotorPWM, 255); // Full brake
  }

  // TB6612FNG Right Motor Control
  if (rightSpeed > 0) {
    // Forward direction
    digitalWrite(rightMotorDir1, HIGH);
    digitalWrite(rightMotorDir2, LOW);
    analogWrite(rightMotorPWM, rightSpeed);
  } else if (rightSpeed < 0) {
    // Reverse direction
    digitalWrite(rightMotorDir1, LOW);
    digitalWrite(rightMotorDir2, HIGH);
    analogWrite(rightMotorPWM, abs(rightSpeed));
  } else {
    // Stop (brake)
    digitalWrite(rightMotorDir1, HIGH);
    digitalWrite(rightMotorDir2, HIGH);
    analogWrite(rightMotorPWM, 255); // Full brake
  }
}

void moveMotors(int leftSpeed, int rightSpeed) {
  setMotorSpeeds(leftSpeed, rightSpeed);
}

// Emergency stop function for TB6612FNG
void emergencyStop() {
  // Put motor driver in standby mode for immediate stop
  digitalWrite(motorStandby, LOW);
  delay(10);
  if (motorsEnabled) {
    digitalWrite(motorStandby, HIGH);
  }

  // Apply brake to both motors
  setMotorSpeeds(0, 0);
}

// ===== TEST MODE FUNCTIONS =====

void printHelp() {
  Serial.println(F("Available Commands:"));
  Serial.println(F("enable   - Enable motors"));
  Serial.println(F("disable  - Disable motors"));
  Serial.println(F("stop     - Emergency stop"));
  Serial.println(F("sensors  - Read sensors"));
  Serial.println(F("monitor  - Toggle monitoring"));
  Serial.println(F("calibrate- Calibrate sensors"));
  Serial.println(F("analyze  - Analyze sensors"));
  Serial.println(F("predict  - Toggle prediction"));
  Serial.println(F("speed [n]- Set speed"));
  Serial.println(F("threshold [n] - Set threshold"));
  Serial.println(F("Motor Commands:"));
  Serial.println(F("forward/backward/left/right"));
  Serial.println(F("leftmotor/rightmotor [speed]"));
  Serial.println(F("test     - Motor test"));
  Serial.println(F("help     - Show this menu"));
}

void handleSerialCommand() {
  String command = Serial.readStringUntil('\n');
  command.trim();
  command.toLowerCase();

  Serial.println("> " + command);

  if (command == "help") {
    printHelp();
  }
  else if (command == "enable") {
    enableMotors();
  }
  else if (command == "disable") {
    disableMotors();
  }
  else if (command == "stop") {
    emergencyStop();
    Serial.println(F("EMERGENCY STOP!"));
  }
  else if (command == "sensors") {
    readAndPrintSensors();
  }
  else if (command == "monitor") {
    continuousSensorMode = !continuousSensorMode;
    Serial.print(F("Monitor: "));
    Serial.println(continuousSensorMode ? F("ON") : F("OFF"));
  }
  else if (command == "calibrate") {
    manualCalibration();
  }
  else if (command == "analyze") {
    analyzeSensorDecision();
  }
  else if (command == "predict") {
    predictionMode = !predictionMode;
    Serial.print(F("Prediction: "));
    Serial.println(predictionMode ? F("ON") : F("OFF"));
  }
  else if (command.startsWith("speed ")) {
    setTestSpeed(command);
  }
  else if (command.startsWith("threshold ")) {
    setThreshold(command);
  }
  else if (command == "forward") {
    testMotorCommand(testSpeed, testSpeed);
  }
  else if (command == "backward") {
    testMotorCommand(-testSpeed, -testSpeed);
  }
  else if (command == "left") {
    testMotorCommand(-testSpeed, testSpeed);
  }
  else if (command == "right") {
    testMotorCommand(testSpeed, -testSpeed);
  }
  else if (command.startsWith("leftmotor ")) {
    setIndividualMotor(command, true);
  }
  else if (command.startsWith("rightmotor ")) {
    setIndividualMotor(command, false);
  }
  else if (command == "test") {
    motorDirectionTest();
  }
  else {
    Serial.println(F("Unknown cmd. Type 'help'."));
  }
}

void enableMotors() {
  Serial.println(F("WARNING: Enabling motors!"));
  digitalWrite(motorStandby, HIGH);
  motorsEnabled = true;
  digitalWrite(13, HIGH);
  Serial.print(F("Motors ENABLED. Speed: "));
  Serial.println(testSpeed);
}

void disableMotors() {
  digitalWrite(motorStandby, LOW);
  motorsEnabled = false;
  digitalWrite(13, LOW);
  Serial.println(F("Motors DISABLED"));
}

void testMotorCommand(int leftSpeed, int rightSpeed) {
  if (!motorsEnabled) {
    Serial.println(F("Motors disabled! Enable first."));
    return;
  }

  setMotorSpeeds(leftSpeed, rightSpeed);
  Serial.print(F("Motors: L="));
  Serial.print(leftSpeed);
  Serial.print(F(", R="));
  Serial.println(rightSpeed);

  delay(2000);
  setMotorSpeeds(0, 0);
  Serial.println(F("Motors stopped"));
}

void setTestSpeed(String command) {
  int spaceIndex = command.indexOf(' ');
  if (spaceIndex > 0) {
    int newSpeed = command.substring(spaceIndex + 1).toInt();
    if (newSpeed >= 0 && newSpeed <= 150) {
      testSpeed = newSpeed;
      Serial.print(F("Speed set: "));
      Serial.println(testSpeed);
    } else {
      Serial.println(F("Speed 0-150 only"));
    }
  } else {
    Serial.println(F("Usage: speed [0-150]"));
  }
}

void setThreshold(String command) {
  int spaceIndex = command.indexOf(' ');
  if (spaceIndex > 0) {
    int newThreshold = command.substring(spaceIndex + 1).toInt();
    if (newThreshold >= 100 && newThreshold <= 900) {
      sensorThreshold = newThreshold;
      Serial.print(F("Threshold set: "));
      Serial.println(sensorThreshold);
    } else {
      Serial.println(F("Threshold 100-900 only"));
    }
  } else {
    Serial.println(F("Usage: threshold [100-900]"));
  }
}

void setIndividualMotor(String command, bool isLeft) {
  if (!motorsEnabled) {
    Serial.println(F("Motors disabled!"));
    return;
  }

  int spaceIndex = command.indexOf(' ');
  if (spaceIndex > 0) {
    int speed = command.substring(spaceIndex + 1).toInt();
    speed = constrain(speed, -150, 150);

    if (isLeft) {
      setMotorSpeeds(speed, 0);
    } else {
      setMotorSpeeds(0, speed);
    }

    delay(2000);
    setMotorSpeeds(0, 0);
    Serial.println(F("Motor stopped"));
  }
}

void motorDirectionTest() {
  if (!motorsEnabled) {
    Serial.println(F("Motors disabled!"));
    return;
  }

  Serial.println(F("Motor Test..."));

  Serial.println(F("Left forward"));
  setMotorSpeeds(testSpeed, 0);
  delay(1000);

  Serial.println(F("Right forward"));
  setMotorSpeeds(0, testSpeed);
  delay(1000);

  Serial.println(F("Both forward"));
  setMotorSpeeds(testSpeed, testSpeed);
  delay(1000);

  setMotorSpeeds(0, 0);
  Serial.println(F("Test complete"));
}

void readAndPrintSensors() {
  Serial.print(F("Sensors: "));
  for (int i = 0; i < 6; i++) {
    int rawValue = analogRead(sensorPins[i]);
    // Apply offset for consistent readings
    rawValue += sensorOffsets[i];
    rawValue = constrain(rawValue, 0, 1023);
    Serial.print(rawValue);
    if (i < 5) Serial.print(F(" "));
  }

  // Show calibrated values if available
  if (isCalibrated) {
    Serial.print(F(" | Cal: "));
    for (int i = 0; i < 6; i++) {
      int rawValue = analogRead(sensorPins[i]);
      rawValue += sensorOffsets[i];
      rawValue = constrain(rawValue, 0, 1023);
      // Use the SAME threshold logic as readSensors() for consistency
      int calibrated = (rawValue < sensorThreshold) ? 1 : 0;
      Serial.print(calibrated);
    }
  }

  // Show current threshold
  Serial.print(F(" | T:"));
  Serial.print(sensorThreshold);
  Serial.println();
}

void manualCalibration() {
  Serial.println(F("Calibration starting..."));
  Serial.println(F("Move over black/white for 8 seconds"));

  delay(2000);

  // Reset calibration values
  for (int i = 0; i < 6; i++) {
    sensorMin[i] = 1023;
    sensorMax[i] = 0;
  }

  unsigned long startTime = millis();
  while (millis() - startTime < 8000) {
    for (int i = 0; i < 6; i++) {
      int value = analogRead(sensorPins[i]);
      // Apply offset during manual calibration
      value += sensorOffsets[i];
      value = constrain(value, 0, 1023);
      if (value < sensorMin[i]) sensorMin[i] = value;
      if (value > sensorMax[i]) sensorMax[i] = value;
    }
    delay(50);
  }

  // Validate calibration
  for (int i = 0; i < 6; i++) {
    if (sensorMax[i] <= sensorMin[i]) {
      sensorMin[i] = 200;
      sensorMax[i] = 800;
    }
  }

  isCalibrated = true;
  Serial.println(F("Calibration complete!"));
}

// ===== PREDICTION AND ANALYSIS FUNCTIONS =====

// Simplified analysis function to save memory
void analyzeSensorDecision() {
  Serial.println(F("=== SENSOR ANALYSIS ==="));

  readSensors();
  calculatePosition();

  // Show digital sensor values
  Serial.print(F("Sensors: "));
  for (int i = 0; i < 6; i++) {
    Serial.print(sensorValues[i]);
  }
  Serial.println();

  Serial.print(F("Position: "));
  Serial.println(lastValidPosition);
  Serial.print(F("Error: "));
  Serial.println(error);
  Serial.print(F("Line: "));
  Serial.println(lineDetected ? F("YES") : F("NO"));

  // Simple state analysis
  int activeSensors = 0, leftSensors = 0, rightSensors = 0;
  for (int i = 0; i < 6; i++) {
    if (sensorValues[i] == 1) {
      activeSensors++;
      if (i <= 1) leftSensors++;
      else if (i >= 4) rightSensors++;
    }
  }

  Serial.print(F("Active: "));
  Serial.print(activeSensors);
  Serial.print(F(" L:"));
  Serial.print(leftSensors);
  Serial.print(F(" R:"));
  Serial.println(rightSensors);

  if (activeSensors >= 5) {
    Serial.println(F("T-Intersection"));
  } else if (leftSensors > 0 && rightSensors == 0) {
    Serial.println(F("Left turn"));
  } else if (rightSensors > 0 && leftSensors == 0) {
    Serial.println(F("Right turn"));
  } else if (lineDetected) {
    Serial.println(F("Following"));
  } else {
    Serial.println(F("Lost line"));
  }

  Serial.println(F("======================="));
}

void readAndAnalyzeSensors() {
  readSensors();
  calculatePosition();

  Serial.print(F("S:"));
  for (int i = 0; i < 6; i++) {
    Serial.print(sensorValues[i]);
  }
  Serial.print(F(" P:"));
  Serial.print(lastValidPosition);
  Serial.print(F(" E:"));
  Serial.print(error);
  Serial.print(F(" L:"));
  Serial.println(lineDetected ? F("Y") : F("N"));
}

// Simplified prediction functions
byte analyzePredictedState(int activeSensors, int leftSensors, int rightSensors, int centerSensors) {
  if (!lineDetected && consecutiveLostReadings > 5) return LOST_LINE;
  if (activeSensors >= 5) return T_INTERSECTION;
  if (activeSensors >= 4 && leftSensors >= 1 && rightSensors >= 1 && centerSensors >= 1) return Y_INTERSECTION;
  if (leftSensors > 0 && rightSensors == 0 && activeSensors <= 3) return (abs(error) > 2000 || activeSensors <= 1) ? SHARP_LEFT : MEDIUM_LEFT;
  if (rightSensors > 0 && leftSensors == 0 && activeSensors <= 3) return (abs(error) > 2000 || activeSensors <= 1) ? SHARP_RIGHT : MEDIUM_RIGHT;
  if (lineDetected) return FOLLOWING;
  return LOST_LINE;
}

String getStateName(byte state) {
  switch (state) {
    case FOLLOWING: return F("FOLLOWING");
    case SHARP_LEFT: return F("SHARP_LEFT");
    case SHARP_RIGHT: return F("SHARP_RIGHT");
    case MEDIUM_LEFT: return F("MEDIUM_LEFT");
    case MEDIUM_RIGHT: return F("MEDIUM_RIGHT");
    case LOST_LINE: return F("LOST_LINE");
    case T_INTERSECTION: return F("T_INTERSECTION");
    case Y_INTERSECTION: return F("Y_INTERSECTION");
    default: return F("UNKNOWN");
  }
}
