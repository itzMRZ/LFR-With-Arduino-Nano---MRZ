// TCRT5000 LFR - Complete Version for Arduino Nano with TB6612FNG Motor Driver
int sensorPins[] = {A0, A1, A2, A3, A4, A5};
int sensorValues[6];
int sensorMin[6] = {1023, 1023, 1023, 1023, 1023, 1023};
int sensorMax[6] = {0, 0, 0, 0, 0, 0};
bool isCalibrated = false;

// Sensor enable/disable & simulation feature.
// SensorStatus[i] = 1 -> enabled (normal read)
// SensorStatus[i] = 0 -> disabled; its value will be simulated (copied) from its pair mate.
// Pairs: (0,1), (2,3), (4,5) corresponding to physical sensor pairs (1&2, 3&4, 5&6).
// Example: {1,1,1,0,1,1} disables sensor index 3 (4th sensor) and copies value from index 2.
// NOTE: If BOTH sensors in a pair are disabled (rare / not recommended), both will read 0.
int SensorStatus[6] = {1, 1, 1, 0, 1, 1};

// Sensor positional offset control (in the same scaled units as position: base spacing = 1000 per index)
// Adjust to virtually shift a sensor's perceived lateral position for alignment/fine tuning.
// Typical safe range: -500 .. +500.
int sensorOffsets[6] = {0, 0, 0, 0, 0, 0};

// Forward declarations for offset utilities
void setSensorOffset(uint8_t index, int offset);
int getSensorOffset(uint8_t index);

// TB6612FNG Motor Driver Pins
const int leftMotorPWM = 10;   // PWMA - D10 (Speed)
const int leftMotorDir1 = 3;   // AIN1 - D3  (Direction)
const int leftMotorDir2 = 2;   // AIN2 - D2  (Direction)
const int rightMotorPWM = 9;   // PWMB - D9 (Speed)
const int rightMotorDir1 = 5;  // BIN1 - D5 (Direction)
const int rightMotorDir2 = 6;  // BIN2 - D6 (Direction)
const int motorStandby = 4;    // STBY - D4 (Enable/Disable)

float Kp = 30.0, Ki = 0.0, Kd = 15.0;
float error = 0, lastError = 0, integral = 0, derivative = 0, PID_value = 0;

int baseSpeed = 200, maxSpeed = 255, minSpeed = 100;
int leftMotorSpeed = 0, rightMotorSpeed = 0;

// Motor calibration factors (adjust these manually to compensate for motor differences)
// 1.0 = normal strength, >1.0 = boost weaker motor, <1.0 = reduce stronger motor
float leftMotorCalibration = 0.95;   // Adjust if left motor is weaker (try 1.05, 1.10, 1.15, etc.)
float rightMotorCalibration = 1.0;  // Adjust if right motor is weaker (try 1.05, 1.10, 1.15, etc.)

enum RobotState {
  FOLLOWING, SHARP_LEFT, SHARP_RIGHT, MEDIUM_LEFT, MEDIUM_RIGHT,
  GAP_DETECTION, LOST_LINE, RECOVERY, T_INTERSECTION, Y_INTERSECTION,
  INTERSECTION_DECISION, TRACK_ENDED
};

RobotState currentState = FOLLOWING;
int lastValidPosition = 2500, lastPosition = 2500;
bool lineDetected = false;
int consecutiveLostReadings = 0, recoveryDirection = 0;

unsigned long intersectionStartTime = 0;
int intersectionDecision = 0;
int consecutiveIntersectionReadings = 0;
bool justExitedIntersection = false;
unsigned long intersectionExitTime = 0;
int continuousTurnCounter = 0;
bool inLongCurve = false;
int consecutiveSharpTurns = 0;
int lastTurnDirection = 0;
unsigned long lastTurnTime = 0;
unsigned long totalRecoveryTime = 0;
int trackWidthSamples[10] = {0};
int sampleIndex = 0;
int intersectionThreshold = 4;

// Gap detection variables
unsigned long gapDetectionStartTime = 0;
unsigned int gapDetectionDistance = 0; // Use unsigned int to prevent negative values
const int MAX_GAP_DISTANCE = 80; // Maximum distance to travel during gap detection (8cm in mm)

void setup() {
  // Initialize hardware pins
  for (int i = 0; i < 6; i++) pinMode(sensorPins[i], INPUT);

  // TB6612FNG Motor Driver Pin Setup
  pinMode(leftMotorPWM, OUTPUT);
  pinMode(leftMotorDir1, OUTPUT);
  pinMode(leftMotorDir2, OUTPUT);
  pinMode(rightMotorPWM, OUTPUT);
  pinMode(rightMotorDir1, OUTPUT);
  pinMode(rightMotorDir2, OUTPUT);
  pinMode(motorStandby, OUTPUT);

  // Enable motor driver
  digitalWrite(motorStandby, HIGH);

  pinMode(13, OUTPUT);

  // Quick startup indication - 3 fast blinks
  for (int i = 0; i < 3; i++) {
    digitalWrite(13, HIGH);
    delay(200);
    digitalWrite(13, LOW);
    delay(200);
  }

  // Auto-calibrate and start immediately
  calibrateSensors();

  // Ready indication - LED stays on and robot starts immediately
  digitalWrite(13, HIGH);
  delay(1000); // 1 second to place robot properly, then it starts automatically
}

void calibrateSensors() {
  digitalWrite(13, HIGH);

  // Blink LED to indicate calibration start
  for (int i = 0; i < 3; i++) {
    digitalWrite(13, LOW);
    delay(100);
    digitalWrite(13, HIGH);
    delay(100);
  }

  // Smart calibration: Assume robot is positioned correctly on track
  // Center sensors (2,3) should see BLACK line
  // Outer sensors (0,5) should see WHITE background
  // Take multiple readings for stability

  delay(500); // Allow sensors to stabilize

  // Initialize calibration arrays
  for (int i = 0; i < 6; i++) {
    sensorMin[i] = 1023;
    sensorMax[i] = 0;
  }

  // Take 100 samples to establish baseline
  for (int sample = 0; sample < 100; sample++) {
    for (int i = 0; i < 6; i++) {
      int value = analogRead(sensorPins[i]);

      if (i == 2 || i == 3) {
        // Center sensors should see BLACK (lower values)
        sensorMin[i] = min(sensorMin[i], value);
        // Set max slightly higher for noise tolerance
        sensorMax[i] = max(sensorMax[i], value + 100);
      } else if (i == 0 || i == 5) {
        // Outer sensors should see WHITE (higher values)
        sensorMax[i] = max(sensorMax[i], value);
        // Set min slightly lower for noise tolerance
        sensorMin[i] = min(sensorMin[i], value - 100);
      } else {
        // Middle sensors (1,4) - use adaptive range
        sensorMin[i] = min(sensorMin[i], value - 50);
        sensorMax[i] = max(sensorMax[i], value + 50);
      }
    }
    delay(20); // Small delay between readings
  }

  // Validate and fix calibration results
  for (int i = 0; i < 6; i++) {
    // Ensure valid range
    sensorMin[i] = constrain(sensorMin[i], 0, 1023);
    sensorMax[i] = constrain(sensorMax[i], 0, 1023);

    // If calibration failed, use intelligent defaults based on sensor position
    if (sensorMax[i] <= sensorMin[i]) {
      if (i == 2 || i == 3) {
        // Center sensors - expect to see line (black)
        sensorMin[i] = 200;  // Dark reading
        sensorMax[i] = 600;  // Light reading
      } else {
        // Other sensors - expect to see background (white)
        sensorMin[i] = 300;  // Dark reading
        sensorMax[i] = 800;  // Light reading
      }
    }
  }

  isCalibrated = true;

  // Calibration success indication - 5 fast blinks
  for (int i = 0; i < 5; i++) {
    digitalWrite(13, HIGH);
    delay(100);
    digitalWrite(13, LOW);
    delay(100);
  }
}

void loop() {
  static unsigned long lastUpdateTime = 0;
  unsigned long currentTime = millis();

  // Safety: Detect millis() overflow (happens every ~49 days)
  if (currentTime < lastUpdateTime) {
    // millis() has overflowed, reset timing-dependent variables
    resetTimingVariables();
  }

  if (currentTime - lastUpdateTime >= 20) {
    lastUpdateTime = currentTime;

    readSensors();
    calculatePosition();
    determineState();
    executeMovement();
  }
}

void readSensors() {
  static int lastSensorValues[6] = {0, 0, 0, 0, 0, 0};
  static unsigned long lastReadTime = 0;

  lineDetected = false;
  for (int i = 0; i < 6; i++) {
    int rawValue = analogRead(sensorPins[i]);

    // CRITICAL: Ensure valid analog reading
    rawValue = constrain(rawValue, 0, 1023);

    int threshold = isCalibrated ?
                   (sensorMin[i] + (sensorMax[i] - sensorMin[i]) * 0.35) : 500;

    // Validate threshold is reasonable
    if (threshold <= 0 || threshold >= 1023) {
      threshold = 500; // Fallback threshold
    }

    sensorValues[i] = (rawValue < threshold) ? 1 : 0;
    if (sensorValues[i] == 1) lineDetected = true;
  }

  // Apply sensor disable & simulation (pairs: 0-1, 2-3, 4-5)
  for (int p = 0; p < 3; p++) {
    int a = p * 2;
    int b = a + 1;
    bool aEnabled = SensorStatus[a] == 1;
    bool bEnabled = SensorStatus[b] == 1;

    if (!aEnabled && bEnabled) {
      // Simulate a from b
      sensorValues[a] = sensorValues[b];
    } else if (!bEnabled && aEnabled) {
      // Simulate b from a
      sensorValues[b] = sensorValues[a];
    } else if (!aEnabled && !bEnabled) {
      // Both disabled: force both to 0 (treated as no line for safety)
      sensorValues[a] = 0;
      sensorValues[b] = 0;
    }
  }

  // Recompute lineDetected after simulation adjustments
  lineDetected = false;
  for (int i = 0; i < 6; i++) {
    if (sensorValues[i] == 1) { lineDetected = true; break; }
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
  // Apply base index spacing plus per-sensor offset
  position += i * 1000 + sensorOffsets[i];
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

  // Track width sampling for adaptive intersection detection with bounds checking
  if (currentState == FOLLOWING && lineDetected) {
    trackWidthSamples[sampleIndex] = activeSensors;
    sampleIndex = (sampleIndex + 1) % 10;

    int avgWidth = 0;
    for (int i = 0; i < 10; i++) {
      avgWidth += trackWidthSamples[i];
    }
    avgWidth /= 10;

    intersectionThreshold = (avgWidth <= 2) ? 3 : 5;
  }

  bool isIntersection = false;

  // Enhanced intersection detection with false positive rejection
  // True T-Intersection detection: Must have 5+ sensors (almost all active)
  if (activeSensors >= 5 && activeSensors <= 6) { // Added upper bound check
    isIntersection = true;
    consecutiveIntersectionReadings++;
    intersectionDecision = (centerSensors >= 2) ? 0 : -1;
  }
  // Y-Intersection patterns: Clear left, right, and center branches
  else if (activeSensors >= 4 && activeSensors <= 6 && leftSensors >= 1 && rightSensors >= 1 && centerSensors >= 1) {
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
  if (!lineDetected && consecutiveLostReadings > 15) {
    // Increased threshold to allow for gap detection first
    if (currentState != GAP_DETECTION) {
      currentState = GAP_DETECTION;
      gapDetectionStartTime = millis();
      gapDetectionDistance = 0;
    } else {
      // Already in gap detection, check if we should transition to full recovery
      unsigned long gapElapsedTime = millis() - gapDetectionStartTime;
      // Prevent overflow by checking reasonable time bounds
      if (gapElapsedTime > 600 && gapElapsedTime < 60000 || gapDetectionDistance > MAX_GAP_DISTANCE) {
        currentState = LOST_LINE;
      }
    }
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
    // Reset gap detection if line is found
    if (currentState == GAP_DETECTION) {
      gapDetectionStartTime = 0;
      gapDetectionDistance = 0;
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
    case GAP_DETECTION:
      executeGapDetection();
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
  float adaptiveKp = Kp, adaptiveKi = Ki, adaptiveKd = Kd;

  if (abs(error) > 2000) {
    adaptiveKp = Kp * 1.3;
    adaptiveKi = 0;
    adaptiveKd = Kd * 0.7;
  } else if (abs(error) < 500) {
    adaptiveKp = Kp * 0.8;
    adaptiveKi = Ki * 1.2;
    adaptiveKd = Kd * 1.2;
  }

  integral += error;
  derivative = error - lastError;
  integral = constrain(integral, -3000, 3000);

  PID_value = (adaptiveKp * error) + (adaptiveKi * integral) + (adaptiveKd * derivative);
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

void executeGapDetection() {
  // Safety mechanism to handle 6-8cm gaps in the line
  // Move forward slowly while checking for line reappearance

  unsigned long elapsedTime = millis() - gapDetectionStartTime;
  static unsigned long lastDistanceUpdate = 0;

  // Update distance traveled (approximate)
  if (millis() - lastDistanceUpdate >= 50) {
    // Assuming ~100mm/sec at baseSpeed, update every 50ms
    gapDetectionDistance += (baseSpeed * 50) / 1000; // Rough distance calculation
    lastDistanceUpdate = millis();
  }

  // Phase 1: Brief pause to avoid false gap detection (0-100ms)
  if (elapsedTime < 100) {
    setMotorSpeeds(0, 0);
    digitalWrite(13, LOW); // LED off during pause
  }
  // Phase 2: Move forward slowly to cross potential gap (100-600ms)
  else if (elapsedTime < 600 && gapDetectionDistance < MAX_GAP_DISTANCE) {
    // Move forward at reduced speed to maintain stability
    int gapSpeed = baseSpeed - 50;
    setMotorSpeeds(gapSpeed, gapSpeed);

    // Blink LED to indicate gap detection mode
    if ((millis() / 200) % 2) {
      digitalWrite(13, HIGH);
    } else {
      digitalWrite(13, LOW);
    }
  }
  // Phase 3: Timeout or distance exceeded - transition to full recovery
  else {
    currentState = LOST_LINE;
    gapDetectionStartTime = 0;
    gapDetectionDistance = 0;
  }

  // CRITICAL: Always check for line reappearance
  if (lineDetected) {
    currentState = FOLLOWING;
    gapDetectionStartTime = 0;
    gapDetectionDistance = 0;
    digitalWrite(13, HIGH); // LED on when line found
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
    // Reset gap detection variables as well
    gapDetectionStartTime = 0;
    gapDetectionDistance = 0;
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
  // Apply motor calibration factors FIRST
  leftSpeed = (int)(leftSpeed * leftMotorCalibration);
  rightSpeed = (int)(rightSpeed * rightMotorCalibration);

  // CRITICAL: Constrain motor speeds to safe PWM range AFTER calibration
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
  digitalWrite(motorStandby, HIGH);

  // Apply brake to both motors
  setMotorSpeeds(0, 0);
}

// Safety functions
void resetTimingVariables() {
  // Reset all timing-dependent variables when millis() overflows
  gapDetectionStartTime = 0;
  intersectionStartTime = 0;
  intersectionExitTime = 0;
  lastTurnTime = 0;
  totalRecoveryTime = 0;
  // Note: This is a rare event (every 49+ days) but critical for long-term stability
}

void performSystemHealthCheck() {
  // Simple reset to safe state without motor interference
  if (currentState != TRACK_ENDED) {
    currentState = FOLLOWING;
  }
}

// ================= Sensor Offset Utilities =================
void setSensorOffset(uint8_t index, int offset) {
  if (index >= 6) return;
  // Constrain offset to reasonable bounds to avoid destabilizing PID
  sensorOffsets[index] = constrain(offset, -700, 700);
}

int getSensorOffset(uint8_t index) {
  if (index >= 6) return 0;
  return sensorOffsets[index];
}
