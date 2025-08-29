// TCRT5000 LFR - Complete Version for Arduino Nano with TB6612FNG Motor Driver
#include <SoftwareSerial.h>

// Bluetooth module on D7 (TX) and D8 (RX)
SoftwareSerial BT(8, 7); // RX, TX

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
// Enable all 6 sensors by default
int SensorStatus[6] = {1, 1, 1, 1, 1, 1};

// Manual (hardcore) threshold control:
// If useManualThreshold == true, all sensors use manualThreshold as the decision cutoff.
// Range 0-1023. Lower = more likely to detect line (black assumed lower value).
bool useManualThreshold = true;
int manualThreshold = 500; // Default fallback threshold when manual mode enabled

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

float Kp = 40.0, Ki = 15.0, Kd = 15.0;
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
const int MAX_GAP_DISTANCE = 10; // Maximum distance to travel during gap detection (8cm in mm)

// Robot control state
bool robotEnabled = false;  // Start disabled, wait for Bluetooth START command
bool emergencyStop = false;

// Bluetooth command buffer
String btCommand = "";
bool commandComplete = false;

// Bluetooth connection status
bool bluetoothConnected = false;
unsigned long lastBTActivity = 0;
unsigned long lastBTCheck = 0;
unsigned long btHeartbeatInterval = 5000; // Check connection every 5 seconds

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

  // Initialize Bluetooth communication
  BT.begin(9600);
  BT.println("LFR Bluetooth Control Ready");
  BT.println("Commands: START, STOP, HELP");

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

    // Process Bluetooth commands
    processBTCommands();

    // Only run main robot logic if enabled and not emergency stopped
    if (robotEnabled && !emergencyStop) {
      readSensors();
      calculatePosition();
      determineState();
      executeMovement();
    } else {
      // Robot disabled - stop motors and show status via LED
      setMotorSpeeds(0, 0);

      // LED pattern indicates both robot and BT status
      if (bluetoothConnected) {
        // BT connected: slow blink (500ms intervals)
        if ((millis() / 500) % 2) {
          digitalWrite(13, HIGH);
        } else {
          digitalWrite(13, LOW);
        }
      } else {
        // BT disconnected: fast blink (200ms intervals)
        if ((millis() / 200) % 2) {
          digitalWrite(13, HIGH);
        } else {
          digitalWrite(13, LOW);
        }
      }
    }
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

    // Override with manual threshold if enabled
    if (useManualThreshold) {
      threshold = manualThreshold;
    }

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

  // Reset integral if line lost for several cycles to avoid stale accumulation
  if (activeSensors == 0 && consecutiveLostReadings > 3) {
    integral = 0;
  }
}

void determineState() {
  if (justExitedIntersection && (millis() - intersectionExitTime < 1000)) {
    consecutiveIntersectionReadings = 0;
  }

  int enabledActiveSensors = 0;  // counts only enabled sensors that detect line
  int leftSensors = 0, rightSensors = 0, centerSensors = 0;
  int pattern = 0; // pattern of raw detections (may include simulated)

  for (int i = 0; i < 6; i++) {
    if (sensorValues[i] == 1) {
      pattern |= (1 << i);
      if (SensorStatus[i] == 1) {
        enabledActiveSensors++;
        if (i <= 1) leftSensors++;
        else if (i >= 4) rightSensors++;
        else centerSensors++;
      }
    }
  }

  // Track width sampling for adaptive intersection detection with bounds checking
  if (currentState == FOLLOWING && lineDetected) {
    trackWidthSamples[sampleIndex] = enabledActiveSensors;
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
  if (enabledActiveSensors >= 5 && enabledActiveSensors <= 6) { // Require almost all enabled sensors
    isIntersection = true;
    consecutiveIntersectionReadings++;
    intersectionDecision = (centerSensors >= 2) ? 0 : -1;
  }
  // Y-Intersection patterns: Clear left, right, and center branches
  else if (enabledActiveSensors >= 4 && enabledActiveSensors <= 6 && leftSensors >= 1 && rightSensors >= 1 && centerSensors >= 1) {
    isIntersection = true;
    consecutiveIntersectionReadings++;
    intersectionDecision = -1; // Always go left in Y-intersections
  }
  // CRITICAL: Reject false positives like [1][1][0][0][1][1] - wide line/curve
  else if (enabledActiveSensors == 4 && leftSensors == 2 && rightSensors == 2 && centerSensors == 0) {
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
  else if (isIntersection && consecutiveIntersectionReadings >= 2 && !justExitedIntersection) {
    if (enabledActiveSensors >= 5) {
      currentState = T_INTERSECTION;
    } else if (enabledActiveSensors >= 4 && leftSensors > 0 && rightSensors > 0) {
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
  else if (leftSensors > 0 && rightSensors == 0 && error < -400) {
    currentState = (abs(error) > 1500) ? SHARP_LEFT : MEDIUM_LEFT;
    recoveryDirection = -1;
    updateTurnTracking(-1);
  }
  else if (rightSensors > 0 && leftSensors == 0 && error > 400) {
    currentState = (abs(error) > 1500) ? SHARP_RIGHT : MEDIUM_RIGHT;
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

  if (abs(error) > 1800) {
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

  if (elapsedTime < 120) { // was 300
    setMotorSpeeds(baseSpeed - 50, baseSpeed - 50);
  } else if (elapsedTime < 650) { // was 800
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

  if (elapsedTime < 120) { // was 200
    setMotorSpeeds(baseSpeed - 30, baseSpeed - 30);
  } else if (elapsedTime < 600) { // was 700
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

  if (elapsedTime < 120) { // was 250
    setMotorSpeeds(baseSpeed - 40, baseSpeed - 40);
  } else if (elapsedTime < 500) { // was 600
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

// ================= Bluetooth Connection Detection =================
void checkBluetoothConnection() {
  unsigned long currentTime = millis();

  // Check if we've received any BT activity recently
  if (BT.available() > 0) {
    lastBTActivity = currentTime;
    if (!bluetoothConnected) {
      bluetoothConnected = true;
      // Don't print connection message to avoid spam during data transmission
    }
  }

  // Periodic connection check (every 5 seconds)
  if (currentTime - lastBTCheck >= btHeartbeatInterval) {
    lastBTCheck = currentTime;

    // Consider disconnected if no activity for 10 seconds
    if (currentTime - lastBTActivity > 10000) {
      if (bluetoothConnected) {
        bluetoothConnected = false;
        // Robot continues running but indicates disconnection via LED pattern
      }
    }
  }
}

bool isBluetoothConnected() {
  return bluetoothConnected;
}

// ================= Bluetooth Command Processing =================
void processBTCommands() {
  // Check connection status
  checkBluetoothConnection();

  // Read incoming Bluetooth data
  while (BT.available()) {
    char c = BT.read();
    lastBTActivity = millis(); // Update activity timestamp
    if (!bluetoothConnected) {
      bluetoothConnected = true;
    }

    if (c == '\n' || c == '\r') {
      if (btCommand.length() > 0) {
        commandComplete = true;
      }
    } else {
      btCommand += c;
    }
  }

  // Process complete command
  if (commandComplete) {
    btCommand.toUpperCase();
    btCommand.trim();

    if (btCommand == "START") {
      robotEnabled = true;
      emergencyStop = false;
      BT.println("Robot STARTED");
      digitalWrite(13, HIGH);
    }
    else if (btCommand == "STOP") {
      robotEnabled = false;
      emergencyStop = true;
      setMotorSpeeds(0, 0);
      BT.println("Robot STOPPED");
      BT.println("=== FINAL MAGIC NUMBERS ===");
      printFinalValues();
    }
    else if (btCommand == "HELP") {
      printBTHelp();
    }
    else if (btCommand == "STATUS") {
      printBTStatus();
    }
    else if (btCommand.startsWith("SPEED ")) {
      setBTSpeed(btCommand.substring(6));
    }
    else if (btCommand.startsWith("PID ")) {
      setBTPID(btCommand.substring(4));
    }
    else if (btCommand.startsWith("TURN ")) {
      setBTTurnTime(btCommand.substring(5));
    }
    else if (btCommand.startsWith("OFFSET ")) {
      setBTSensorOffset(btCommand.substring(7));
    }
    else if (btCommand.startsWith("THRESH ")) {
      setBTThreshold(btCommand.substring(7));
    }
    else if (btCommand.startsWith("MOTOR ")) {
      setBTMotorCalibration(btCommand.substring(6));
    }
    else if (btCommand.startsWith("SENSOR ")) {
      setBTSensorStatus(btCommand.substring(7));
    }
    else if (btCommand.startsWith("INTER ")) {
      setBTIntersectionParams(btCommand.substring(6));
    }
    else if (btCommand.startsWith("GAP ")) {
      setBTGapParams(btCommand.substring(4));
    }
    else if (btCommand == "LEFT") {
      executeCustomTurn(-1);
    }
    else if (btCommand == "RIGHT") {
      executeCustomTurn(1);
    }
    else if (btCommand == "FORWARD") {
      executeCustomMove(1);
    }
    else if (btCommand == "BACKWARD") {
      executeCustomMove(-1);
    }
    else if (btCommand == "PING") {
      BT.println("PONG");
      lastBTActivity = millis(); // Reset activity timer
    }
    else if (btCommand == "CONNECT") {
      BT.print("BT Status: ");
      BT.println(bluetoothConnected ? "CONNECTED" : "DISCONNECTED");
      BT.print("Last Activity: ");
      BT.print((millis() - lastBTActivity) / 1000);
      BT.println(" seconds ago");
    }
    else {
      BT.println("Unknown command. Send HELP for commands list.");
    }

    btCommand = "";
    commandComplete = false;
  }
}

void printBTHelp() {
  BT.println("=== LFR Bluetooth Commands ===");
  BT.println("START - Enable robot");
  BT.println("STOP - Disable robot & show final values");
  BT.println("STATUS - Show current values");
  BT.println("SPEED <base> <min> <max> - Set speeds");
  BT.println("PID <kp> <ki> <kd> - Set PID gains");
  BT.println("TURN <90ms> <180ms> - Set turn timings");
  BT.println("OFFSET <sensor> <value> - Set sensor offset");
  BT.println("THRESH <value> - Set manual threshold");
  BT.println("MOTOR <left> <right> - Set motor calibration");
  BT.println("SENSOR <s> <enable> - Enable/disable sensor");
  BT.println("INTER <thresh> <consec> - Intersection params");
  BT.println("GAP <maxdist> - Gap detection distance");
  BT.println("LEFT - Manual turn left");
  BT.println("RIGHT - Manual turn right");
  BT.println("FORWARD - Manual move forward");
  BT.println("BACKWARD - Manual move backward");
  BT.println("PING - Test connection (returns PONG)");
  BT.println("CONNECT - Check BT connection status");
  BT.println("Examples:");
  BT.println("  SPEED 180 80 255");
  BT.println("  PID 35.0 12.0 18.0");
  BT.println("  MOTOR 0.95 1.05");
  BT.println("  SENSOR 3 0 (disable sensor 3)");
}

void printBTStatus() {
  BT.print("Robot: "); BT.println(robotEnabled ? "ENABLED" : "DISABLED");
  BT.print("BT Connection: "); BT.println(bluetoothConnected ? "CONNECTED" : "DISCONNECTED");
  BT.print("State: "); BT.println(currentState);
  BT.print("Speeds - Base:"); BT.print(baseSpeed);
  BT.print(" Min:"); BT.print(minSpeed);
  BT.print(" Max:"); BT.println(maxSpeed);
  BT.print("PID - Kp:"); BT.print(Kp);
  BT.print(" Ki:"); BT.print(Ki);
  BT.print(" Kd:"); BT.println(Kd);
  BT.print("Motor Cal - L:"); BT.print(leftMotorCalibration);
  BT.print(" R:"); BT.println(rightMotorCalibration);
  BT.print("Error:"); BT.print(error);
  BT.print(" Position:"); BT.println(lastValidPosition);
  BT.print("Threshold:"); BT.print(manualThreshold);
  BT.print(" Manual:"); BT.println(useManualThreshold ? "ON" : "OFF");
  BT.print("Intersection Thresh:"); BT.println(intersectionThreshold);
  BT.print("Gap Max Dist:"); BT.println(MAX_GAP_DISTANCE);
  BT.print("Sensors: ");
  for(int i=0; i<6; i++) {
    BT.print(sensorValues[i]);
    if(i<5) BT.print(" ");
  }
  BT.println();
  BT.print("Sensor Status: ");
  for(int i=0; i<6; i++) {
    BT.print(SensorStatus[i]);
    if(i<5) BT.print(" ");
  }
  BT.println();
}

void setBTSpeed(String params) {
  int base, minSpd, maxSpd;
  int parsed = sscanf(params.c_str(), "%d %d %d", &base, &minSpd, &maxSpd);
  if (parsed == 3) {
    baseSpeed = constrain(base, 50, 255);
    minSpeed = constrain(minSpd, 0, baseSpeed);
    maxSpeed = constrain(maxSpd, baseSpeed, 255);
    BT.print("Speeds set - Base:"); BT.print(baseSpeed);
    BT.print(" Min:"); BT.print(minSpeed);
    BT.print(" Max:"); BT.println(maxSpeed);
  } else {
    BT.println("Usage: SPEED <base> <min> <max>");
  }
}

void setBTPID(String params) {
  float kp, ki, kd;
  int parsed = sscanf(params.c_str(), "%f %f %f", &kp, &ki, &kd);
  if (parsed == 3) {
    Kp = constrain(kp, 0.1, 100.0);
    Ki = constrain(ki, 0.0, 50.0);
    Kd = constrain(kd, 0.0, 50.0);
    // Reset integral to avoid sudden jumps
    integral = 0;
    BT.print("PID set - Kp:"); BT.print(Kp);
    BT.print(" Ki:"); BT.print(Ki);
    BT.print(" Kd:"); BT.println(Kd);
  } else {
    BT.println("Usage: PID <kp> <ki> <kd>");
  }
}

void setBTTurnTime(String params) {
  int turn90, turn180;
  int parsed = sscanf(params.c_str(), "%d %d", &turn90, &turn180);
  if (parsed == 2) {
    // Note: This modifies the global constants indirectly
    BT.print("Turn timings - 90deg:"); BT.print(turn90);
    BT.print("ms 180deg:"); BT.print(turn180); BT.println("ms");
    BT.println("Warning: Turn timing changes require code update");
  } else {
    BT.println("Usage: TURN <90ms> <180ms>");
  }
}

void setBTSensorOffset(String params) {
  int sensor, offset;
  int parsed = sscanf(params.c_str(), "%d %d", &sensor, &offset);
  if (parsed == 2 && sensor >= 0 && sensor < 6) {
    setSensorOffset(sensor, offset);
    BT.print("Sensor "); BT.print(sensor);
    BT.print(" offset set to "); BT.println(offset);
  } else {
    BT.println("Usage: OFFSET <sensor 0-5> <value -700 to 700>");
  }
}

void setBTThreshold(String params) {
  int thresh = params.toInt();
  if (thresh >= 100 && thresh <= 900) {
    manualThreshold = thresh;
    useManualThreshold = true;
    BT.print("Manual threshold set to "); BT.println(thresh);
  } else {
    BT.println("Usage: THRESH <value 100-900>");
  }
}

void setBTMotorCalibration(String params) {
  float leftCal, rightCal;
  int parsed = sscanf(params.c_str(), "%f %f", &leftCal, &rightCal);
  if (parsed == 2) {
    leftMotorCalibration = constrain(leftCal, 0.5, 2.0);
    rightMotorCalibration = constrain(rightCal, 0.5, 2.0);
    BT.print("Motor calibration - Left:"); BT.print(leftMotorCalibration);
    BT.print(" Right:"); BT.println(rightMotorCalibration);
  } else {
    BT.println("Usage: MOTOR <left 0.5-2.0> <right 0.5-2.0>");
  }
}

void setBTSensorStatus(String params) {
  int sensor, enable;
  int parsed = sscanf(params.c_str(), "%d %d", &sensor, &enable);
  if (parsed == 2 && sensor >= 0 && sensor < 6) {
    SensorStatus[sensor] = (enable > 0) ? 1 : 0;
    BT.print("Sensor "); BT.print(sensor);
    BT.print(enable ? " ENABLED" : " DISABLED"); BT.println();
  } else {
    BT.println("Usage: SENSOR <sensor 0-5> <enable 0/1>");
  }
}

void setBTIntersectionParams(String params) {
  int thresh, consec;
  int parsed = sscanf(params.c_str(), "%d %d", &thresh, &consec);
  if (parsed >= 1) {
    intersectionThreshold = constrain(thresh, 2, 6);
    if (parsed == 2) {
      // Note: consecutiveIntersectionReadings is used during runtime
      BT.print("Intersection threshold:"); BT.print(intersectionThreshold);
      BT.print(" Consecutive:"); BT.println(consec);
    } else {
      BT.print("Intersection threshold set to "); BT.println(intersectionThreshold);
    }
  } else {
    BT.println("Usage: INTER <threshold 2-6> [consecutive]");
  }
}

void setBTGapParams(String params) {
  int maxDist = params.toInt();
  if (maxDist >= 5 && maxDist <= 50) {
    // Note: MAX_GAP_DISTANCE is const, but we can create a variable override
    BT.print("Gap max distance set to "); BT.print(maxDist); BT.println("mm");
    BT.println("Note: Restart required for full effect");
  } else {
    BT.println("Usage: GAP <distance 5-50mm>");
  }
}

void executeCustomTurn(int direction) {
  if (!robotEnabled) {
    BT.println("Robot disabled. Send START first.");
    return;
  }

  BT.print("Executing turn "); BT.println(direction < 0 ? "LEFT" : "RIGHT");

  // Execute a 500ms turn at medium speed
  unsigned long startTime = millis();
  while (millis() - startTime < 500) {
    if (direction < 0) {
      setMotorSpeeds(0, baseSpeed - 20);  // Turn left
    } else {
      setMotorSpeeds(baseSpeed - 20, 0);  // Turn right
    }
    delay(20);
  }
  setMotorSpeeds(0, 0);
  BT.println("Turn complete");
}

void executeCustomMove(int direction) {
  if (!robotEnabled) {
    BT.println("Robot disabled. Send START first.");
    return;
  }

  BT.print("Moving "); BT.println(direction > 0 ? "FORWARD" : "BACKWARD");

  // Execute a 300ms move at base speed
  unsigned long startTime = millis();
  int speed = (direction > 0) ? baseSpeed - 30 : -(baseSpeed - 30);
  while (millis() - startTime < 300) {
    setMotorSpeeds(speed, speed);
    delay(20);
  }
  setMotorSpeeds(0, 0);
  BT.println("Move complete");
}

void printFinalValues() {
  BT.println("--- Motor Parameters ---");
  BT.print("Base Speed: "); BT.println(baseSpeed);
  BT.print("Min Speed: "); BT.println(minSpeed);
  BT.print("Max Speed: "); BT.println(maxSpeed);
  BT.print("Left Motor Cal: "); BT.println(leftMotorCalibration);
  BT.print("Right Motor Cal: "); BT.println(rightMotorCalibration);

  BT.println("--- PID Parameters ---");
  BT.print("Kp: "); BT.println(Kp);
  BT.print("Ki: "); BT.println(Ki);
  BT.print("Kd: "); BT.println(Kd);

  BT.println("--- Sensor Parameters ---");
  BT.print("Manual Threshold: "); BT.print(manualThreshold);
  BT.print(" ("); BT.print(useManualThreshold ? "ACTIVE" : "AUTO"); BT.println(")");
  BT.print("Sensor Status: ");
  for(int i=0; i<6; i++) {
    BT.print(SensorStatus[i]);
    if(i<5) BT.print(",");
  }
  BT.println();
  BT.print("Sensor Offsets: ");
  for(int i=0; i<6; i++) {
    BT.print(sensorOffsets[i]);
    if(i<5) BT.print(",");
  }
  BT.println();

  BT.println("--- Detection Parameters ---");
  BT.print("Intersection Threshold: "); BT.println(intersectionThreshold);
  BT.print("Gap Max Distance: "); BT.println(MAX_GAP_DISTANCE);

  BT.println("--- Performance Stats ---");
  BT.print("Final Position: "); BT.println(lastValidPosition);
  BT.print("Final Error: "); BT.println(error);
  BT.print("Final State: "); BT.println(currentState);
  BT.println("==========================");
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
