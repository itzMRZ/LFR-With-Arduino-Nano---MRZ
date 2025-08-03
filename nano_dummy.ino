
/*
  Robust Line Following Robot (LFR) Code - Version 2.1
  TCRT5000 6-Sensor Array Configuration: A0, A1, A2, A3, A4, A5

  Sensor Layout: [0][1][2][3][4][5]
  Motor Pins: Left Motor (5,6), Right Motor (9,10)

  Features:
  - Optimized for TCRT5000 IR reflective sensors
  - Sensor calibration for reliable performance across different surfaces
  - Advanced PID Control with adaptive parameters for smooth line following
  - Edge case handling (sharp turns, curves, Y and T intersections)
  - Sophisticated lost line recovery with multiple search strategies
  - Adaptive speed control based on line conditions
  - Non-blocking timing for reliable operation
  - Enhanced intersection detection using pattern recognition
  - Robust error handling to prevent common issues

  Improvements from v2.0:
  - Optimized threshold detection for TCRT5000 sensor characteristics
  - Adjusted calibration parameters for better IR reflectivity detection
  - Modified calibration routine for TCRT5000 optimal performance range
  - Fine-tuned sensor reading logic for TCRT5000 response curve
*/

// TCRT5000 Sensor Configuration
int sensorPins[] = {A0, A1, A2, A3, A4, A5};
int sensorValues[6];
int sensorMin[6] = {1023, 1023, 1023, 1023, 1023, 1023}; // Min calibration values (higher = white)
int sensorMax[6] = {0, 0, 0, 0, 0, 0};                   // Max calibration values (lower = black)
int tg = 500;  // Default threshold value (will be adjusted during calibration)
bool isCalibrated = false;                               // Calibration flag

// TCRT5000 specific settings
const int tcrtSamplingDelay = 1;  // Small delay between readings for stable TCRT5000 response
const float tcrtNoiseThreshold = 50.0;  // Ignore changes smaller than this to filter noise
const float tcrtThresholdPercentage = 0.35; // 35% threshold works well for TCRT5000
bool tcrtFlipLogic = false;  // Set to true if your TCRT5000 readings are inverted

// Motor Pin Definitions
const int leftMotor1 = 5;   // Left motor pin 1
const int leftMotor2 = 6;   // Left motor pin 2
const int rightMotor1 = 9;  // Right motor pin 1
const int rightMotor2 = 10; // Right motor pin 2

// PID Control Variables
float Kp = 30.0;    // Proportional gain
float Ki = 0.0;     // Integral gain
float Kd = 15.0;    // Derivative gain

float error = 0;
float lastError = 0;
float integral = 0;
float derivative = 0;
float PID_value = 0;

// Speed Control
int baseSpeed = 150;        // Base motor speed (0-255)
int maxSpeed = 200;         // Maximum motor speed
int minSpeed = 80;          // Minimum motor speed for turns
int leftMotorSpeed = 0;
int rightMotorSpeed = 0;

// Line Following States
enum RobotState {
  FOLLOWING,
  SHARP_LEFT,
  SHARP_RIGHT,
  MEDIUM_LEFT,           // New: 60-degree turns for triangle track
  MEDIUM_RIGHT,          // New: 60-degree turns for triangle track
  LOST_LINE,
  RECOVERY,
  T_INTERSECTION,
  Y_INTERSECTION,
  INTERSECTION_DECISION,
  TRACK_ENDED            // New: End of track detection
};

RobotState currentState = FOLLOWING;
unsigned long lostLineTime = 0;
unsigned long stateChangeTime = 0;
int lastValidPosition = 2500; // Center position initially
int lastPosition = 2500;     // For position tracking

// Recovery and Edge Case Handling
bool lineDetected = false;
int consecutiveLostReadings = 0;
int recoveryDirection = 0; // -1 for left, 1 for right, 0 for forward

// Intersection Handling
unsigned long intersectionStartTime = 0;
int intersectionDecision = 0; // 0 = straight, -1 = left, 1 = right
bool intersectionDetected = false;
int consecutiveIntersectionReadings = 0;

// Advanced Edge Case Handling
bool justExitedIntersection = false;
unsigned long intersectionExitTime = 0;
int continuousTurnCounter = 0;
bool inLongCurve = false;
int consecutiveSharpTurns = 0;
int lastTurnDirection = 0;
unsigned long lastTurnTime = 0;
unsigned long totalRecoveryTime = 0;
bool trackEnded = false;
int trackWidthSamples[10] = {0};
int sampleIndex = 0;
int intersectionThreshold = 4;

void setup() {
  Serial.begin(9600);
  Serial.println("TCRT5000 Line Follower Initializing...");

  // Initialize TCRT5000 sensor pins
  for (int i = 0; i < 6; i++) {
    pinMode(sensorPins[i], INPUT);
  }

  // Initialize motor pins
  pinMode(leftMotor1, OUTPUT);
  pinMode(leftMotor2, OUTPUT);
  pinMode(rightMotor1, OUTPUT);
  pinMode(rightMotor2, OUTPUT);

  // LED for status indication
  pinMode(13, OUTPUT);

  // Initial delay for TCRT5000 sensors to stabilize
  // TCRT5000 sensors need a moment to stabilize their readings after power-on
  Serial.println("Allowing TCRT5000 sensors to stabilize...");
  for (int i = 0; i < 10; i++) {
    digitalWrite(13, i % 2);  // Blink LED during stabilization
    delay(200);
  }

  // Run TCRT5000-optimized calibration routine
  calibrateSensors();

  // Quick sensor check after calibration
  Serial.println("Checking TCRT5000 sensor readings after calibration:");
  readSensors();
  for (int i = 0; i < 6; i++) {
    Serial.print("Sensor ");
    Serial.print(i);
    Serial.print(": ");
    Serial.println(sensorValues[i]);
  }

  Serial.println("TCRT5000 LFR Initialized - Ready to Follow Line");
  digitalWrite(13, HIGH);  // LED on indicates ready
  delay(1000); // Startup delay
}

// Sensor calibration routine optimized for TCRT5000 sensors
void calibrateSensors() {
  Serial.println("Calibrating TCRT5000 sensors...");
  digitalWrite(13, HIGH); // Turn on LED to indicate calibration mode

  // Blink LED to indicate calibration start
  for (int i = 0; i < 3; i++) {
    digitalWrite(13, LOW);
    delay(100);
    digitalWrite(13, HIGH);
    delay(100);
  }

  // TCRT5000 sensors need a proper calibration over both white and black surfaces
  // Calibration for 6 seconds with specific TCRT5000 movement pattern
  for (int i = 0; i < 600; i++) {
    // Move robot in a pattern that ensures sensors see both line and background
    if (i < 200) {
      // First phase: rotate left-right to find initial values
      if (i % 100 < 50) {
        moveMotors(80, -80); // Gentle rotate left
      } else {
        moveMotors(-80, 80); // Gentle rotate right
      }
    } else if (i < 400) {
      // Second phase: move forward-backward over line
      if (i % 100 < 50) {
        moveMotors(100, 100); // Forward
      } else {
        moveMotors(-100, -100); // Backward
      }
    } else {
      // Third phase: rotate with tighter movements for fine calibration
      if (i % 60 < 30) {
        moveMotors(60, -60); // Tighter rotate left
      } else {
        moveMotors(-60, 60); // Tighter rotate right
      }
    }

    // Read sensor values for calibration - TCRT5000 specific readings
    for (int j = 0; j < 6; j++) {
      int value = analogRead(sensorPins[j]);

      // Update min/max values
      if (value < sensorMin[j]) {
        sensorMin[j] = value;
      }
      if (value > sensorMax[j]) {
        sensorMax[j] = value;
      }
    }
    delay(10);
  }

  // Stop motors after calibration
  moveMotors(0, 0);

  // Calculate threshold values for each TCRT5000 sensor
  // TCRT5000 typically has better results with threshold set at 30-35% between min and max
  for (int i = 0; i < 6; i++) {
    // Set threshold at 35% between min and max for TCRT5000 optimal detection
    int threshold = sensorMin[i] + (sensorMax[i] - sensorMin[i]) * 0.35;
    Serial.print("TCRT5000 Sensor ");
    Serial.print(i);
    Serial.print(" range: ");
    Serial.print(sensorMin[i]);
    Serial.print("-");
    Serial.print(sensorMax[i]);
    Serial.print(", threshold: ");
    Serial.println(threshold);
  }

  isCalibrated = true;
  digitalWrite(13, LOW); // Turn off LED
  Serial.println("TCRT5000 Calibration complete!");
}

void loop() {
  // Use millis() for non-blocking timing
  static unsigned long lastUpdateTime = 0;
  unsigned long currentTime = millis();

  // Main loop running at approximately 50Hz (20ms)
  if (currentTime - lastUpdateTime >= 20) {
    lastUpdateTime = currentTime;

    readSensors();
    int position = calculatePosition();
    determineState();
    executeMovement();

    // Only print debug output every 100ms to avoid overwhelming the serial port
    static unsigned long lastDebugTime = 0;
    if (currentTime - lastDebugTime >= 100) {
      debugOutput();
      lastDebugTime = currentTime;
    }
  }
}

void readSensors() {
  // Optimized sensor reading logic for TCRT5000 sensors
  for (int i = 0; i < 6; i++) {
    int rawValue = analogRead(sensorPins[i]);

    // Use calibrated thresholds if available, optimized for TCRT5000
    // TCRT5000 has better discrimination at around 35% between min/max
    int threshold = isCalibrated ?
                   (sensorMin[i] + (sensorMax[i] - sensorMin[i]) * 0.35) :
                   tg;

    // TCRT5000 typically reads LOWER values for dark surfaces (line)
    // and HIGHER values for light surfaces (background)
    // This is the opposite of some other sensors, so be careful with the logic
    if(rawValue < threshold) {
      sensorValues[i] = 1;  // Line detected (lower value = darker surface = line)
    } else {
      sensorValues[i] = 0;  // No line detected (higher value = lighter surface = no line)
    }

    // Debug output for raw values
    if (i == 0) { // Only print first sensor to avoid flooding serial
      Serial.print("TCRT5000 ");
      Serial.print(i);
      Serial.print(": ");
      Serial.print(rawValue);
      Serial.print(" Threshold: ");
      Serial.print(threshold);
      Serial.print(" Value: ");
      Serial.print(sensorValues[i]);
      Serial.print(" (");
      Serial.print(sensorValues[i] == 1 ? "LINE" : "NO LINE");
      Serial.println(")");
    }
  }

  // Apply noise filtering for TCRT5000 sensors (they can be sensitive to ambient light)
  // Optional: Run a quick consistency check on readings to filter noise
  static int lastSensorValues[6] = {0, 0, 0, 0, 0, 0};
  static unsigned long lastReadTime = 0;

  // Only apply filtering if readings are very close in time (indicating possible noise)
  if (millis() - lastReadTime < 5) {
    for (int i = 0; i < 6; i++) {
      // If there's a change in reading in a very short time, it might be noise
      // Only keep the change if it persists for multiple readings
      if (sensorValues[i] != lastSensorValues[i]) {
        // Keep the old value for now, wait for consistent readings
        sensorValues[i] = lastSensorValues[i];
      }
    }
  } else {
    // Store current values for next comparison
    for (int i = 0; i < 6; i++) {
      lastSensorValues[i] = sensorValues[i];
    }
  }

  lastReadTime = millis();

  // Check if any sensor detects the line
  lineDetected = false;
  for (int i = 0; i < 6; i++) {
    if (sensorValues[i] == 1) {
      lineDetected = true;
      break;
    }
  }
}

int calculatePosition() {
  int position = 0;
  int activeSensors = 0;
  int lastPosition = lastValidPosition; // Keep track of last valid position

  // Calculate weighted position
  for (int i = 0; i < 6; i++) {
    if (sensorValues[i] == 1) {
      position += i * 1000; // Weight each sensor position (0-5000)
      activeSensors++;
    }
  }

  // Calculate average position with proper error handling
  if (activeSensors > 0) {
    position = position / activeSensors;
    lastValidPosition = position; // Update the last valid position
    consecutiveLostReadings = 0;
  } else {
    consecutiveLostReadings++;
    // Use last known position for recovery
    position = lastValidPosition;
  }

  // Calculate error for PID (center position is 2500)
  error = position - 2500;

  // Enhanced error calculation for better PID control
  if (activeSensors == 0 && consecutiveLostReadings > 10) {
    // If line is completely lost for a while, maintain the last error
    // but don't let it grow to prevent erratic behavior
    error = error * 0.8; // Gradually reduce error influence
  }

  return position;
}

void determineState() {
  // Prevent intersection detection immediately after exiting one (merge handling)
  if (justExitedIntersection && (millis() - intersectionExitTime < 1000)) {
    consecutiveIntersectionReadings = 0;
  }

  // Count active sensors for pattern recognition
  int activeSensors = 0;
  int leftSensors = 0;  // Sensors 0, 1
  int rightSensors = 0; // Sensors 4, 5
  int centerSensors = 0; // Sensors 2, 3
  int pattern = 0; // Bit pattern of sensors

  for (int i = 0; i < 6; i++) {
    if (sensorValues[i] == 1) {
      activeSensors++;
      // Create a bit pattern for easier pattern matching
      pattern |= (1 << i);

      if (i <= 1) leftSensors++;
      else if (i >= 4) rightSensors++;
      else centerSensors++;
    }
  }

  // Track width sampling for adaptive intersection detection
  if (currentState == FOLLOWING && lineDetected) {
    trackWidthSamples[sampleIndex] = activeSensors;
    sampleIndex = (sampleIndex + 1) % 10;

    // Calculate average track width
    int avgWidth = 0;
    for (int i = 0; i < 10; i++) {
      avgWidth += trackWidthSamples[i];
    }
    avgWidth /= 10;

    // Adjust intersection detection threshold based on track width
    if (avgWidth <= 2) {
      intersectionThreshold = 3; // Narrow track
    } else {
      intersectionThreshold = 5; // Wide track
    }
  }

  // Intersection Detection Logic with improved pattern recognition
  bool isIntersection = false;

  // Debug the bit pattern
  Serial.print("Pattern: ");
  Serial.println(pattern, BIN);

  // True T-Intersection detection:
  // Must have all or most sensors active (coming from normal line [0][0][1][1][0][0] to [1][1][1][1][1][1])
  // AND must verify it's not just a wide line by checking center sensors
  if (activeSensors >= 5) { // Almost all sensors active (true intersection)
    isIntersection = true;
    consecutiveIntersectionReadings++;

    // For T-intersection: if center sensors are strong, go straight; otherwise turn left
    if (centerSensors >= 2) {
      // Strong center line detected - go straight
      intersectionDecision = 0;
    } else {
      // No clear center path - this is a T where we must turn left
      intersectionDecision = -1;
    }
  }
  // Y-Intersection patterns: Clear left and right branches with some center
  else if (activeSensors >= 4 && leftSensors >= 1 && rightSensors >= 1 && centerSensors >= 1) {
    // This is a Y-intersection - always go left as specified
    isIntersection = true;
    consecutiveIntersectionReadings++;
    intersectionDecision = -1; // Always go left in Y-intersections
  }
  // Reject patterns like [1][1][0][0][1][1] which are just wide lines or curves
  else if (activeSensors == 4 && leftSensors == 2 && rightSensors == 2 && centerSensors == 0) {
    // This is NOT an intersection - it's likely a wide line or gentle curve
    // Don't treat as intersection
    isIntersection = false;
    consecutiveIntersectionReadings = 0;
  }
  // Strong left/right branch detection for Y intersections
  else if ((leftSensors >= 2 && centerSensors >= 1) ||
           (rightSensors >= 2 && centerSensors >= 1)) {
    isIntersection = true;
    consecutiveIntersectionReadings++;
    intersectionDecision = (leftSensors >= rightSensors) ? -1 : 1;
  }
  else {
    consecutiveIntersectionReadings = 0;
  }

  // State determination logic
  if (!lineDetected && consecutiveLostReadings > 5) {
    currentState = LOST_LINE;
  }
  // Intersection handling - require multiple consecutive readings for stability
  else if (isIntersection && consecutiveIntersectionReadings >= 3 && !justExitedIntersection) {
    if (activeSensors >= intersectionThreshold + 1) {
      currentState = T_INTERSECTION;
    } else if (activeSensors >= intersectionThreshold && leftSensors > 0 && rightSensors > 0) {
      currentState = Y_INTERSECTION;
    } else {
      currentState = INTERSECTION_DECISION;
    }

    if (intersectionStartTime == 0) {
      intersectionStartTime = millis();
      // Default intersection behavior
      if (leftSensors > rightSensors) {
        intersectionDecision = -1;
      } else if (rightSensors > leftSensors) {
        intersectionDecision = 1;
      } else {
        intersectionDecision = 0;
      }
    }
  }
  // Enhanced turn detection with medium turns for triangle track
  else if (leftSensors > 0 && rightSensors == 0 && centerSensors == 0 && activeSensors <= 3) {
    if (abs(error) > 2000 || activeSensors <= 1) {
      currentState = SHARP_LEFT; // 90-degree or sharper
    } else {
      currentState = MEDIUM_LEFT; // 60-degree turn (triangle)
    }
    recoveryDirection = -1;
    updateTurnTracking(-1);
  }
  else if (rightSensors > 0 && leftSensors == 0 && centerSensors == 0 && activeSensors <= 3) {
    if (abs(error) > 2000 || activeSensors <= 1) {
      currentState = SHARP_RIGHT; // 90-degree or sharper
    } else {
      currentState = MEDIUM_RIGHT; // 60-degree turn (triangle)
    }
    recoveryDirection = 1;
    updateTurnTracking(1);
  }
  else if (lineDetected) {
    // Reset intersection exit flag when clearly following line again
    if (currentState == FOLLOWING && (currentState == T_INTERSECTION ||
        currentState == Y_INTERSECTION || currentState == INTERSECTION_DECISION)) {
      justExitedIntersection = true;
      intersectionExitTime = millis();
    }

    currentState = FOLLOWING;
    intersectionStartTime = 0;
    consecutiveIntersectionReadings = 0;
    continuousTurnCounter = 0; // Reset turn counter when line is found
    inLongCurve = false;
  }
}

void executeMovement() {
  switch (currentState) {
    case FOLLOWING:
      followLineWithPID();
      digitalWrite(13, HIGH); // LED on when following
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
      digitalWrite(13, LOW); // LED off when lost
      break;

    case RECOVERY:
      executeRecovery();
      break;

    case TRACK_ENDED:
      executeTrackEnd();
      break;
  }
}

void followLineWithPID() {
  // Adaptive PID parameters based on situation
  float adaptiveKp = Kp;
  float adaptiveKi = Ki;
  float adaptiveKd = Kd;

  // Adjust PID parameters based on error magnitude for better handling
  if (abs(error) > 2000) {
    // Far from line - stronger correction
    adaptiveKp = Kp * 1.3;
    adaptiveKi = 0; // No integral when far from line
    adaptiveKd = Kd * 0.7; // Less derivative to avoid oscillation
  } else if (abs(error) < 500) {
    // Very close to line - fine tuning
    adaptiveKp = Kp * 0.8;
    adaptiveKi = Ki * 1.2; // More integral for steady-state correction
    adaptiveKd = Kd * 1.2; // More derivative for damping
  }

  // PID Calculation with adaptive parameters
  integral += error;
  derivative = error - lastError;

  // Limit integral windup with tighter bounds for stability
  integral = constrain(integral, -3000, 3000);

  // Calculate PID output with adaptive parameters
  PID_value = (adaptiveKp * error) + (adaptiveKi * integral) + (adaptiveKd * derivative);
  lastError = error;

  // Calculate motor speeds with asymmetric response for better turning
  if (error < 0) { // Line is to the left
    leftMotorSpeed = baseSpeed - abs(PID_value) * 0.9;  // Slightly softer left reduction
    rightMotorSpeed = baseSpeed + abs(PID_value) * 1.1; // Stronger right increase
  } else { // Line is to the right
    leftMotorSpeed = baseSpeed - abs(PID_value) * 1.1;  // Stronger left reduction
    rightMotorSpeed = baseSpeed + abs(PID_value) * 0.9; // Slightly softer right increase
  }

  // Constrain speeds with minimum floor to prevent stalling
  leftMotorSpeed = constrain(leftMotorSpeed, minSpeed, maxSpeed);
  rightMotorSpeed = constrain(rightMotorSpeed, minSpeed, maxSpeed);

  // Apply adaptive speed based on error magnitude and rate of change
  if (abs(error) > 1500 || abs(derivative) > 1000) {
    // Large error or rapid change - reduce speed for better control
    int adaptiveMax = maxSpeed - map(abs(error), 0, 2500, 0, 70);
    leftMotorSpeed = constrain(leftMotorSpeed, minSpeed, adaptiveMax);
    rightMotorSpeed = constrain(rightMotorSpeed, minSpeed, adaptiveMax);
  }

  setMotorSpeeds(leftMotorSpeed, rightMotorSpeed);
}

void executeSharpTurn(int direction) {
  // Track consecutive turns for better 180-degree curve handling
  continuousTurnCounter++;

  // If we've been turning for a while, we might be in a 180-degree curve
  if (continuousTurnCounter > 50) {
    inLongCurve = true;
    // Use slower, more controlled turning for long curves
    if (direction < 0) {
      setMotorSpeeds(minSpeed - 20, baseSpeed - 30);
    } else {
      setMotorSpeeds(baseSpeed - 30, minSpeed - 20);
    }
  } else {
    // Normal sharp turn logic for 90-degree turns
    if (direction < 0) {
      setMotorSpeeds(0, baseSpeed + 30);
    } else {
      setMotorSpeeds(baseSpeed + 30, 0);
    }
  }
}

// New function for 60-degree triangle turns
void executeMediumTurn(int direction) {
  // Gentler turn for 60-degree angles (triangle track)
  if (direction < 0) {
    setMotorSpeeds(minSpeed + 20, baseSpeed - 10);
  } else {
    setMotorSpeeds(baseSpeed - 10, minSpeed + 20);
  }
}

// Helper function to track turn sequences
void updateTurnTracking(int direction) {
  if (millis() - lastTurnTime > 2000) {
    consecutiveSharpTurns = 0; // Reset if turns are far apart
  }

  consecutiveSharpTurns++;
  lastTurnDirection = direction;
  lastTurnTime = millis();

  // Adjust recovery direction based on turn sequence (square track handling)
  if (consecutiveSharpTurns >= 2) {
    recoveryDirection = lastTurnDirection; // Continue in same direction for square tracks
  }
}

void executeLostLineRecovery() {
  static unsigned long recoveryStartTime = 0;
  static int recoveryPhase = 0;
  static int recoveryAttempts = 0;
  static int searchRadius = 0;

  if (recoveryStartTime == 0) {
    recoveryStartTime = millis();
    recoveryPhase = 0;
    // Increase search radius with repeated lost line events
    if (recoveryAttempts < 3) {
      searchRadius = recoveryAttempts * 200;
    } else {
      // Reset attempts if we've been trying too long
      recoveryAttempts = 0;
      searchRadius = 0;
    }
    recoveryAttempts++;
  }

  unsigned long elapsedTime = millis() - recoveryStartTime;
  totalRecoveryTime += 20; // Add loop time (20ms)

  // Check for end of track - if we've been searching too long
  if (totalRecoveryTime > 10000) { // 10 seconds of total recovery
    currentState = TRACK_ENDED;
    return;
  }

  // More sophisticated recovery logic with adaptive search patterns
  if (elapsedTime < 200) {
    // Phase 1: Stop briefly and assess
    setMotorSpeeds(0, 0);
    digitalWrite(13, HIGH); // Flash LED to indicate recovery
    delay(50);
    digitalWrite(13, LOW);

    // Check if we just temporarily lost the line
    readSensors();
    if (lineDetected) {
      recoveryStartTime = 0;
      recoveryAttempts = 0;
      totalRecoveryTime = 0; // Reset total recovery time on success
      currentState = FOLLOWING;
      return;
    }
  }
  else if (elapsedTime < (600 + searchRadius)) {
    // Phase 2: Search in last known direction with increasing radius
    // Use square track logic if we have turn history
    int searchDirection = (consecutiveSharpTurns >= 2) ? lastTurnDirection : recoveryDirection;

    if (searchDirection < 0) {
      setMotorSpeeds(-minSpeed, minSpeed + 30); // Turn left
    } else if (searchDirection > 0) {
      setMotorSpeeds(minSpeed + 30, -minSpeed); // Turn right
    } else {
      // If no known direction, try backward slightly then forward
      if (elapsedTime < 350) {
        setMotorSpeeds(-minSpeed, -minSpeed); // Move backward briefly
      } else {
        setMotorSpeeds(minSpeed, minSpeed); // Move forward
      }
    }
  }
  else if (elapsedTime < (1200 + searchRadius * 2)) {
    // Phase 3: Search in opposite direction with wider radius
    if (recoveryDirection < 0) {
      setMotorSpeeds(minSpeed + 30, -minSpeed); // Turn right
    } else {
      setMotorSpeeds(-minSpeed, minSpeed + 30); // Turn left
    }
  }
  else if (elapsedTime < (1800 + searchRadius * 3)) {
    // Phase 4: Try spiraling search pattern
    int spiralSpeed = minSpeed + 20;
    int turnRatio = (elapsedTime - 1200 - searchRadius * 2) / 100; // Increases over time

    if (turnRatio % 2 == 0) {
      setMotorSpeeds(spiralSpeed - turnRatio, spiralSpeed);
    } else {
      setMotorSpeeds(spiralSpeed, spiralSpeed - turnRatio);
    }
  }
  else {
    // Phase 5: Final attempt - just move forward a bit
    setMotorSpeeds(minSpeed, minSpeed);
    if (elapsedTime > (2400 + searchRadius * 3)) {
      recoveryStartTime = 0;
      recoveryDirection = (recoveryDirection == 0) ? 1 : -recoveryDirection; // Alternate directions
    }
  }

  // If line is found during recovery, reset
  if (lineDetected) {
    recoveryStartTime = 0;
    recoveryAttempts = 0; // Reset attempts on successful recovery
    totalRecoveryTime = 0; // Reset total recovery time
    currentState = FOLLOWING;
  }
}

void executeRecovery() {
  // Additional recovery logic if needed
  setMotorSpeeds(minSpeed, minSpeed);
  if (lineDetected) {
    currentState = FOLLOWING;
  }
}

// New function to handle track end
void executeTrackEnd() {
  // Stop the robot and indicate track completion
  setMotorSpeeds(0, 0);
  Serial.println("TRACK END DETECTED - MISSION COMPLETE!");

  // Blink LED to indicate completion
  static unsigned long lastBlinkTime = 0;
  if (millis() - lastBlinkTime > 500) {
    digitalWrite(13, !digitalRead(13)); // Toggle LED
    lastBlinkTime = millis();
  }

  // Optional: You could add a restart mechanism here
  // For now, robot stays stopped
}

void executeTIntersection() {
  unsigned long elapsedTime = millis() - intersectionStartTime;

  if (elapsedTime < 300) {
    // Phase 1: Move forward slightly to get past the intersection detection zone
    setMotorSpeeds(baseSpeed - 50, baseSpeed - 50);
  } else if (elapsedTime < 800) {
    // Phase 2: Execute turn based on decision
    if (intersectionDecision < 0) {
      // Turn left
      setMotorSpeeds(0, baseSpeed);
    } else if (intersectionDecision > 0) {
      // Turn right
      setMotorSpeeds(baseSpeed, 0);
    } else {
      // Go straight
      setMotorSpeeds(baseSpeed, baseSpeed);
    }
  } else {
    // Phase 3: Look for line again
    if (lineDetected) {
      currentState = FOLLOWING;
      intersectionStartTime = 0;
    } else if (elapsedTime > 1500) {
      // Intersection navigation failed, start recovery
      currentState = LOST_LINE;
      intersectionStartTime = 0;
    }
  }
}

void executeYIntersection() {
  unsigned long elapsedTime = millis() - intersectionStartTime;

  if (elapsedTime < 200) {
    // Phase 1: Move forward briefly
    setMotorSpeeds(baseSpeed - 30, baseSpeed - 30);
  } else if (elapsedTime < 700) {
    // Phase 2: Execute branch selection
    if (intersectionDecision < 0) {
      // Take left branch
      setMotorSpeeds(minSpeed, baseSpeed + 20);
    } else if (intersectionDecision > 0) {
      // Take right branch
      setMotorSpeeds(baseSpeed + 20, minSpeed);
    } else {
      // Continue straight (if possible)
      setMotorSpeeds(baseSpeed, baseSpeed);
    }
  } else {
    // Phase 3: Resume normal following
    if (lineDetected) {
      currentState = FOLLOWING;
      intersectionStartTime = 0;
    } else if (elapsedTime > 1200) {
      // Y-intersection navigation failed
      currentState = LOST_LINE;
      intersectionStartTime = 0;
    }
  }
}

void executeIntersectionDecision() {
  // General intersection handling for ambiguous cases
  unsigned long elapsedTime = millis() - intersectionStartTime;

  if (elapsedTime < 250) {
    // Move forward to clear intersection detection
    setMotorSpeeds(baseSpeed - 40, baseSpeed - 40);
  } else if (elapsedTime < 600) {
    // Execute decision
    if (intersectionDecision < 0) {
      setMotorSpeeds(0, baseSpeed - 20);
    } else if (intersectionDecision > 0) {
      setMotorSpeeds(baseSpeed - 20, 0);
    } else {
      setMotorSpeeds(baseSpeed - 20, baseSpeed - 20);
    }
  } else {
    // Resume following or recover
    if (lineDetected) {
      currentState = FOLLOWING;
      intersectionStartTime = 0;
    } else if (elapsedTime > 1000) {
      currentState = LOST_LINE;
      intersectionStartTime = 0;
    }
  }
}

void setMotorSpeeds(int leftSpeed, int rightSpeed) {
  // Left Motor Control
  if (leftSpeed > 0) {
    analogWrite(leftMotor1, leftSpeed);
    analogWrite(leftMotor2, 0);
  } else if (leftSpeed < 0) {
    analogWrite(leftMotor1, 0);
    analogWrite(leftMotor2, abs(leftSpeed));
  } else {
    analogWrite(leftMotor1, 0);
    analogWrite(leftMotor2, 0);
  }

  // Right Motor Control
  if (rightSpeed > 0) {
    analogWrite(rightMotor1, rightSpeed);
    analogWrite(rightMotor2, 0);
  } else if (rightSpeed < 0) {
    analogWrite(rightMotor1, 0);
    analogWrite(rightMotor2, abs(rightSpeed));
  } else {
    analogWrite(rightMotor1, 0);
    analogWrite(rightMotor2, 0);
  }
}

// Function for direct motor control during calibration
void moveMotors(int leftSpeed, int rightSpeed) {
  // Same implementation as setMotorSpeeds but specifically for calibration
  // Left Motor Control
  if (leftSpeed > 0) {
    analogWrite(leftMotor1, leftSpeed);
    analogWrite(leftMotor2, 0);
  } else if (leftSpeed < 0) {
    analogWrite(leftMotor1, 0);
    analogWrite(leftMotor2, abs(leftSpeed));
  } else {
    analogWrite(leftMotor1, 0);
    analogWrite(leftMotor2, 0);
  }

  // Right Motor Control
  if (rightSpeed > 0) {
    analogWrite(rightMotor1, rightSpeed);
    analogWrite(rightMotor2, 0);
  } else if (rightSpeed < 0) {
    analogWrite(rightMotor1, 0);
    analogWrite(rightMotor2, abs(rightSpeed));
  } else {
    analogWrite(rightMotor1, 0);
    analogWrite(rightMotor2, 0);
  }
}

void debugOutput() {
  // Print sensor values (from your original config)
  for (int i = 0; i < 6; i++) {
    Serial.print(sensorValues[i]);
    Serial.print(" ");
  }

  // Additional debug information
  Serial.print("| State: ");
  switch(currentState) {
    case FOLLOWING: Serial.print("FOLLOW"); break;
    case SHARP_LEFT: Serial.print("S_LEFT"); break;
    case SHARP_RIGHT: Serial.print("S_RIGHT"); break;
    case MEDIUM_LEFT: Serial.print("M_LEFT"); break;
    case MEDIUM_RIGHT: Serial.print("M_RIGHT"); break;
    case T_INTERSECTION: Serial.print("T_INT"); break;
    case Y_INTERSECTION: Serial.print("Y_INT"); break;
    case INTERSECTION_DECISION: Serial.print("INT_DEC"); break;
    case LOST_LINE: Serial.print("LOST"); break;
    case RECOVERY: Serial.print("RECOVER"); break;
    case TRACK_ENDED: Serial.print("ENDED"); break;
  }
  Serial.print(" | Error: ");
  Serial.print(error);
  Serial.print(" | L: ");
  Serial.print(leftMotorSpeed);
  Serial.print(" | R: ");
  Serial.print(rightMotorSpeed);
  Serial.print(" | Lost: ");
  Serial.print(consecutiveLostReadings);
  Serial.print(" | IntCnt: ");
  Serial.print(consecutiveIntersectionReadings);
  Serial.print(" | TurnCnt: ");
  Serial.print(continuousTurnCounter);
  Serial.print(" | SharpTurns: ");
  Serial.print(consecutiveSharpTurns);
  if (intersectionDecision != 0) {
    Serial.print(" | IntDec: ");
    Serial.print(intersectionDecision);
  }
  if (totalRecoveryTime > 1000) {
    Serial.print(" | RecTime: ");
    Serial.print(totalRecoveryTime);
  }
  Serial.println();
}
