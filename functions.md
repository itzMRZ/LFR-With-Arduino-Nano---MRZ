# Function Reference Guide

## Overview

This document provides a comprehensive reference for all functions in the Arduino Nano LFR system. Each function is categorized by its primary purpose and includes detailed explanations of parameters, behavior, and usage.

## 🔧 Core System Functions

### `setup()`
**Purpose**: Initialize the robot system
**Parameters**: None
**Behavior**:
- Initializes serial communication (9600 baud)
- Configures sensor and motor pins
- Performs automatic sensor calibration
- Sets up status LED
- Prepares robot for operation

### `loop()`
**Purpose**: Main execution cycle
**Parameters**: None
**Behavior**:
- Runs at 50Hz (20ms intervals)
- Executes sensor reading, position calculation, state determination, and movement
- Non-blocking design for real-time performance

## 📡 Sensor Management Functions

### `readSensors()`
**Purpose**: Read and process TCRT5000 sensor array
**Parameters**: None
**Behavior**:
- Reads analog values from 6 sensors (A0-A5)
- Applies calibrated thresholds (35% method)
- Implements noise filtering (5ms minimum between changes)
- Updates `sensorValues[]` array and `lineDetected` flag
- Constrains analog readings to valid range (0-1023)

**Safety Features**:
- Input validation and range checking
- Fallback to safe defaults if calibration fails

### `calibrateSensors()`
**Purpose**: Automatic sensor calibration routine
**Parameters**: None
**Behavior**:
- **Phase 1 (0-200 cycles)**: Oscillating movement for sensor exposure
- **Phase 2 (200-400 cycles)**: Forward/backward movement
- **Phase 3 (400-600 cycles)**: Fine oscillation
- Records minimum and maximum values for each sensor
- Validates calibration results and applies safe defaults if needed
- Total duration: ~6 seconds

**Calibration Validation**:
- Checks for invalid min/max ranges
- Applies safe defaults (min=200, max=800) if calibration fails

## 🧮 Position & Control Functions

### `calculatePosition()`
**Purpose**: Determine line position and error calculation
**Parameters**: None
**Behavior**:
- Calculates weighted average position (0-5000 scale)
- Updates `error` value (center position = 2500)
- Maintains `lastValidPosition` for recovery
- Tracks `consecutiveLostReadings` counter
- Applies error constraints (-2500 to +2500)

**Position Scale**:
- 0 = Far left
- 2500 = Center
- 5000 = Far right

### `followLineWithPID()`
**Purpose**: PID-based line following control
**Parameters**: None
**Behavior**:
- Implements adaptive PID with situational parameter adjustment
- Calculates motor speeds based on PID output
- Applies speed constraints and adaptive limits
- Updates integral and derivative components

**Adaptive Parameters**:
- **High Error (>2000)**: Kp×1.3, Ki=0, Kd×0.7
- **Low Error (<500)**: Kp×0.8, Ki×1.2, Kd×1.2
- **Normal**: Standard PID values

## 🔍 State Management Functions

### `determineState()`
**Purpose**: Analyze sensor patterns and determine robot state
**Parameters**: None
**Behavior**:
- Analyzes sensor activation patterns
- Detects intersections, turns, and line loss
- Updates `currentState` and related flags
- Implements priority-based state selection

**State Priority (Highest to Lowest)**:
1. Line loss detection
2. Intersection detection
3. Turn detection
4. Normal line following

**Intersection Detection Logic**:
- **T-Intersection**: 5+ sensors active
- **Y-Intersection**: 4+ sensors with left, right, and center branches
- **False Positive Rejection**: Patterns like `[1][1][0][0][1][1]`

### `executeMovement()`
**Purpose**: Execute movement based on current state
**Parameters**: None
**Behavior**:
- Routes execution to appropriate state handler
- Manages LED status indicators
- Provides safety fallback for undefined states

## 🎯 Movement Execution Functions

### `executeSharpTurn(int direction)`
**Purpose**: Handle sharp turn maneuvers
**Parameters**:
- `direction`: -1 for left, 1 for right
**Behavior**:
- Aggressive turning with one motor stopped
- Detects long curves (>50 cycles) and adapts strategy
- Updates turn tracking counters

### `executeMediumTurn(int direction)`
**Purpose**: Handle moderate turn maneuvers
**Parameters**:
- `direction`: -1 for left, 1 for right
**Behavior**:
- Gentle turning with speed differential
- Maintains forward momentum
- Suitable for gradual curves

### `executeTIntersection()`
**Purpose**: Navigate T-intersection
**Parameters**: None
**Behavior**:
- **Phase 1 (0-300ms)**: Move forward to center intersection
- **Phase 2 (300-800ms)**: Execute turn based on `intersectionDecision`
- **Phase 3**: Wait for line detection or timeout (1.5s)

### `executeYIntersection()`
**Purpose**: Navigate Y-intersection
**Parameters**: None
**Behavior**:
- **Phase 1 (0-200ms)**: Gentle forward movement
- **Phase 2 (200-700ms)**: Execute branch selection
- **Phase 3**: Wait for line detection or timeout (1.2s)

### `executeIntersectionDecision()`
**Purpose**: Handle general intersection cases
**Parameters**: None
**Behavior**:
- **Phase 1 (0-250ms)**: Cautious forward movement
- **Phase 2 (250-600ms)**: Execute turn decision
- **Phase 3**: Wait for line detection or timeout (1.0s)

## 🔄 Recovery System Functions

### `executeLostLineRecovery()`
**Purpose**: Multi-phase line recovery system
**Parameters**: None
**Behavior**:
- **Phase 1 (0-200ms)**: Stop and quick scan
- **Phase 2 (200-600ms+)**: Search in preferred direction
- **Phase 3 (600-1200ms+)**: Search in opposite direction
- **Phase 4 (1200-1800ms+)**: Spiral search pattern
- **Phase 5**: Final forward attempt

**Advanced Features**:
- Adaptive search radius based on attempt count
- Direction memory from turn tracking
- Progressive timeout expansion
- Total recovery timeout: 10 seconds

### `updateTurnTracking(int direction)`
**Purpose**: Track turn history for intelligent recovery
**Parameters**:
- `direction`: -1 for left, 1 for right
**Behavior**:
- Updates consecutive turn counters
- Records last turn direction and timing
- Resets counters after 2-second gaps
- Sets recovery direction based on turn history

### `executeRecovery()`
**Purpose**: Simple forward recovery
**Parameters**: None
**Behavior**:
- Move forward at minimum speed
- Transition to following when line is detected
- Used for minor line loss situations

### `executeTrackEnd()`
**Purpose**: Handle track completion
**Parameters**: None
**Behavior**:
- Stop all motor movement
- Blink status LED (500ms intervals)
- Maintain safe stopped state

## 🔧 Motor Control Functions

### `setMotorSpeeds(int leftSpeed, int rightSpeed)`
**Purpose**: Control motor speeds with TB6612FNG motor driver
**Parameters**:
- `leftSpeed`: PWM value (-255 to 255)
- `rightSpeed`: PWM value (-255 to 255)
**Behavior**:
- Constrains input values to safe PWM range
- Controls motor direction using DIR1/DIR2 pins
- Applies PWM to PWMA/PWMB pins
- Implements brake mode when speed = 0 (both DIR pins HIGH)

**TB6612FNG Control Logic**:
- **Forward**: DIR1=HIGH, DIR2=LOW, PWM=speed
- **Reverse**: DIR1=LOW, DIR2=HIGH, PWM=speed
- **Brake**: DIR1=HIGH, DIR2=HIGH, PWM=255

**Safety Features**:
- Input range validation
- Safe motor direction control
- Active braking for immediate stops

### `moveMotors(int leftSpeed, int rightSpeed)`
**Purpose**: Wrapper function for motor control
**Parameters**:
- `leftSpeed`: PWM value (-255 to 255)
- `rightSpeed`: PWM value (-255 to 255)
**Behavior**:
- Simple pass-through to `setMotorSpeeds()`
- Provides consistent API for motor control

### `emergencyStop()`
**Purpose**: Emergency stop function for TB6612FNG
**Parameters**: None
**Behavior**:
- Momentarily disables motor driver via STBY pin
- Re-enables driver and applies full brake
- Provides immediate stop capability
- Used in track-end and safety scenarios## 📊 Global Variables Reference

### Hardware Pin Assignments (TB6612FNG)
- `leftMotorPWM`: Pin 5 (PWMA - Left motor speed)
- `leftMotorDir1`: Pin 6 (AIN1 - Left motor direction 1)
- `leftMotorDir2`: Pin 7 (AIN2 - Left motor direction 2)
- `rightMotorPWM`: Pin 9 (PWMB - Right motor speed)
- `rightMotorDir1`: Pin 10 (BIN1 - Right motor direction 1)
- `rightMotorDir2`: Pin 11 (BIN2 - Right motor direction 2)
- `motorStandby`: Pin 8 (STBY - Enable/disable motor driver)

### Sensor Arrays
- `sensorPins[6]`: Pin assignments (A0-A5)
- `sensorValues[6]`: Current sensor readings (0/1)
- `sensorMin[6]`: Calibration minimum values
- `sensorMax[6]`: Calibration maximum values

### Control Parameters
- `Kp, Ki, Kd`: PID constants
- `baseSpeed, maxSpeed, minSpeed`: Speed limits
- `error, lastError, integral, derivative`: PID variables

### State Variables
- `currentState`: Current robot state (enum)
- `lineDetected`: Boolean flag for line presence
- `lastValidPosition`: Last known line position
- `consecutiveLostReadings`: Line loss counter

### Intersection Variables
- `intersectionStartTime`: Timing for intersection phases
- `intersectionDecision`: Turn decision (-1, 0, 1)
- `justExitedIntersection`: Boolean flag
- `intersectionThreshold`: Adaptive detection threshold

### Recovery Variables
- `recoveryDirection`: Preferred search direction
- `totalRecoveryTime`: Cumulative recovery time
- `lastTurnDirection`: Most recent turn direction
- `consecutiveSharpTurns`: Turn tracking counter

## 🔄 Function Call Flow

```
setup() → calibrateSensors() → loop()
    ↓
loop() → readSensors() → calculatePosition() → determineState() → executeMovement()
    ↓
executeMovement() → [State-specific functions] → setMotorSpeeds()
```

This reference guide provides complete documentation for understanding and modifying the LFR system's behavior.
