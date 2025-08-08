// TB6612FNG Individual Motor Control
// This code allows you to control the left and right motors independently
// via serial commands for direction and speed.

// --- PIN DEFINITIONS ---
// TB6612FNG Motor Driver Pins
const int leftMotorPWM = 10;   // PWMA - D10 (Speed)
const int leftMotorDir1 = 3;   // AIN1 - D3  (Direction)
const int leftMotorDir2 = 2;   // AIN2 - D2  (Direction)
const int rightMotorPWM = 9;   // PWMB - D9 (Speed)
const int rightMotorDir1 = 5;  // BIN1 - D5 (Direction)
const int rightMotorDir2 = 6;  // BIN2 - D6 (Direction)
const int motorStandby = 4;    // STBY - D4 (Enable/Disable)

// --- GLOBAL STATE VARIABLES ---
int currentLeftSpeed = 0;
int currentRightSpeed = 0;
// Direction: 1 = Forward, -1 = Reverse, 0 = Stop
int currentLeftDir = 0;
int currentRightDir = 0;


void setup() {
  Serial.begin(9600);

  // Initialize all motor control pins as outputs
  pinMode(leftMotorPWM, OUTPUT);
  pinMode(leftMotorDir1, OUTPUT);
  pinMode(leftMotorDir2, OUTPUT);
  pinMode(rightMotorPWM, OUTPUT);
  pinMode(rightMotorDir1, OUTPUT);
  pinMode(rightMotorDir2, OUTPUT);
  pinMode(motorStandby, OUTPUT);
  pinMode(LED_BUILTIN, OUTPUT); // Use built-in LED for status

  // Auto-start: Move both motors forward at speed 150

  // Direct motor control without Serial dependency
  digitalWrite(motorStandby, HIGH); // Enable motor driver

  // Left motor forward
  digitalWrite(leftMotorDir1, HIGH);
  digitalWrite(leftMotorDir2, LOW);
  analogWrite(leftMotorPWM, 255);

  // Right motor forward
  digitalWrite(rightMotorDir1, HIGH);
  digitalWrite(rightMotorDir2, LOW);
  analogWrite(rightMotorPWM, 255);

  // Update state variables
  currentLeftDir = 1;
  currentLeftSpeed = 255;
  currentRightDir = 1;
  currentRightSpeed = 255;

  // Turn on LED to indicate motors are running
  digitalWrite(LED_BUILTIN, HIGH);

  // Print instructions only if Serial is available
  if (Serial) {
    printInstructions();
    Serial.println("AUTO-START: Both motors running forward at speed 255");
  }
}void loop() {
  // Check if there is data from the Serial Monitor
  if (Serial.available()) {
    // Read the command part (e.g., "LF", "RSTOP")
    String command = Serial.readStringUntil(' ');
    command.trim();
    command.toUpperCase();

    // The rest of the line might contain a speed value
    int speed = Serial.parseInt();
    // Constrain speed to the valid PWM range (0-255)
    speed = constrain(speed, 0, 255);

    // --- COMMAND PROCESSING ---
    if (command == "LF") {
      moveLeftMotor(1, speed); // Left Forward
    } else if (command == "LR") {
      moveLeftMotor(-1, speed); // Left Reverse
    } else if (command == "LSTOP") {
      moveLeftMotor(0, 0); // Left Stop
    } else if (command == "RF") {
      moveRightMotor(1, speed); // Right Forward
    } else if (command == "RR") {
      moveRightMotor(-1, speed); // Right Reverse
    } else if (command == "RSTOP") {
      moveRightMotor(0, 0); // Right Stop
    } else if (command == "STOP") {
      stopAllMotors(); // Stop everything
    } else if (command == "STATUS") {
      showStatus();
    } else {
      Serial.println("Unknown command. Check the command list.");
    }

    // After processing a command, clear the serial buffer
    while (Serial.available()) {
      Serial.read();
    }
  }
}

// --- CORE MOTOR FUNCTIONS ---

/**
 * @brief Controls the left motor.
 * @param direction 1 for Forward, -1 for Reverse, 0 for Stop.
 * @param speed PWM value (0-255).
 */
void moveLeftMotor(int direction, int speed) {
  digitalWrite(motorStandby, HIGH); // Enable motor driver
  currentLeftDir = direction;
  currentLeftSpeed = speed;

  if (direction == 1) { // Forward
    digitalWrite(leftMotorDir1, HIGH);
    digitalWrite(leftMotorDir2, LOW);
    analogWrite(leftMotorPWM, speed);
    if (Serial) {
      Serial.print("Left Motor: FORWARD at speed ");
      Serial.println(speed);
    }
  } else if (direction == -1) { // Reverse
    digitalWrite(leftMotorDir1, LOW);
    digitalWrite(leftMotorDir2, HIGH);
    analogWrite(leftMotorPWM, speed);
    if (Serial) {
      Serial.print("Left Motor: REVERSE at speed ");
      Serial.println(speed);
    }
  } else { // Stop
    digitalWrite(leftMotorDir1, LOW);
    digitalWrite(leftMotorDir2, LOW);
    analogWrite(leftMotorPWM, 0);
    currentLeftSpeed = 0;
    if (Serial) {
      Serial.println("Left Motor: STOPPED");
    }
  }
  updateLedStatus();
}

/**
 * @brief Controls the right motor.
 * @param direction 1 for Forward, -1 for Reverse, 0 for Stop.
 * @param speed PWM value (0-255).
 */
void moveRightMotor(int direction, int speed) {
  digitalWrite(motorStandby, HIGH); // Enable motor driver
  currentRightDir = direction;
  currentRightSpeed = speed;

  if (direction == 1) { // Forward
    digitalWrite(rightMotorDir1, HIGH);
    digitalWrite(rightMotorDir2, LOW);
    analogWrite(rightMotorPWM, speed);
    if (Serial) {
      Serial.print("Right Motor: FORWARD at speed ");
      Serial.println(speed);
    }
  } else if (direction == -1) { // Reverse
    digitalWrite(rightMotorDir1, LOW);
    digitalWrite(rightMotorDir2, HIGH);
    analogWrite(rightMotorPWM, speed);
    if (Serial) {
      Serial.print("Right Motor: REVERSE at speed ");
      Serial.println(speed);
    }
  } else { // Stop
    digitalWrite(rightMotorDir1, LOW);
    digitalWrite(rightMotorDir2, LOW);
    analogWrite(rightMotorPWM, 0);
    currentRightSpeed = 0;
    if (Serial) {
      Serial.println("Right Motor: STOPPED");
    }
  }
  updateLedStatus();
}

/**
 * @brief Stops both motors and disables the driver.
 */
void stopAllMotors() {
  if (Serial) {
    Serial.println("--- EMERGENCY STOP ---");
  }
  // Set direction pins to LOW for safety
  digitalWrite(leftMotorDir1, LOW);
  digitalWrite(leftMotorDir2, LOW);
  digitalWrite(rightMotorDir1, LOW);
  digitalWrite(rightMotorDir2, LOW);

  // Set PWM signals to 0
  analogWrite(leftMotorPWM, 0);
  analogWrite(rightMotorPWM, 0);

  // Disable the motor driver chip
  digitalWrite(motorStandby, LOW);

  // Update state variables
  currentLeftSpeed = 0;
  currentRightSpeed = 0;
  currentLeftDir = 0;
  currentRightDir = 0;
  updateLedStatus();
  if (Serial) {
    Serial.println("All motors stopped and driver disabled.");
  }
}

// --- HELPER FUNCTIONS ---

/**
 * @brief Turns the built-in LED ON if any motor is running, OFF otherwise.
 */
void updateLedStatus() {
  if (currentLeftSpeed > 0 || currentRightSpeed > 0) {
    digitalWrite(LED_BUILTIN, HIGH); // LED ON
  } else {
    digitalWrite(LED_BUILTIN, LOW); // LED OFF
  }
}

/**
 * @brief Prints the current status of both motors to the Serial Monitor.
 */
void showStatus() {
  Serial.println("\n===== CURRENT STATUS =====");

  // Left Motor Status
  Serial.print("Left Motor:  ");
  if (currentLeftDir == 1) Serial.print("FORWARD");
  else if (currentLeftDir == -1) Serial.print("REVERSE");
  else Serial.print("STOPPED");
  Serial.print(" | Speed: ");
  Serial.println(currentLeftSpeed);

  // Right Motor Status
  Serial.print("Right Motor: ");
  if (currentRightDir == 1) Serial.print("FORWARD");
  else if (currentRightDir == -1) Serial.print("REVERSE");
  else Serial.print("STOPPED");
  Serial.print(" | Speed: ");
  Serial.println(currentRightSpeed);

  // Driver Status
  Serial.print("Driver (STBY Pin): ");
  Serial.println(digitalRead(motorStandby) ? "ENABLED" : "DISABLED");
  Serial.println("========================\n");
}

/**
 * @brief Prints the initial instructions and command list.
 */
void printInstructions() {
  Serial.println("\n========================================");
  Serial.println("    TB6612FNG INDIVIDUAL MOTOR CONTROL");
  Serial.println("========================================");
  Serial.println("\nCommands (enter in Serial Monitor):");
  Serial.println("  - LF [speed]   (e.g., 'LF 200')  - Left motor Forward");
  Serial.println("  - LR [speed]   (e.g., 'LR 150')  - Left motor Reverse");
  Serial.println("  - LSTOP                        - Stop Left motor");
  Serial.println("  - RF [speed]   (e.g., 'RF 200')  - Right motor Forward");
  Serial.println("  - RR [speed]   (e.g., 'RR 150')  - Right motor Reverse");
  Serial.println("  - RSTOP                        - Stop Right motor");
  Serial.println("  - STOP                         - EMERGENCY STOP all motors");
  Serial.println("  - STATUS                       - Show current motor status");
  Serial.println("\nNOTE: [speed] is a value from 0 to 255.");
  Serial.println("========================================\n");
  Serial.println("System Ready. Waiting for commands...");
}