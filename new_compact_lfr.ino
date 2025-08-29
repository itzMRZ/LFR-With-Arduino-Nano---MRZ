// nano_compact_fixed.ino
// Improved TCRT5000 6-sensor LFR for Arduino Nano + TB6612FNG
// Changes made: intersection handling (prefer straight on '+' ), 90deg pivot routine,
// 180deg turnaround when track end detected, motor trim calibration, tunable magic numbers
// and clearer gap/intersection logic. Keep previous features: PID, gap detection, recovery.

// -------------------- USER-TUNABLE MAGIC NUMBERS --------------------
// Tune these first (comments explain when to change)
// Slightly reduced base speed for stability and raised min speed for stronger turns
const int BASE_SPEED = 170;           // normal forward PWM (0-255). Lower for slippery/slow tracks
const int MIN_SPEED = 100;            // used for slow search/turns
const int MAX_SPEED = 255;
const int MOTOR_TRIM_LEFT = 0;        // add/subtract to left PWM if bot veers right
const int MOTOR_TRIM_RIGHT = 0;       // add/subtract to right PWM if bot veers left
const int START_DELAY_MS = 2000;      // wait time before starting motion

const int INTERSECTION_THRESHOLD = 4; // number of sensors (enabled) seeing line -> candidate intersection
const int PLUS_STRAIGHT_ALLOWANCE = 2; // minimum center sensors seeing line to prefer straight on '+'
const int CONSECUTIVE_INTERSECTION_READINGS_REQUIRED = 2; // slightly faster confirmation

const int GAP_MAX_DISTANCE_MM = 100;  // max gap length (mm) to try gap detection before declaring track end
const int GAP_CHECK_TIME_MS = 700;    // how long to attempt crossing gap
const int GAP_PAUSE_MS = 100;         // small pause before searching

const int TURN_90_ROTATE_MS = 290;    // time to rotate roughly 90deg in place at MIN_SPEED (calibrate)
const int TURN_180_ROTATE_MS = 640;   // time to rotate roughly 180deg in place at MIN_SPEED (calibrate)

// PID gains (start conservative, tune if oscillation occurs)
// PID gains tuned for smoother response with the updated speeds
float Kp = 1.0;
float Ki = 0.0010;
float Kd = 16.0;

// Sensor pins
int sensorPins[] = {A0, A1, A2, A3, A4, A5};
int sensorRaw[6];
int sensorBin[6]; // 1 = line detected, 0 = no line
int sensorMin[6] = {1023,1023,1023,1023,1023,1023};
int sensorMax[6] = {0,0,0,0,0,0};

// Motor pins (TB6612FNG, Nano)
const int leftMotorPWM = 10;   // PWMA D10
const int leftMotorDir1 = 3;   // AIN1
const int leftMotorDir2 = 2;   // AIN2
const int rightMotorPWM = 9;   // PWMB D9
const int rightMotorDir1 = 5;  // BIN1
const int rightMotorDir2 = 6;  // BIN2
const int motorStandby = 4;    // STBY

// State enums
enum State {FOLLOWING, INTERSECTION_DECISION, T_INTERSECTION, Y_INTERSECTION, TURNING, GAP_DETECTION, TRACK_ENDED};
State currentState = FOLLOWING;

// Helpers
unsigned long lastRead = 0;
unsigned long loopInterval = 20; // ms

// PID state
long lastPosition = 2500;
long integral = 0;
long lastError = 0;

// Intersection helpers
int consecutiveIntersectionReadings = 0;
unsigned long intersectionSeenAt = 0;

// Gap helpers
unsigned long gapStartTime = 0;
// removed unused gapDistanceEstimate

// Action sub-states for non-blocking control
bool interActive = false;      // intersection handling in progress
int interPhase = 0;
bool interPreferredLeft = false;
bool interFallbackTried = false;
unsigned long interPhaseStart = 0;

bool gapActive = false;        // gap crossing in progress
unsigned long gapPhaseStart = 0;

bool trackEndActive = false;   // track end behavior in progress
int tePhase = 0;
unsigned long tePhaseStart = 0;

// Helpers to end actions
void endIntersection(bool found) { stopMotors(); interActive = false; currentState = FOLLOWING; }
void endTrackEnd(bool found) { if (found) { currentState = FOLLOWING; } else { stopMotors(); } trackEndActive = false; gapStartTime = 0; }

// ================== Sensor Offset Controller (percentage-based) ==================
// Each sensor can virtually shift its perceived position by a percentage of the base spacing (1000 units).
// Example: +10 shifts a sensor by +100 units; -10 shifts by -100 units. Recommended range: [-70..70].
int sensorOffsetPct[6] = {0,0,3.6,0,0,0};

inline int clampOffsetPct(int pct) { return constrain(pct, -70, 70); }
void setSensorOffsetPct(uint8_t index, int pct) {
  if (index >= 6) return; sensorOffsetPct[index] = clampOffsetPct(pct);
}
int getSensorOffsetPct(uint8_t index) { return (index < 6) ? sensorOffsetPct[index] : 0; }

inline long adjustedWeightForSensor(uint8_t i) {
  long base = (long)i * 1000L;
  long delta = ((long)sensorOffsetPct[i] * 1000L) / 100L; // percentage of spacing
  if (delta > 700) delta = 700; if (delta < -700) delta = -700; // safety clamp
  return base + delta;
}

// Motor helper
void setMotorSpeeds(int left, int right) {
  // apply trims
  left = constrain(left + MOTOR_TRIM_LEFT, -MAX_SPEED, MAX_SPEED);
  right = constrain(right + MOTOR_TRIM_RIGHT, -MAX_SPEED, MAX_SPEED);

  // left motor
  if (left > 0) {
    digitalWrite(leftMotorDir1, HIGH); digitalWrite(leftMotorDir2, LOW);
    analogWrite(leftMotorPWM, left);
  } else if (left < 0) {
    digitalWrite(leftMotorDir1, LOW); digitalWrite(leftMotorDir2, HIGH);
    analogWrite(leftMotorPWM, -left);
  } else {
  // Stop behavior (coast by default; brake if LFR_BRAKE_STOP is defined)
#ifdef LFR_BRAKE_STOP
  digitalWrite(leftMotorDir1, HIGH); digitalWrite(leftMotorDir2, HIGH); // brake
  analogWrite(leftMotorPWM, 255);
#else
  digitalWrite(leftMotorDir1, LOW); digitalWrite(leftMotorDir2, LOW);   // coast
  analogWrite(leftMotorPWM, 0);
#endif
  }
  // right motor
  if (right > 0) {
    digitalWrite(rightMotorDir1, HIGH); digitalWrite(rightMotorDir2, LOW);
    analogWrite(rightMotorPWM, right);
  } else if (right < 0) {
    digitalWrite(rightMotorDir1, LOW); digitalWrite(rightMotorDir2, HIGH);
    analogWrite(rightMotorPWM, -right);
  } else {
  // Stop behavior (coast by default; brake if LFR_BRAKE_STOP is defined)
#ifdef LFR_BRAKE_STOP
  digitalWrite(rightMotorDir1, HIGH); digitalWrite(rightMotorDir2, HIGH); // brake
  analogWrite(rightMotorPWM, 255);
#else
  digitalWrite(rightMotorDir1, LOW); digitalWrite(rightMotorDir2, LOW);    // coast
  analogWrite(rightMotorPWM, 0);
#endif
  }
}

void stopMotors() {
  setMotorSpeeds(0,0);
}

// Simple rotate in-place for calibration-based angle turns
void rotateInPlaceLeft(unsigned long ms, int speed) {
  setMotorSpeeds(-speed, speed); delay(ms); stopMotors();
}
void rotateInPlaceRight(unsigned long ms, int speed) {
  setMotorSpeeds(speed, -speed); delay(ms); stopMotors();
}

// Read & binarize sensors (auto-calibration performed separately)
void readSensors() {
  for (int i=0;i<6;i++) {
    sensorRaw[i] = analogRead(sensorPins[i]);
    // map using min/max if available
    int v = sensorRaw[i];
    int thr = (sensorMin[i]+sensorMax[i]) / 2;
  sensorBin[i] = (v < thr) ? 1 : 0; // black line -> lower values on TCRT5000
#ifdef LFR_EXTRA_DIAGNOSTICS
  // Optional: simple noise guard by sticking last state within a tiny band
  static int lastBin[6] = {0,0,0,0,0,0};
  int band = (sensorMax[i]-sensorMin[i]) / 32; // ~3% hysteresis
  if (band < 5) band = 5; // ensure a minimum band to avoid chatter
  int up = thr + band; int down = thr - band;
  if (v > down && v < up) sensorBin[i] = lastBin[i];
  lastBin[i] = sensorBin[i];
#endif
  }
}

int enabledActiveSensors() {
  int c=0; for (int i=0;i<6;i++) if (sensorBin[i]==1) c++; return c;
}

int leftCount() { return sensorBin[0] + sensorBin[1]; }
int centerCount() { return sensorBin[2] + sensorBin[3]; }
int rightCount() { return sensorBin[4] + sensorBin[5]; }

// Determine state with improved '+' handling
void determineState() {
  // If an action is active, hold the corresponding state
  if (interActive) { currentState = INTERSECTION_DECISION; return; }
  if (gapActive) { currentState = GAP_DETECTION; return; }
  if (trackEndActive) { currentState = TRACK_ENDED; return; }

  int enabled = enabledActiveSensors();
  int l = leftCount(); int c = centerCount(); int r = rightCount();

  // Intersection candidate
  if (enabled >= INTERSECTION_THRESHOLD) {
    // stable detection requirement
    if (consecutiveIntersectionReadings == 0) intersectionSeenAt = millis();
    consecutiveIntersectionReadings++;
  if (consecutiveIntersectionReadings >= CONSECUTIVE_INTERSECTION_READINGS_REQUIRED) {
      // check for '+' pattern: left>0 && right>0 && center>0
      if (l>0 && r>0 && c>0) {
        // prefer straight if previous lastPosition was near center
        if (abs(lastPosition - 2500) < 600 || c >= PLUS_STRAIGHT_ALLOWANCE) {
          currentState = FOLLOWING; // '+' assume straight path available
          consecutiveIntersectionReadings = 0;
          return;
        } else {
          currentState = INTERSECTION_DECISION; // ambiguous - decide
        }
      } else {
        currentState = INTERSECTION_DECISION;
      }
    } else {
      // not stable yet - continue following until confirmed
      currentState = FOLLOWING;
    }
    return;
  } else {
    consecutiveIntersectionReadings = 0;
  }

  // Gap detection
  if (enabled == 0) {
    // start gap timer
    if (gapStartTime == 0) gapStartTime = millis();
    unsigned long el = millis() - gapStartTime;
  if (el > GAP_PAUSE_MS && el < GAP_CHECK_TIME_MS) {
      currentState = GAP_DETECTION;
    } else if (el >= GAP_CHECK_TIME_MS) {
      // declare track end if gap distance estimate bigger than threshold
      currentState = TRACK_ENDED;
    }
    return;
  } else {
    gapStartTime = 0;
  }

  // Normal following
  currentState = FOLLOWING;
}

// Intersection handling: decision and turn routines
void handleIntersection() {
  // Non-blocking intersection handling with fallback
  if (!interActive) {
    interActive = true; interPhase = 0; interFallbackTried = false; interPhaseStart = millis();
    int l = leftCount(); int c = centerCount(); int r = rightCount();
    interPreferredLeft = (c==0 && l >= r);
    if (c > 0) { interPhase = 10; interPhaseStart = millis(); }
  }

  switch (interPhase) {
    case 0: // settle pause
      if (millis() - interPhaseStart >= 40) { interPhase = 1; interPhaseStart = millis(); }
      else { stopMotors(); }
      break;
    case 1: // rotate 90 toward preferred direction
      if (interPreferredLeft) setMotorSpeeds(-MIN_SPEED, MIN_SPEED); else setMotorSpeeds(MIN_SPEED, -MIN_SPEED);
      if (millis() - interPhaseStart >= TURN_90_ROTATE_MS) { interPhase = 2; interPhaseStart = millis(); }
      break;
    case 2: // probe forward for line
      if (enabledActiveSensors() > 0) { endIntersection(true); break; }
      if (millis() - interPhaseStart >= 500) {
        if (!interFallbackTried) { interPhase = 3; interPhaseStart = millis(); interFallbackTried = true; }
        else { endIntersection(false); }
      } else {
        if (interPreferredLeft) setMotorSpeeds(MIN_SPEED, MIN_SPEED-8); else setMotorSpeeds(MIN_SPEED-8, MIN_SPEED);
      }
      break;
    case 3: // rotate 180 to opposite side for fallback
      if (interPreferredLeft) setMotorSpeeds(MIN_SPEED, -MIN_SPEED); else setMotorSpeeds(-MIN_SPEED, MIN_SPEED);
      if (millis() - interPhaseStart >= TURN_180_ROTATE_MS) { interPhase = 4; interPhaseStart = millis(); }
      break;
    case 4: // probe forward again
      if (enabledActiveSensors() > 0) { endIntersection(true); break; }
      if (millis() - interPhaseStart >= 500) { endIntersection(false); }
      else {
        if (interPreferredLeft) setMotorSpeeds(MIN_SPEED-8, MIN_SPEED); else setMotorSpeeds(MIN_SPEED, MIN_SPEED-8);
      }
      break;
    case 10: // straight burst
      setMotorSpeeds(BASE_SPEED-10, BASE_SPEED-10);
      if (millis() - interPhaseStart >= 100) { endIntersection(true); }
      break;
  }
}

void executeGapDetection() {
  // Non-blocking gap crossing with gentle wiggle
  if (!gapActive) { gapActive = true; gapPhaseStart = millis(); }
  unsigned long elapsed = millis() - gapPhaseStart;
  if (elapsed < GAP_PAUSE_MS) { stopMotors(); return; }
  if (elapsed < GAP_CHECK_TIME_MS) {
    int slow = BASE_SPEED - 60;
    // wiggle every ~150ms
    if (((elapsed - GAP_PAUSE_MS) / 150) % 2 == 0) setMotorSpeeds(slow, slow-10); else setMotorSpeeds(slow-10, slow);
    if (enabledActiveSensors() > 0) { gapActive = false; gapStartTime = 0; currentState = FOLLOWING; }
  } else {
    gapActive = false; currentState = TRACK_ENDED;
  }
}

void performTrackEndBehavior() {
  // Non-blocking 180° turn, scan, then brief left-right sweep
  if (!trackEndActive) { trackEndActive = true; tePhase = 0; tePhaseStart = millis(); stopMotors(); }
  switch (tePhase) {
    case 0: // settle 50ms
      if (millis() - tePhaseStart >= 50) { tePhase = 1; tePhaseStart = millis(); }
      else { stopMotors(); }
      break;
    case 1: // rotate 180 left
      setMotorSpeeds(-MIN_SPEED, MIN_SPEED);
      if (millis() - tePhaseStart >= TURN_180_ROTATE_MS) { tePhase = 2; tePhaseStart = millis(); }
      break;
    case 2: // slow scan forward up to 800ms
      if (enabledActiveSensors() > 0) { endTrackEnd(true); break; }
      if (millis() - tePhaseStart < 800) { setMotorSpeeds(MIN_SPEED, MIN_SPEED); }
      else { tePhase = 3; tePhaseStart = millis(); }
      break;
    case 3: // half 90 left sweep
      setMotorSpeeds(-MIN_SPEED, MIN_SPEED);
      if (millis() - tePhaseStart >= (TURN_90_ROTATE_MS/2)) { tePhase = 4; tePhaseStart = millis(); }
      break;
    case 4: // probe 400ms
      if (enabledActiveSensors() > 0) { endTrackEnd(true); break; }
      if (millis() - tePhaseStart < 400) { setMotorSpeeds(MIN_SPEED, MIN_SPEED); }
      else { tePhase = 5; tePhaseStart = millis(); }
      break;
    case 5: // full 90 right sweep
      setMotorSpeeds(MIN_SPEED, -MIN_SPEED);
      if (millis() - tePhaseStart >= TURN_90_ROTATE_MS) { tePhase = 6; tePhaseStart = millis(); }
      break;
    case 6: // probe 400ms
      if (enabledActiveSensors() > 0) { endTrackEnd(true); break; }
      if (millis() - tePhaseStart < 400) { setMotorSpeeds(MIN_SPEED, MIN_SPEED); }
      else { endTrackEnd(false); }
      break;
  }
}

// Simple PID-based follow (position from sensors replaced with lastPosition usage for simplicity)
void lineFollowingPID() {
  // compute a rough position from sensor binary pattern
  // weights: leftmost=0 ... rightmost=5000
  long pos=0;
  int seen=0;
  for (int i=0;i<6;i++) if (sensorBin[i]) { pos+=adjustedWeightForSensor(i); seen++; }
  if (seen==0) pos = lastPosition; else pos/=seen;

  long error = pos - 2500;
  // Anti-windup: reset integral when signal lost
  if (seen == 0) { integral = 0; }
  integral += error;
  integral = constrain(integral, -3500, 3500);
  long derivative = error - lastError;
  long output = (long)(Kp*error + Ki*integral + Kd*derivative/1.0);
  lastError = error; lastPosition = pos;

  // Slightly stronger correction with clamped output
  output = constrain(output, -4000, 4000);
  int leftPWM = constrain(BASE_SPEED - output/38, 0, MAX_SPEED);
  int rightPWM = constrain(BASE_SPEED + output/38, 0, MAX_SPEED);
  setMotorSpeeds(leftPWM, rightPWM);
}

void setup() {
  for (int i=0;i<6;i++) pinMode(sensorPins[i], INPUT);
  pinMode(leftMotorPWM, OUTPUT); pinMode(leftMotorDir1, OUTPUT); pinMode(leftMotorDir2, OUTPUT);
  pinMode(rightMotorPWM, OUTPUT); pinMode(rightMotorDir1, OUTPUT); pinMode(rightMotorDir2, OUTPUT);
  pinMode(motorStandby, OUTPUT);
  digitalWrite(motorStandby, HIGH);
  // optional LED on D13
  pinMode(13, OUTPUT);
  // initial calibration pass (read min/max a few times)
  for (int r=0;r<200;r++) { for (int i=0;i<6;i++) { int v=analogRead(sensorPins[i]); if (v<sensorMin[i]) sensorMin[i]=v; if (v>sensorMax[i]) sensorMax[i]=v; } delay(5); }

#ifdef LFR_EXTRA_DIAGNOSTICS
  // Initialize serial for diagnostics output
  Serial.begin(115200);
  // Optional: brief LED pattern to confirm startup
  for (int i=0;i<2;i++){ digitalWrite(13, LOW); delay(80); digitalWrite(13, HIGH); delay(80);}
#endif

#ifdef LFR_OFFSET_TUNING
  if (!Serial) Serial.begin(115200);
#endif

  // Startup delay to allow placement on track
  stopMotors();
  delay(START_DELAY_MS);
}

void loop() {
  if (millis() - lastRead < loopInterval) return; lastRead = millis();
  readSensors();
  determineState();

  // Reset integral/derivative when not in following to avoid stale accumulation
  if (currentState != FOLLOWING) { integral = 0; lastError = 0; }

  switch (currentState) {
    case FOLLOWING:
      digitalWrite(13, HIGH);
      lineFollowingPID();
      break;
    case INTERSECTION_DECISION:
      digitalWrite(13, LOW);
      handleIntersection();
      break;
    case GAP_DETECTION:
      digitalWrite(13, LOW);
      executeGapDetection();
      break;
    case TRACK_ENDED:
      performTrackEndBehavior();
      break;
    default:
      stopMotors();
  }

#ifdef LFR_EXTRA_DIAGNOSTICS
  // Optional lightweight runtime diagnostics via serial (off by default)
  static unsigned long lastDiag=0; if (millis()-lastDiag>200){
    lastDiag=millis();
    Serial.print("pos:"); Serial.print(lastPosition); Serial.print(", err:"); Serial.print(lastError);
    Serial.print(", bins:"); for(int i=0;i<6;i++){ Serial.print(sensorBin[i]); if(i<5) Serial.print(' ');}
    Serial.print(", state:"); Serial.println((int)currentState);
  }
#endif

#ifdef LFR_OFFSET_TUNING
  // Simple runtime offset tuning via Serial.
  // Commands:
  //   O i pct    -> set offset for sensor i (0..5) to pct (-70..70)
  //   OG         -> print all offsets
  // Example: "O 2 -10" sets sensor 2 to -10%.
  if (Serial && Serial.available()) {
    char cmd = Serial.peek();
    if (cmd == 'O') {
      String line = Serial.readStringUntil('\n');
      line.trim();
      if (line.length() >= 1) {
        if (line == "OG") {
          Serial.print("OFFSETS%: ");
          for (int i=0;i<6;i++){ Serial.print(sensorOffsetPct[i]); if(i<5) Serial.print(' ');} Serial.println();
        } else {
          // parse: O i pct
          int i=0, pct=0; char c;
          int n = sscanf(line.c_str(), "%c %d %d", &c, &i, &pct);
          if (n == 3 && i>=0 && i<6) { setSensorOffsetPct((uint8_t)i, pct); Serial.println("OK"); }
          else { Serial.println("ERR"); }
        }
      } else { Serial.println("ERR"); Serial.read(); }
    } else {
      Serial.read();
    }
  }
#endif
}

// -------------------- END --------------------
// NOTES: This is a compact improved version. Please open the original file for the full-featured debug & telemetry
