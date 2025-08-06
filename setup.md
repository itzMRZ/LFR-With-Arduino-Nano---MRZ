# Setup and Calibration Guide

## 📋 Table of Contents

1. [Hardware Assembly](#hardware-assembly)
2. [Wiring Connections](#wiring-connections)
3. [Software Installation](#software-installation)
4. [Initial Testing](#initial-testing)
5. [Calibration Process](#calibration-process)
6. [Track Preparation](#track-preparation)
7. [Fine-Tuning Guide](#fine-tuning-guide)
8. [Troubleshooting](#troubleshooting)
9. [Competition Preparation](#competition-preparation)

## 🔧 Hardware Assembly

### Required Components

**Essential Components:**
- Arduino Nano (ATmega328P)
- 6x TCRT5000 IR Reflective Sensors
- TB6612FNG Motor Driver Module (upgraded from L298N)
- 2x DC Geared Motors (6V recommended)
- 2x Wheels (65-70mm diameter recommended)
- Chassis (acrylic/plastic recommended)
- 7.4V Li-Po battery or 6x AA batteries
- Jumper wires and breadboard/PCB
- Caster wheel or ball bearing for front/rear support

**Optional Components:**
- Voltage regulator (if using >9V power)
- Capacitors for motor noise filtering
- Switch for power control
- LED indicators for status

### Sensor Array Setup

**TCRT5000 Sensor Positioning:**
- **Spacing**: 15-20mm between sensors
- **Height**: 3-8mm above track surface
- **Angle**: Perpendicular to track surface
- **Array Width**: Total span should be 75-100mm
- **Sensor Order**: Left to Right → A0, A1, A2, A3, A4, A5

**Critical Mounting Tips:**
- Use adjustable mounts for height fine-tuning
- Ensure all sensors are at the same height
- Protect sensors from ambient light
- Secure wiring to prevent movement during operation

## 🔌 Wiring Connections

### Arduino Nano Pin Assignments

```
SENSOR CONNECTIONS:
Left Sensor (0)  → A0
Sensor 1         → A1
Sensor 2         → A2
Sensor 3         → A3
Sensor 4         → A4
Right Sensor (5) → A5

MOTOR DRIVER (TB6612FNG):
Left Motor PWM   → Pin 5  (PWMA)
Left Motor Dir1  → Pin 6  (AIN1)
Left Motor Dir2  → Pin 7  (AIN2)
Right Motor PWM  → Pin 9  (PWMB)
Right Motor Dir1 → Pin 10 (BIN1)
Right Motor Dir2 → Pin 11 (BIN2)
Motor Standby    → Pin 8  (STBY)

STATUS:
Built-in LED     → Pin 13 (automatic)

POWER:
Arduino VIN      → 7.4V (through TB6612FNG VM)
Arduino GND      → Common ground
```### TCRT5000 Wiring (Per Sensor)

```
TCRT5000    →   Arduino
VCC         →   5V
GND         →   GND
AO (Analog) →   A0-A5 (respective pins)
DO (Digital)→   Not connected
```

### TB6612FNG Motor Driver Wiring

**Advantages of TB6612FNG over L298N:**
- Higher efficiency (up to 95% vs 70%)
- Lower heat generation
- Better speed control
- Standby mode for power saving
- Smaller form factor

```
TB6612FNG    →   Connection
VM           →   7.4V Battery (+)
VCC          →   5V (Arduino 5V)
GND          →   Common Ground
AO1          →   Left Motor (+)
AO2          →   Left Motor (-)
BO1          →   Right Motor (+)
BO2          →   Right Motor (-)
PWMA         →   Arduino Pin 5
AIN1         →   Arduino Pin 6
AIN2         →   Arduino Pin 7
STBY         →   Arduino Pin 8
PWMB         →   Arduino Pin 9
BIN1         →   Arduino Pin 10
BIN2         →   Arduino Pin 11
```

**Important Wiring Notes:**
- **Motor Direction Testing**: TB6612FNG requires different direction control than L298N
- Use thick wires (18-22 AWG) for motor connections
- Keep sensor wires away from motor wires to reduce noise
- **STBY Pin**: Must be HIGH for motors to operate (Pin 8 controls this)
- **Power Supply**: VM pin handles motor power, VCC pin needs 5V for logic
- Add bypass capacitors near motors if experiencing noise

## 💻 Software Installation

### Arduino IDE Setup

1. **Download Arduino IDE** (1.8.19 or later)
2. **Install CH340 drivers** (for Arduino Nano clones)
3. **Board Configuration:**
   - Board: "Arduino Nano"
   - Processor: "ATmega328P"
   - Port: Select appropriate COM port

### Code Upload Process

1. **Connect Arduino Nano** via USB
2. **Open nano_compact.ino** in Arduino IDE
3. **Verify compilation** (Ctrl+R)
4. **Upload code** (Ctrl+U)
5. **Monitor serial output** (Ctrl+Shift+M) at 9600 baud

### Pre-Upload Checks

- Verify all connections are secure
- Ensure battery is disconnected during upload
- Check COM port selection
- Confirm board and processor settings

## 🧪 Initial Testing

### Basic Function Test

**Step 1: Power-On Test**
1. Connect battery (motors disconnected)
2. Arduino should power on (LED on Pin 13)
3. Open Serial Monitor (9600 baud)
4. Should see "Ready" message after calibration

**Step 2: Sensor Test**
1. Place robot on white surface
2. Wave black tape under sensors
3. Monitor sensor readings in Serial Monitor
4. All sensors should detect the line

**Step 3: Motor Test**
1. Connect motors
2. Manually test motor directions
3. Verify left/right motor assignments
4. Check for proper forward/backward movement

**Expected Behavior:**
- LED blinks during calibration (6 seconds)
- LED stays on during normal operation
- Robot should respond to line detection
- Motors should turn in correct directions

## 🎯 Calibration Process

### Automatic Calibration (Recommended)

The code includes automatic calibration that runs on every startup:

**Calibration Phases:**

**Phase 1 (2 seconds): Oscillation**
- Robot turns left and right
- Sensors exposed to various lighting conditions
- **What to do**: Place robot on track, let it move freely

**Phase 2 (2 seconds): Forward/Backward**
- Robot moves forward and backward
- Captures line and surface variations
- **What to do**: Ensure robot stays on track area

**Phase 3 (2 seconds): Fine Oscillation**
- Gentle left/right movements
- Fine-tunes threshold values
- **What to do**: Monitor for smooth movements

**Calibration Success Indicators:**
- LED turns off after 6 seconds
- Robot begins line following immediately
- Smooth, stable line tracking

### Manual Calibration (If Needed)

If automatic calibration fails:

1. **Check Sensor Values:**
   ```arduino
   // Add to loop() for debugging
   for(int i = 0; i < 6; i++) {
     Serial.print(analogRead(sensorPins[i]));
     Serial.print(" ");
   }
   Serial.println();
   ```

2. **Adjust Thresholds:**
   - White surface: Typically 600-900
   - Black line: Typically 100-400
   - Threshold: Usually 35% between min/max

3. **Manual Threshold Setting:**
   ```arduino
   // In readSensors() function, replace threshold calculation:
   int threshold = 500; // Adjust this value based on testing
   ```

### Calibration Quality Check

**Good Calibration Signs:**
- Consistent line detection across all sensors
- No false positives on white surface
- Clean on/off transitions
- Stable readings during movement

**Poor Calibration Signs:**
- Intermittent line detection
- False positives on white surface
- Oscillating sensor values
- Inconsistent thresholds

## 🛤️ Track Preparation

### Track Specifications

**Recommended Track Setup:**
- **Line Width**: 15-25mm (black electrical tape)
- **Track Color**: White or light-colored surface
- **Line Color**: Black (high contrast)
- **Surface**: Smooth, non-reflective
- **Lighting**: Even, indirect lighting

**Track Design Guidelines:**
- **Minimum Radius**: 15cm for curves
- **Intersection Angles**: 90° for T-junctions
- **Y-Junction Angles**: 45° branches
- **Straight Sections**: At least 30cm between features
- **Track Width**: Minimum 20cm for recovery space

### Testing Track Layout

**Basic Test Sections:**
1. **Straight Line** (50cm): Basic following test
2. **Gentle Curve** (R=30cm): Medium turn test
3. **Sharp Turn** (R=15cm): Sharp turn test
4. **S-Curve**: Direction change test
5. **T-Intersection**: Intersection handling test
6. **Y-Junction**: Branch selection test

**Advanced Test Sections:**
- Broken line segments
- Varying line widths
- Multiple intersections
- Long curves
- Speed sections

## ⚙️ Fine-Tuning Guide

### Speed Adjustment

**Basic Speed Parameters:**
```arduino
int baseSpeed = 150;    // Normal following speed
int maxSpeed = 200;     // Maximum allowed speed
int minSpeed = 80;      // Minimum speed for turns
```

**Speed Tuning Guidelines:**
- **Too Fast**: Oscillation, overshooting turns
- **Too Slow**: Poor intersection detection, inefficient
- **Optimal**: Smooth following, clean intersections

### PID Tuning

**Current PID Values:**
```arduino
float Kp = 30.0;   // Proportional gain
float Ki = 0.0;    // Integral gain
float Kd = 15.0;   // Derivative gain
```

**PID Tuning Process:**

**Step 1: Proportional (Kp)**
- Start with Kp = 20
- Increase until robot follows line
- If oscillating, reduce Kp
- If sluggish, increase Kp

**Step 2: Derivative (Kd)**
- Start with Kd = 10
- Increase to reduce overshoot
- If too damped, reduce Kd
- If still oscillating, increase Kd

**Step 3: Integral (Ki)**
- Usually keep Ki = 0 for stability
- Only increase if steady-state error exists
- Maximum Ki = 0.1 to prevent windup

**PID Tuning Chart:**
| Problem | Solution |
|---------|----------|
| Oscillation | Reduce Kp, Increase Kd |
| Slow Response | Increase Kp |
| Overshoot | Increase Kd |
| Steady Error | Small Ki (0.05-0.1) |

### Intersection Tuning

**Intersection Threshold:**
```arduino
int intersectionThreshold = 4; // Sensors needed for detection
```

**Timing Adjustments:**
- **T-Intersection**: 300ms forward, 500ms turn
- **Y-Intersection**: 200ms forward, 500ms turn
- **Recovery Timeout**: 10 seconds maximum

## 🔧 Troubleshooting

### Common Problems and Solutions

**Problem: Robot doesn't follow line**
- **Check**: Sensor connections and calibration
- **Solution**: Re-run calibration, verify wiring
- **Test**: Manual sensor readings

**Problem: Robot oscillates heavily**
- **Check**: PID parameters, sensor noise
- **Solution**: Reduce Kp, increase Kd, check for loose connections
- **Test**: Gradual PID adjustment

**Problem: Misses intersections**
- **Check**: Sensor alignment, intersection threshold
- **Solution**: Lower threshold, improve sensor mounting
- **Test**: Manual intersection detection

**Problem: Gets stuck in recovery**
- **Check**: Recovery direction, timeout values
- **Solution**: Adjust recovery patterns, check motor directions
- **Test**: Simulate line loss scenarios

**Problem: Motors don't work**
- **Check**: Motor driver connections, power supply
- **Solution**: Verify L298N wiring, check battery voltage
- **Test**: Direct motor connection

### Debugging Tools

**Serial Monitor Commands:**
```arduino
// Add to code for debugging
Serial.print("State: "); Serial.println(currentState);
Serial.print("Error: "); Serial.println(error);
Serial.print("Sensors: ");
for(int i=0; i<6; i++) {
  Serial.print(sensorValues[i]); Serial.print(" ");
}
Serial.println();
```

**LED Status Indicators:**
- **LED ON**: Normal line following
- **LED OFF**: Line lost or recovery mode
- **LED BLINKING**: Track ended
- **RAPID BLINKING**: Calibration phase

## 🏁 Competition Preparation

### Pre-Competition Checklist

**Hardware Checks:**
- [ ] All connections secure and tested
- [ ] Battery fully charged (>7V)
- [ ] Sensors clean and aligned
- [ ] Motors running smoothly
- [ ] Wheels properly attached

**Software Checks:**
- [ ] Code uploaded and verified
- [ ] Calibration working properly
- [ ] PID parameters optimized
- [ ] Intersection detection tested
- [ ] Recovery system validated

**Track Testing:**
- [ ] Test on competition-style track
- [ ] Verify all intersection types
- [ ] Check speed optimization
- [ ] Validate recovery scenarios
- [ ] Measure completion times

### Competition Day Procedure

**Setup Phase (5 minutes):**
1. **Power on robot** (automatic calibration starts)
2. **Allow 6-second calibration** (don't interfere)
3. **Quick sensor test** (wave hand over sensors)
4. **Position at start line**
5. **Final battery voltage check**

**Competition Run:**
1. **Place robot at start** (sensors over line)
2. **Ensure stable position** (robot not moving)
3. **Wait for start signal**
4. **Monitor LED status** (should stay on)
5. **Don't interfere** unless safety issue

**Backup Procedures:**
- Carry spare Arduino Nano (pre-programmed)
- Backup battery pack
- Emergency PID settings noted
- Quick sensor realignment tools

### Performance Optimization

**Speed Optimization:**
- Test different baseSpeed values (120-180)
- Optimize curve speeds
- Balance speed vs. accuracy

**Accuracy Optimization:**
- Fine-tune sensor positioning
- Optimize PID parameters
- Test various track widths

**Reliability Optimization:**
- Stress-test all connections
- Validate edge case handling
- Ensure consistent calibration

This comprehensive setup guide should get your LFR robot running optimally for both testing and competition environments!
