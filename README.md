# Arduino Nano Line Following Robot (LFR) - Complete System

## 📚 Documentation Navigation

- **[📖 README.md](README.md)** - System overview and capabilities (you are here)
- **[🔧 functions.md](functions.md)** - Complete function reference and API documentation
- **[⚙️ setup.md](setup.md)** - Hardware setup, calibration, and troubleshooting guide

## Overview
This is a sophisticated line-following robot system designed specifically for Arduino Nano with TCRT5000 sensor array. The code provides intelligent navigation, intersection handling, and robust recovery mechanisms for competitive line-following applications.

## 🚀 Key Capabilities

### **Line Following Performance**
- **Adaptive PID Control**: Dynamic parameter adjustment based on track conditions
- **High-Speed Following**: Optimized for smooth, fast line tracking
- **Curve Handling**: Intelligent speed adaptation for sharp and medium curves
- **Noise Filtering**: TCRT5000-specific filtering for stable sensor readings

### **Intersection Intelligence**
- **T-Intersection Detection**: Recognizes and navigates true T-junctions
- **Y-Intersection Handling**: Smart branch selection for Y-shaped intersections
- **False Positive Prevention**: Rejects wide curves mistaken as intersections
- **Adaptive Decision Making**: Context-aware turn selection

### **Advanced Recovery Systems**
- **Multi-Phase Recovery**: Progressive search patterns when line is lost
- **Spiral Search**: Expanding search radius for complex track layouts
- **Direction Memory**: Remembers last turn direction for intelligent recovery
- **Timeout Protection**: Automatic track-end detection after prolonged loss

### **Safety & Reliability**
- **Motor Protection**: PWM value constraints and safe speed limits
- **Sensor Validation**: Input range checking and calibration verification
- **Memory Optimization**: Efficient code size (17.5KB) for Arduino Nano
- **State Machine Robustness**: 11 well-defined states with safe transitions

## 📊 Supported Track Scenarios

### **Basic Line Following**
- ✅ Straight lines
- ✅ Gentle curves
- ✅ Sharp 90° turns
- ✅ S-curves and chicanes
- ✅ Variable line widths

### **Intersection Types**
- ✅ **T-Intersections**: 5+ sensors active, clear perpendicular branches
- ✅ **Y-Intersections**: 4+ sensors with left, right, and center branches
- ✅ **Partial Intersections**: Single-side branches
- ❌ **False Positives**: Wide curves like `[1][1][0][0][1][1]` are rejected

### **Edge Cases Handled**
- ✅ **Line Loss**: Advanced recovery with multiple search patterns
- ✅ **Sensor Noise**: TCRT5000-optimized filtering
- ✅ **Calibration Failure**: Safe fallback to default thresholds
- ✅ **Track End**: Intelligent detection and safe stopping
- ✅ **Long Curves**: Adaptive speed and turn tracking
- ✅ **Rapid Direction Changes**: Turn history and momentum tracking

## 🎯 State Machine Architecture

The robot operates using 11 distinct states:

1. **FOLLOWING** - Normal line following with PID control
2. **SHARP_LEFT/RIGHT** - Aggressive turning for tight corners
3. **MEDIUM_LEFT/RIGHT** - Moderate turning for gentle curves
4. **T_INTERSECTION** - T-junction navigation
5. **Y_INTERSECTION** - Y-junction navigation
6. **INTERSECTION_DECISION** - General intersection handling
7. **LOST_LINE** - Multi-phase recovery system
8. **RECOVERY** - Simple forward recovery
9. **TRACK_ENDED** - Safe stopping with status indication

## 🔧 Hardware Specifications

### **Required Components**
- Arduino Nano (ATmega328P)
- 6x TCRT5000 IR Sensors (A0-A5)
- TB6612FNG Motor Driver (upgraded for better efficiency)
- 2x DC Geared Motors
- Power Supply (7.4V recommended)
- Chassis and wheels

### **Pin Configuration**
```
Sensors: A0, A1, A2, A3, A4, A5 (left to right)
TB6612FNG Motor Driver:
  Left Motor: Pin 5 (PWM), Pin 6 (Dir1), Pin 7 (Dir2)
  Right Motor: Pin 9 (PWM), Pin 10 (Dir1), Pin 11 (Dir2)
  Standby: Pin 8 (Enable/Disable)
Status LED: Pin 13
```

## 📈 Performance Characteristics

### **Speed Parameters**
- **Base Speed**: 150 PWM (adjustable)
- **Maximum Speed**: 200 PWM
- **Minimum Speed**: 80 PWM
- **Turn Speeds**: Dynamically calculated

### **PID Parameters**
- **Kp**: 30.0 (Proportional gain)
- **Ki**: 0.0 (Integral gain - minimal for stability)
- **Kd**: 15.0 (Derivative gain)
- **Adaptive Tuning**: Parameters adjust based on error magnitude

### **Timing Specifications**
- **Sensor Update**: 20ms (50 Hz)
- **Noise Filter**: 5ms minimum between sensor changes
- **Intersection Timeout**: 1.5-2.4s depending on type
- **Recovery Timeout**: 10s maximum before track-end detection

## 🏁 Competition Features

### **Optimizations for Speed**
- Non-blocking code design
- Efficient sensor processing
- Adaptive speed control
- Momentum-based recovery

### **Reliability Measures**
- Comprehensive error handling
- Safe motor operation
- Robust state transitions
- Memory-efficient design

## 📝 Quick Start

**For first-time users:**
1. **Start with [setup.md](setup.md)** - Complete hardware assembly and wiring guide
2. **Upload the code** - Use nano_compact.ino with Arduino IDE
3. **Follow calibration** - Automatic 6-second process on startup
4. **Test and tune** - Use troubleshooting section in setup.md

**For developers:**
- **[functions.md](functions.md)** - Detailed API reference for customization
- **Code modification** - All functions documented with parameters and behavior
- **Advanced tuning** - PID parameters and state machine customization

## 🔍 Troubleshooting

### **Common Issues**
- **Oscillation**: Reduce Kp value
- **Slow Response**: Increase Kd value
- **Intersection Misses**: Check sensor alignment and calibration
- **Recovery Failure**: Verify motor direction and speed settings

### **Status Indicators**
- **LED ON**: Normal line following
- **LED OFF**: Line lost or recovery mode
- **LED BLINKING**: Track ended
- **LED PATTERN**: Various calibration stages

## 🎮 Customization

The code is highly modular and allows for:
- Speed parameter adjustment
- PID tuning for different tracks
- Intersection behavior modification
- Recovery pattern customization
- Sensor threshold optimization

## 📊 Memory Usage
- **Flash Memory**: 17.5KB (57% of Arduino Nano capacity)
- **SRAM**: Optimized for minimal usage
- **EEPROM**: Not used (future expansion possible)

This system represents a competition-ready line-following robot with professional-grade features and reliability. The combination of intelligent algorithms, robust hardware integration, and comprehensive safety measures makes it suitable for both educational and competitive applications.

---

## 📋 Complete Documentation Index

| Document | Purpose | Content |
|----------|---------|---------|
| **[README.md](README.md)** | Overview & Features | System capabilities, specifications, and quick reference |
| **[functions.md](functions.md)** | Developer Reference | Complete function documentation and API reference |
| **[setup.md](setup.md)** | Setup & Calibration | Hardware assembly, wiring, calibration, and troubleshooting |

**Need help?** Start with [setup.md](setup.md) for complete step-by-step instructions!
