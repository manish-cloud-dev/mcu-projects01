#pragma once
#include <Arduino.h>
#include <SoftwareSerial.h>
#include <Servo.h>
#include "../HalInterfaces.h"

namespace BoardConfig {
    static constexpr const char* BOARD_NAME = "Arduino Uno (ATmega328P)";
    static constexpr LogicVoltage BOARD_VOLTAGE = LogicVoltage::V5_0_ONLY;
    static constexpr uint32_t MAX_ADC_VOLTAGE_MV = 5000;
    static constexpr uint16_t ADC_RESOLUTION = 1023;

    // Conflict-Free Pin Map (Arduino Uno R3 - 19 Signals)
    static constexpr uint8_t PIN_MOTOR_L_ENA = 5;   // Timer0 PWM
    static constexpr uint8_t PIN_MOTOR_L_IN1 = 7;
    static constexpr uint8_t PIN_MOTOR_L_IN2 = 8;

    static constexpr uint8_t PIN_MOTOR_R_ENB = 6;   // Timer0 PWM
    static constexpr uint8_t PIN_MOTOR_R_IN3 = 4;
    static constexpr uint8_t PIN_MOTOR_R_IN4 = 11;  // Digital Out

    static constexpr uint8_t PIN_ENC_L_A = 2;       // INT0
    static constexpr uint8_t PIN_ENC_L_B = A2;      // Digital In
    static constexpr uint8_t PIN_ENC_R_A = 3;       // INT1
    static constexpr uint8_t PIN_ENC_R_B = A3;      // Digital In

    static constexpr uint8_t PIN_BT_RX = A0;        // SoftwareSerial RX
    static constexpr uint8_t PIN_BT_TX = A1;        // SoftwareSerial TX

    static constexpr uint8_t PIN_TURRET_SERVO = 12; // Servo Out
    static constexpr uint8_t PIN_US_TRIG = 13;      // Digital Out (blinks onboard LED on ping)
    static constexpr uint8_t PIN_US_ECHO = 9;       // Digital In

    static constexpr uint8_t PIN_BAT_ADC = A4;      // Analog In (Battery voltage divider)
    static constexpr uint8_t PIN_CURR_ADC = A5;     // Analog In (ACS712 current sensor)

    static constexpr uint8_t PIN_POWER_HOLD = 10;   // Digital Out
    static constexpr uint8_t PIN_OVERCURRENT_LED = 1; // D1 (TX) - Digital Out (Do not call Serial.begin())

    // Compile-time pin collision checks
    static_assert(PIN_MOTOR_L_ENA != PIN_MOTOR_R_ENB, "PWM pin collision");
    static_assert(PIN_ENC_L_A != PIN_ENC_R_A, "Interrupt pin collision");
    static_assert(PIN_POWER_HOLD != PIN_OVERCURRENT_LED, "Control pin collision");
    static_assert(PIN_US_TRIG != PIN_US_ECHO, "Ultrasonic pin collision");
    static_assert(PIN_BAT_ADC != PIN_CURR_ADC, "ADC pin collision");

    struct WiringConfig {
        static constexpr bool HAS_ECHO_DIVIDER = false;     // Native 5V tolerant
        static constexpr bool HAS_ACS712_DIVIDER = false;   // Native 5V tolerant
        static constexpr bool HAS_BT_RX_DIVIDER = true;     // HC-05 RX is 3.3V logic
        static constexpr uint32_t BAT_R1_OHMS = 10000;      // 10k top resistor (up to 15V)
        static constexpr uint32_t BAT_R2_OHMS = 5000;       // 5k bottom resistor
    };

    template <typename DeviceT, bool HasShifter>
    static constexpr bool verifyDeviceCompatibility() {
        return isVoltageSafe(BOARD_VOLTAGE, DeviceT::DEVICE_LOGIC, HasShifter);
    }
}

class ArduinoDigitalOut final : public IDigitalOut {
    uint8_t _pin;
public:
    explicit ArduinoDigitalOut(uint8_t pin) : _pin(pin) {}
    void begin() { pinMode(_pin, OUTPUT); digitalWrite(_pin, LOW); }
    void write(bool high) override { digitalWrite(_pin, high ? HIGH : LOW); }
};

class ArduinoDigitalIn final : public IDigitalIn {
    uint8_t _pin;
    bool _pullup;
public:
    ArduinoDigitalIn(uint8_t pin, bool pullup = false) : _pin(pin), _pullup(pullup) {}
    void begin() { pinMode(_pin, _pullup ? INPUT_PULLUP : INPUT); }
    bool read() const override { return digitalRead(_pin) == HIGH; }
};

class ArduinoPwmOut final : public IPwmOut {
    uint8_t _pin;
public:
    explicit ArduinoPwmOut(uint8_t pin) : _pin(pin) {}
    void begin() { pinMode(_pin, OUTPUT); analogWrite(_pin, 0); }
    void setDuty(uint8_t duty) override { analogWrite(_pin, duty); }
};

class ArduinoAnalogIn final : public IAnalogIn {
    uint8_t _pin;
public:
    explicit ArduinoAnalogIn(uint8_t pin) : _pin(pin) {}
    uint32_t readMillivolts() const override {
        uint32_t raw = analogRead(_pin);
        return (raw * BoardConfig::MAX_ADC_VOLTAGE_MV) / BoardConfig::ADC_RESOLUTION;
    }
};

class ArduinoServoOut final : public IServoOut {
    uint8_t _pin;
    Servo _servo;
public:
    explicit ArduinoServoOut(uint8_t pin) : _pin(pin) {}
    void attach() override { _servo.attach(_pin); }
    void writeAngle(uint8_t degrees) override { _servo.write(degrees); }
};

class ArduinoTimeSource final : public ITimeSource {
public:
    uint32_t millis() const override { return ::millis(); }
    uint32_t micros() const override { return ::micros(); }
};

class ArduinoPulseReader final : public IPulseReader {
    uint8_t _trigPin;
    uint8_t _echoPin;
public:
    ArduinoPulseReader(uint8_t trig, uint8_t echo) : _trigPin(trig), _echoPin(echo) {}
    void begin() {
        pinMode(_trigPin, OUTPUT);
        pinMode(_echoPin, INPUT);
        digitalWrite(_trigPin, LOW);
    }
    uint32_t measureEchoUs(uint32_t timeoutUs) override {
        digitalWrite(_trigPin, LOW);
        delayMicroseconds(2);
        digitalWrite(_trigPin, HIGH);
        delayMicroseconds(10);
        digitalWrite(_trigPin, LOW);
        return pulseIn(_echoPin, HIGH, timeoutUs);
    }
};

struct BoardHardware {
    ArduinoDigitalOut motorLIn1{BoardConfig::PIN_MOTOR_L_IN1};
    ArduinoDigitalOut motorLIn2{BoardConfig::PIN_MOTOR_L_IN2};
    ArduinoPwmOut motorLEna{BoardConfig::PIN_MOTOR_L_ENA};

    ArduinoDigitalOut motorRIn3{BoardConfig::PIN_MOTOR_R_IN3};
    ArduinoDigitalOut motorRIn4{BoardConfig::PIN_MOTOR_R_IN4};
    ArduinoPwmOut motorREnb{BoardConfig::PIN_MOTOR_R_ENB};

    ArduinoDigitalIn encLB{BoardConfig::PIN_ENC_L_B, true};
    ArduinoDigitalIn encRB{BoardConfig::PIN_ENC_R_B, true};

    ArduinoServoOut turretServo{BoardConfig::PIN_TURRET_SERVO};
    ArduinoPulseReader usPulse{BoardConfig::PIN_US_TRIG, BoardConfig::PIN_US_ECHO};

    ArduinoAnalogIn batAdc{BoardConfig::PIN_BAT_ADC};
    ArduinoAnalogIn currAdc{BoardConfig::PIN_CURR_ADC};

    ArduinoDigitalOut powerHold{BoardConfig::PIN_POWER_HOLD};
    ArduinoDigitalOut overcurrentLed{BoardConfig::PIN_OVERCURRENT_LED};

    SoftwareSerial btSerial{BoardConfig::PIN_BT_RX, BoardConfig::PIN_BT_TX};
    ArduinoTimeSource time;

    void initPins() {
        motorLIn1.begin(); motorLIn2.begin(); motorLEna.begin();
        motorRIn3.begin(); motorRIn4.begin(); motorREnb.begin();
        encLB.begin(); encRB.begin();
        usPulse.begin();
        powerHold.begin();
        overcurrentLed.begin();
        pinMode(BoardConfig::PIN_ENC_L_A, INPUT_PULLUP);
        pinMode(BoardConfig::PIN_ENC_R_A, INPUT_PULLUP);
    }

    Stream& initBluetooth(uint32_t baud) {
        btSerial.begin(baud);
        return btSerial;
    }

    template <typename IsrFn>
    void attachEncoderInterrupts(IsrFn leftIsr, IsrFn rightIsr) {
        attachInterrupt(digitalPinToInterrupt(BoardConfig::PIN_ENC_L_A), leftIsr, RISING);
        attachInterrupt(digitalPinToInterrupt(BoardConfig::PIN_ENC_R_A), rightIsr, RISING);
    }

    static inline void enterCritical() { noInterrupts(); }
    static inline void exitCritical() { interrupts(); }
};
