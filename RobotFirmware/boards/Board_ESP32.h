#pragma once
#include <Arduino.h>
#include "../HalInterfaces.h"

namespace BoardConfig {
    static constexpr const char* BOARD_NAME = "ESP32 (Xtensa Dual-Core)";
    static constexpr LogicVoltage BOARD_VOLTAGE = LogicVoltage::V3_3_ONLY;
    static constexpr uint32_t MAX_ADC_VOLTAGE_MV = 3300;
    static constexpr uint16_t ADC_RESOLUTION = 4095;

    // Conflict-Free Pin Map (Avoiding Strapping Pins 0, 2, 12, 15 & Input-Only 34-39 for Outputs)
    static constexpr uint8_t PIN_MOTOR_L_ENA = 25;  // LEDC Ch 0
    static constexpr uint8_t PIN_MOTOR_L_IN1 = 26;
    static constexpr uint8_t PIN_MOTOR_L_IN2 = 27;

    static constexpr uint8_t PIN_MOTOR_R_ENB = 14;  // LEDC Ch 1
    static constexpr uint8_t PIN_MOTOR_R_IN3 = 32;
    static constexpr uint8_t PIN_MOTOR_R_IN4 = 33;

    static constexpr uint8_t PIN_ENC_L_A = 18;      // External Interrupt
    static constexpr uint8_t PIN_ENC_L_B = 19;
    static constexpr uint8_t PIN_ENC_R_A = 21;      // External Interrupt
    static constexpr uint8_t PIN_ENC_R_B = 22;

    static constexpr uint8_t PIN_BT_RX = 16;        // UART2 RX (Serial2)
    static constexpr uint8_t PIN_BT_TX = 17;        // UART2 TX (Serial2)

    static constexpr uint8_t PIN_TURRET_SERVO = 13; // LEDC Ch 2 (50Hz)
    static constexpr uint8_t PIN_US_TRIG = 23;
    static constexpr uint8_t PIN_US_ECHO = 36;      // Input-only VP (Requires 5V->3.3V divider)

    static constexpr uint8_t PIN_BAT_ADC = 34;      // ADC1_CH6 (Safe alongside Wi-Fi)
    static constexpr uint8_t PIN_CURR_ADC = 35;     // ADC1_CH7 (Requires 5V->3.3V divider)

    static constexpr uint8_t PIN_POWER_HOLD = 4;
    static constexpr uint8_t PIN_OVERCURRENT_LED = 5;

    static_assert(PIN_MOTOR_L_ENA != PIN_MOTOR_R_ENB, "PWM pin collision");
    static_assert(PIN_ENC_L_A != PIN_ENC_R_A, "Interrupt pin collision");
    static_assert(PIN_US_TRIG < 34, "Output assigned to input-only GPIO");

    struct WiringConfig {
        static constexpr bool HAS_ECHO_DIVIDER = true;
        static constexpr bool HAS_ACS712_DIVIDER = true;
        static constexpr uint32_t BAT_R1_OHMS = 10000;
        static constexpr uint32_t BAT_R2_OHMS = 3300;
    };

    template <typename DeviceT, bool HasShifter>
    static constexpr bool verifyDeviceCompatibility() {
        return isVoltageSafe(BOARD_VOLTAGE, DeviceT::DEVICE_LOGIC, HasShifter);
    }
}

class Esp32DigitalOut final : public IDigitalOut {
    uint8_t _pin;
public:
    explicit Esp32DigitalOut(uint8_t pin) : _pin(pin) {}
    void begin() { pinMode(_pin, OUTPUT); digitalWrite(_pin, LOW); }
    void write(bool high) override { digitalWrite(_pin, high ? HIGH : LOW); }
};

class Esp32DigitalIn final : public IDigitalIn {
    uint8_t _pin;
    bool _pullup;
public:
    Esp32DigitalIn(uint8_t pin, bool pullup = false) : _pin(pin), _pullup(pullup) {}
    void begin() { pinMode(_pin, _pullup ? INPUT_PULLUP : INPUT); }
    bool read() const override { return digitalRead(_pin) == HIGH; }
};

class Esp32PwmOut final : public IPwmOut {
    uint8_t _pin;
    uint8_t _channel;
public:
    Esp32PwmOut(uint8_t pin, uint8_t channel) : _pin(pin), _channel(channel) {}
    void begin() {
        ledcSetup(_channel, 20000, 8);
        ledcAttachPin(_pin, _channel);
        ledcWrite(_channel, 0);
    }
    void setDuty(uint8_t duty) override { ledcWrite(_channel, duty); }
};

class Esp32AnalogIn final : public IAnalogIn {
    uint8_t _pin;
public:
    explicit Esp32AnalogIn(uint8_t pin) : _pin(pin) {}
    uint32_t readMillivolts() const override {
        return analogReadMilliVolts(_pin);
    }
};

// Native LEDC 50Hz Servo Driver (eliminates external ServoESP32 library dependency)
class Esp32ServoOut final : public IServoOut {
    uint8_t _pin;
    uint8_t _channel;
public:
    Esp32ServoOut(uint8_t pin, uint8_t channel) : _pin(pin), _channel(channel) {}
    void attach() override {
        ledcSetup(_channel, 50, 16); // 50Hz, 16-bit timer (65536 ticks / 20000us)
        ledcAttachPin(_pin, _channel);
        writeAngle(90);
    }
    void writeAngle(uint8_t degrees) override {
        if (degrees > 180) degrees = 180;
        // Map 0..180 deg -> 544..2400 us
        uint32_t pulseUs = 544 + ((static_cast<uint32_t>(degrees) * 1856) / 180);
        uint32_t duty = (pulseUs * 65535UL) / 20000UL;
        ledcWrite(_channel, duty);
    }
};

class Esp32TimeSource final : public ITimeSource {
public:
    uint32_t millis() const override { return ::millis(); }
    uint32_t micros() const override { return ::micros(); }
};

class Esp32PulseReader final : public IPulseReader {
    uint8_t _trigPin;
    uint8_t _echoPin;
public:
    Esp32PulseReader(uint8_t trig, uint8_t echo) : _trigPin(trig), _echoPin(echo) {}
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
    Esp32DigitalOut motorLIn1{BoardConfig::PIN_MOTOR_L_IN1};
    Esp32DigitalOut motorLIn2{BoardConfig::PIN_MOTOR_L_IN2};
    Esp32PwmOut motorLEna{BoardConfig::PIN_MOTOR_L_ENA, 0};

    Esp32DigitalOut motorRIn3{BoardConfig::PIN_MOTOR_R_IN3};
    Esp32DigitalOut motorRIn4{BoardConfig::PIN_MOTOR_R_IN4};
    Esp32PwmOut motorREnb{BoardConfig::PIN_MOTOR_R_ENB, 1};

    Esp32DigitalIn encLB{BoardConfig::PIN_ENC_L_B, true};
    Esp32DigitalIn encRB{BoardConfig::PIN_ENC_R_B, true};

    Esp32ServoOut turretServo{BoardConfig::PIN_TURRET_SERVO, 2};
    Esp32PulseReader usPulse{BoardConfig::PIN_US_TRIG, BoardConfig::PIN_US_ECHO};

    Esp32AnalogIn batAdc{BoardConfig::PIN_BAT_ADC};
    Esp32AnalogIn currAdc{BoardConfig::PIN_CURR_ADC};

    Esp32DigitalOut powerHold{BoardConfig::PIN_POWER_HOLD};
    Esp32DigitalOut overcurrentLed{BoardConfig::PIN_OVERCURRENT_LED};

    Esp32TimeSource time;

    void initPins() {
        analogReadResolution(12);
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
        Serial2.begin(baud, SERIAL_8N1, BoardConfig::PIN_BT_RX, BoardConfig::PIN_BT_TX);
        return Serial2;
    }

    template <typename IsrFn>
    void attachEncoderInterrupts(IsrFn leftIsr, IsrFn rightIsr) {
        attachInterrupt(digitalPinToInterrupt(BoardConfig::PIN_ENC_L_A), leftIsr, RISING);
        attachInterrupt(digitalPinToInterrupt(BoardConfig::PIN_ENC_R_A), rightIsr, RISING);
    }

    static inline void enterCritical() { noInterrupts(); }
    static inline void exitCritical() { interrupts(); }
};
