#pragma once
#include <Arduino.h>
#include <Servo.h>
#include "../HalInterfaces.h"

namespace BoardConfig {
    static constexpr const char* BOARD_NAME = "Raspberry Pi Pico (RP2040)";
    static constexpr LogicVoltage BOARD_VOLTAGE = LogicVoltage::V3_3_ONLY;
    static constexpr uint32_t MAX_ADC_VOLTAGE_MV = 3300;
    static constexpr uint16_t ADC_RESOLUTION = 4095;

    // Conflict-Free Pin Map (RP2040 GPIO)
    static constexpr uint8_t PIN_MOTOR_L_ENA = 2;   // PWM1A
    static constexpr uint8_t PIN_MOTOR_L_IN1 = 3;
    static constexpr uint8_t PIN_MOTOR_L_IN2 = 4;

    static constexpr uint8_t PIN_MOTOR_R_ENB = 6;   // PWM3A
    static constexpr uint8_t PIN_MOTOR_R_IN3 = 7;
    static constexpr uint8_t PIN_MOTOR_R_IN4 = 8;

    static constexpr uint8_t PIN_ENC_L_A = 10;      // GPIO Interrupt
    static constexpr uint8_t PIN_ENC_L_B = 11;
    static constexpr uint8_t PIN_ENC_R_A = 12;      // GPIO Interrupt
    static constexpr uint8_t PIN_ENC_R_B = 13;

    static constexpr uint8_t PIN_BT_TX = 0;         // UART0 TX (Serial1)
    static constexpr uint8_t PIN_BT_RX = 1;         // UART0 RX (Serial1)

    static constexpr uint8_t PIN_TURRET_SERVO = 15;
    static constexpr uint8_t PIN_US_TRIG = 16;
    static constexpr uint8_t PIN_US_ECHO = 17;      // Requires 5V->3.3V divider

    static constexpr uint8_t PIN_BAT_ADC = 26;      // ADC0
    static constexpr uint8_t PIN_CURR_ADC = 27;     // ADC1 (Requires 5V->3.3V divider)

    static constexpr uint8_t PIN_POWER_HOLD = 18;
    static constexpr uint8_t PIN_OVERCURRENT_LED = 19;

    static_assert(PIN_MOTOR_L_ENA != PIN_MOTOR_R_ENB, "PWM pin collision");
    static_assert(PIN_ENC_L_A != PIN_ENC_R_A, "Interrupt pin collision");
    static_assert(PIN_BAT_ADC >= 26 && PIN_BAT_ADC <= 28, "Invalid RP2040 ADC pin");
    static_assert(PIN_CURR_ADC >= 26 && PIN_CURR_ADC <= 28, "Invalid RP2040 ADC pin");

    struct WiringConfig {
        // Set true when external 1k/2k voltage dividers are wired on 5V sensor outputs
        static constexpr bool HAS_ECHO_DIVIDER = true;
        static constexpr bool HAS_ACS712_DIVIDER = true;
        static constexpr uint32_t BAT_R1_OHMS = 10000;
        static constexpr uint32_t BAT_R2_OHMS = 3300; // Scales 13.3V -> 3.3V
    };

    template <typename DeviceT, bool HasShifter>
    static constexpr bool verifyDeviceCompatibility() {
        return isVoltageSafe(BOARD_VOLTAGE, DeviceT::DEVICE_LOGIC, HasShifter);
    }
}

class PicoDigitalOut final : public IDigitalOut {
    uint8_t _pin;
public:
    explicit PicoDigitalOut(uint8_t pin) : _pin(pin) {}
    void begin() { pinMode(_pin, OUTPUT); digitalWrite(_pin, LOW); }
    void write(bool high) override { digitalWrite(_pin, high ? HIGH : LOW); }
};

class PicoDigitalIn final : public IDigitalIn {
    uint8_t _pin;
    bool _pullup;
public:
    PicoDigitalIn(uint8_t pin, bool pullup = false) : _pin(pin), _pullup(pullup) {}
    void begin() { pinMode(_pin, _pullup ? INPUT_PULLUP : INPUT); }
    bool read() const override { return digitalRead(_pin) == HIGH; }
};

class PicoPwmOut final : public IPwmOut {
    uint8_t _pin;
public:
    explicit PicoPwmOut(uint8_t pin) : _pin(pin) {}
    void begin() { pinMode(_pin, OUTPUT); analogWrite(_pin, 0); }
    void setDuty(uint8_t duty) override { analogWrite(_pin, duty); }
};

class PicoAnalogIn final : public IAnalogIn {
    uint8_t _pin;
public:
    explicit PicoAnalogIn(uint8_t pin) : _pin(pin) {}
    uint32_t readMillivolts() const override {
        uint32_t raw = analogRead(_pin);
        return (raw * BoardConfig::MAX_ADC_VOLTAGE_MV) / BoardConfig::ADC_RESOLUTION;
    }
};

class PicoServoOut final : public IServoOut {
    uint8_t _pin;
    Servo _servo;
public:
    explicit PicoServoOut(uint8_t pin) : _pin(pin) {}
    void attach() override { _servo.attach(_pin); }
    void writeAngle(uint8_t degrees) override { _servo.write(degrees); }
};

class PicoTimeSource final : public ITimeSource {
public:
    uint32_t millis() const override { return ::millis(); }
    uint32_t micros() const override { return ::micros(); }
};

class PicoPulseReader final : public IPulseReader {
    uint8_t _trigPin;
    uint8_t _echoPin;
public:
    PicoPulseReader(uint8_t trig, uint8_t echo) : _trigPin(trig), _echoPin(echo) {}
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
    PicoDigitalOut motorLIn1{BoardConfig::PIN_MOTOR_L_IN1};
    PicoDigitalOut motorLIn2{BoardConfig::PIN_MOTOR_L_IN2};
    PicoPwmOut motorLEna{BoardConfig::PIN_MOTOR_L_ENA};

    PicoDigitalOut motorRIn3{BoardConfig::PIN_MOTOR_R_IN3};
    PicoDigitalOut motorRIn4{BoardConfig::PIN_MOTOR_R_IN4};
    PicoPwmOut motorREnb{BoardConfig::PIN_MOTOR_R_ENB};

    PicoDigitalIn encLB{BoardConfig::PIN_ENC_L_B, true};
    PicoDigitalIn encRB{BoardConfig::PIN_ENC_R_B, true};

    PicoServoOut turretServo{BoardConfig::PIN_TURRET_SERVO};
    PicoPulseReader usPulse{BoardConfig::PIN_US_TRIG, BoardConfig::PIN_US_ECHO};

    PicoAnalogIn batAdc{BoardConfig::PIN_BAT_ADC};
    PicoAnalogIn currAdc{BoardConfig::PIN_CURR_ADC};

    PicoDigitalOut powerHold{BoardConfig::PIN_POWER_HOLD};
    PicoDigitalOut overcurrentLed{BoardConfig::PIN_OVERCURRENT_LED};

    PicoTimeSource time;

    void initPins() {
        analogReadResolution(12);
        analogWriteRange(255);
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
        Serial1.setTX(BoardConfig::PIN_BT_TX);
        Serial1.setRX(BoardConfig::PIN_BT_RX);
        Serial1.begin(baud);
        return Serial1;
    }

    template <typename IsrFn>
    void attachEncoderInterrupts(IsrFn leftIsr, IsrFn rightIsr) {
        attachInterrupt(digitalPinToInterrupt(BoardConfig::PIN_ENC_L_A), leftIsr, RISING);
        attachInterrupt(digitalPinToInterrupt(BoardConfig::PIN_ENC_R_A), rightIsr, RISING);
    }

    static inline void enterCritical() { noInterrupts(); }
    static inline void exitCritical() { interrupts(); }
};
