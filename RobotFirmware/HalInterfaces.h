
#pragma once
#include <stdint.h>
#include <stddef.h>

enum class LogicVoltage : uint8_t {
    V3_3_ONLY,
    V5_0_ONLY,
    TOLERANT_3V3_5V
};

constexpr bool isVoltageSafe(LogicVoltage boardLogic, LogicVoltage deviceOutputLogic, bool hasLevelShifter) {
    if (hasLevelShifter) return true;
    if (boardLogic == LogicVoltage::V5_0_ONLY) {
        return true; // 5V MCU pins tolerate 3.3V and 5V inputs safely
    }
    if (boardLogic == LogicVoltage::V3_3_ONLY) {
        return (deviceOutputLogic == LogicVoltage::V3_3_ONLY ||
                deviceOutputLogic == LogicVoltage::TOLERANT_3V3_5V);
    }
    return false;
}

class IDigitalOut {
public:
    virtual void write(bool high) = 0;
    virtual ~IDigitalOut() = default;
};

class IDigitalIn {
public:
    virtual bool read() const = 0;
    virtual ~IDigitalIn() = default;
};

class IPwmOut {
public:
    // Normalized 8-bit duty cycle: 0 (0%) to 255 (100%)
    virtual void setDuty(uint8_t duty) = 0;
    virtual ~IPwmOut() = default;
};

class IAnalogIn {
public:
    // Returns scaled voltage in millivolts (0 to MAX_ADC_VOLTAGE_MV)
    virtual uint32_t readMillivolts() const = 0;
    virtual ~IAnalogIn() = default;
};

class IServoOut {
public:
    virtual void attach() = 0;
    virtual void writeAngle(uint8_t degrees) = 0;
    virtual ~IServoOut() = default;
};

class ITimeSource {
public:
    virtual uint32_t millis() const = 0;
    virtual uint32_t micros() const = 0;
    virtual ~ITimeSource() = default;
};

class IPulseReader {
public:
    // Triggers pulse and returns echo duration in microseconds (0 on timeout)
    virtual uint32_t measureEchoUs(uint32_t timeoutUs) = 0;
    virtual ~IPulseReader() = default;
};

// Safe No-Op Fallbacks when hardware is disabled due to voltage mismatch
class NoOpDigitalOut final : public IDigitalOut {
public:
    void write(bool) override {}
};

class NoOpPwmOut final : public IPwmOut {
public:
    void setDuty(uint8_t) override {}
};

class NoOpAnalogIn final : public IAnalogIn {
public:
    uint32_t readMillivolts() const override { return 0; }
};

class NoOpPulseReader final : public IPulseReader {
public:
    uint32_t measureEchoUs(uint32_t) override { return 0; }
};
