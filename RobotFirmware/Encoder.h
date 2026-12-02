#pragma once
#include <stdint.h>
#include "HalInterfaces.h"
#include "Motor.h"

class IEncoder {
public:
    virtual int32_t getTicks() const = 0;
    virtual void reset() = 0;
    virtual ~IEncoder() = default;
};

// 4-Pin Hardware Quadrature Encoder (VCC, GND, Channel A Interrupt, Channel B Direction)
template <typename CriticalSectionPolicy>
class QuadratureEncoder final : public IEncoder {
public:
    static constexpr LogicVoltage DEVICE_LOGIC = LogicVoltage::TOLERANT_3V3_5V;
    static constexpr uint32_t DEBOUNCE_US = 500;

private:
    IDigitalIn& _channelB;
    ITimeSource& _time;
    volatile int32_t _ticks = 0;
    volatile uint32_t _lastEdgeUs = 0;
    bool _reversePolarity;

public:
    QuadratureEncoder(IDigitalIn& channelB, ITimeSource& time, bool reversePolarity = false)
        : _channelB(channelB), _time(time), _reversePolarity(reversePolarity) {}

    // Called from hardware ISR on Channel A rising edge
    void onChannelARisingISR() {
        uint32_t now = _time.micros();
        if ((now - _lastEdgeUs) < DEBOUNCE_US) return;
        _lastEdgeUs = now;

        bool bHigh = _channelB.read();
        int8_t delta = bHigh ? -1 : 1;
        if (_reversePolarity) delta = -delta;
        _ticks += delta;
    }

    int32_t getTicks() const override {
        CriticalSectionPolicy::enterCritical();
        int32_t snapshot = _ticks;
        CriticalSectionPolicy::exitCritical();
        return snapshot;
    }

    void reset() override {
        CriticalSectionPolicy::enterCritical();
        _ticks = 0;
        CriticalSectionPolicy::exitCritical();
    }
};

// 4-Pin LM393 Optical Slot Encoder (VCC, GND, D0 Interrupt, A0 unused) paired with DirectionalMotor
template <typename CriticalSectionPolicy>
class WheelEncoder final : public IEncoder {
public:
    static constexpr LogicVoltage DEVICE_LOGIC = LogicVoltage::TOLERANT_3V3_5V;
    static constexpr uint32_t DEBOUNCE_US = 500;

private:
    const DirectionalMotor& _motor;
    ITimeSource& _time;
    volatile int32_t _ticks = 0;
    volatile uint32_t _lastEdgeUs = 0;

public:
    WheelEncoder(const DirectionalMotor& motor, ITimeSource& time)
        : _motor(motor), _time(time) {}

    void onPulseISR() {
        uint32_t now = _time.micros();
        if ((now - _lastEdgeUs) < DEBOUNCE_US) return;
        _lastEdgeUs = now;

        int8_t dir = _motor.getDirection();
        if (dir != 0) {
            _ticks += dir;
        }
    }

    int32_t getTicks() const override {
        CriticalSectionPolicy::enterCritical();
        int32_t snapshot = _ticks;
        CriticalSectionPolicy::exitCritical();
        return snapshot;
    }

    void reset() override {
        CriticalSectionPolicy::enterCritical();
        _ticks = 0;
        CriticalSectionPolicy::exitCritical();
    }
};
