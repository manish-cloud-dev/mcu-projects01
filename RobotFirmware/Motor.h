#pragma once
#include <stdint.h>
#include "HalInterfaces.h"

class IMotorDriver {
public:
    // Speed range: -255 (full reverse) to +255 (full forward)
    virtual void setSpeed(int16_t speed) = 0;
    virtual int16_t getSpeed() const = 0;
    virtual void brake() = 0;
    virtual ~IMotorDriver() = default;
};

class L298NMotor final : public IMotorDriver {
public:
    static constexpr LogicVoltage DEVICE_LOGIC = LogicVoltage::TOLERANT_3V3_5V;

private:
    IDigitalOut& _in1;
    IDigitalOut& _in2;
    IPwmOut& _ena;
    int16_t _currentSpeed = 0;
    bool _inverted;

public:
    L298NMotor(IDigitalOut& in1, IDigitalOut& in2, IPwmOut& ena, bool inverted = false)
        : _in1(in1), _in2(in2), _ena(ena), _inverted(inverted) {}

    void setSpeed(int16_t speed) override {
        if (speed > 255) speed = 255;
        if (speed < -255) speed = -255;
        _currentSpeed = speed;

        int16_t effective = _inverted ? -speed : speed;

        if (effective > 0) {
            _in1.write(true);
            _in2.write(false);
            _ena.setDuty(static_cast<uint8_t>(effective));
        } else if (effective < 0) {
            _in1.write(false);
            _in2.write(true);
            _ena.setDuty(static_cast<uint8_t>(-effective));
        } else {
            _in1.write(false);
            _in2.write(false);
            _ena.setDuty(0);
        }
    }

    int16_t getSpeed() const override {
        return _currentSpeed;
    }

    void brake() override {
        _currentSpeed = 0;
        _in1.write(true);
        _in2.write(true);
        _ena.setDuty(255);
    }
};

// Decorator providing signed direction state for single-channel IR encoders (LM393)
class DirectionalMotor final : public IMotorDriver {
    IMotorDriver& _wrapped;
    volatile int8_t _direction = 0; // +1 forward, -1 reverse, 0 stopped
public:
    explicit DirectionalMotor(IMotorDriver& motor) : _wrapped(motor) {}

    void setSpeed(int16_t speed) override {
        _wrapped.setSpeed(speed);
        if (speed > 0) _direction = 1;
        else if (speed < 0) _direction = -1;
        else _direction = 0;
    }

    int16_t getSpeed() const override { return _wrapped.getSpeed(); }

    void brake() override {
        _wrapped.brake();
        _direction = 0;
    }

    int8_t getDirection() const { return _direction; }
};
