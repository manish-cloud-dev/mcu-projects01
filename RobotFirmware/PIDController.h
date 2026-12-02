#pragma once
#include <stdint.h>
#include "HalInterfaces.h"
#include "Motor.h"
#include "Encoder.h"

class DifferentialChassis {
    IMotorDriver& _left;
    IMotorDriver& _right;

public:
    DifferentialChassis(IMotorDriver& left, IMotorDriver& right)
        : _left(left), _right(right) {}

    void setWheelSpeeds(int16_t leftSpeed, int16_t rightSpeed) {
        _left.setSpeed(leftSpeed);
        _right.setSpeed(rightSpeed);
    }

    void forward(uint8_t speed) {
        setWheelSpeeds(speed, speed);
    }

    void backward(uint8_t speed) {
        int16_t rev = -static_cast<int16_t>(speed);
        setWheelSpeeds(rev, rev);
    }

    void leftTurn(uint8_t speed) {
        setWheelSpeeds(-static_cast<int16_t>(speed), speed);
    }

    void rightTurn(uint8_t speed) {
        setWheelSpeeds(speed, -static_cast<int16_t>(speed));
    }

    void stop() {
        _left.brake();
        _right.brake();
    }
};

class PIDController {
    float _kp;
    float _ki;
    float _kd;
    float _outMin;
    float _outMax;

    float _integral = 0.0f;
    float _prevError = 0.0f;

public:
    PIDController(float kp, float ki, float kd, float outMin = -120.0f, float outMax = 120.0f)
        : _kp(kp), _ki(ki), _kd(kd), _outMin(outMin), _outMax(outMax) {}

    void reset() {
        _integral = 0.0f;
        _prevError = 0.0f;
    }

    float compute(float setpoint, float measurement, float dtSec) {
        if (dtSec <= 0.0f) return 0.0f;

        float error = setpoint - measurement;
        _integral += error * dtSec;

        // Anti-windup clamping
        if (_integral > _outMax) _integral = _outMax;
        if (_integral < _outMin) _integral = _outMin;

        float derivative = (error - _prevError) / dtSec;
        _prevError = error;

        float output = (_kp * error) + (_ki * _integral) + (_kd * derivative);
        if (output > _outMax) output = _outMax;
        if (output < _outMin) output = _outMin;

        return output;
    }
};

// 50Hz (20ms) Closed-Loop Straight-Line Heading Equalizer
class StraightDrivePilot {
public:
    static constexpr uint32_t LOOP_PERIOD_MS = 20; // 50Hz

private:
    DifferentialChassis& _chassis;
    IEncoder& _leftEnc;
    IEncoder& _rightEnc;
    PIDController& _pid;
    ITimeSource& _time;

    uint32_t _lastTickMs = 0;
    int16_t _targetBaseSpeed = 0;
    bool _active = false;

public:
    StraightDrivePilot(DifferentialChassis& chassis,
                       IEncoder& leftEnc,
                       IEncoder& rightEnc,
                       PIDController& pid,
                       ITimeSource& time)
        : _chassis(chassis),
          _leftEnc(leftEnc),
          _rightEnc(rightEnc),
          _pid(pid),
          _time(time) {}

    void engage(int16_t baseSpeed) {
        _leftEnc.reset();
        _rightEnc.reset();
        _pid.reset();
        _targetBaseSpeed = baseSpeed;
        _lastTickMs = _time.millis();
        _active = true;
        _chassis.setWheelSpeeds(baseSpeed, baseSpeed);
    }

    void disengage() {
        _active = false;
        _targetBaseSpeed = 0;
    }

    bool isActive() const { return _active; }

    void update() {
        if (!_active) return;

        uint32_t now = _time.millis();
        uint32_t elapsed = now - _lastTickMs;
        if (elapsed < LOOP_PERIOD_MS) return;

        float dtSec = static_cast<float>(elapsed) / 1000.0f;
        _lastTickMs = now;

        // Error = LeftTicks - RightTicks; positive correction speeds up Right, slows Left
        float tickDiff = static_cast<float>(_leftEnc.getTicks() - _rightEnc.getTicks());
        int16_t correction = static_cast<int16_t>(_pid.compute(0.0f, tickDiff, dtSec));

        int16_t leftCmd = _targetBaseSpeed + correction;
        int16_t rightCmd = _targetBaseSpeed - correction;

        _chassis.setWheelSpeeds(leftCmd, rightCmd);
    }
};
