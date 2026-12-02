#pragma once
#include <stdint.h>
#include "HalInterfaces.h"
#include "PIDController.h"

class IDistanceSensor {
public:
    virtual uint16_t readDistanceCm() = 0;
    virtual ~IDistanceSensor() = default;
};

class HCSR04Sensor final : public IDistanceSensor {
public:
    static constexpr LogicVoltage DEVICE_LOGIC = LogicVoltage::V5_0_ONLY;
    static constexpr uint32_t MAX_ECHO_TIMEOUT_US = 25000; // ~430cm max range
    static constexpr uint16_t NO_OBSTACLE_CM = 400;

private:
    IPulseReader& _pulseReader;
    bool _enabled;

public:
    HCSR04Sensor(IPulseReader& pulseReader, bool enabled = true)
        : _pulseReader(pulseReader), _enabled(enabled) {}

    uint16_t readDistanceCm() override {
        if (!_enabled) return NO_OBSTACLE_CM;
        uint32_t us = _pulseReader.measureEchoUs(MAX_ECHO_TIMEOUT_US);
        if (us == 0) return NO_OBSTACLE_CM;
        return static_cast<uint16_t>(us / 58UL);
    }
};

class ScannerTurret {
    IServoOut& _servo;
    IDistanceSensor& _sensor;

public:
    static constexpr uint8_t ANGLE_LEFT = 155;
    static constexpr uint8_t ANGLE_CENTER = 90;
    static constexpr uint8_t ANGLE_RIGHT = 25;

    ScannerTurret(IServoOut& servo, IDistanceSensor& sensor)
        : _servo(servo), _sensor(sensor) {}

    void init() {
        _servo.attach();
        lookCenter();
    }

    void lookLeft() { _servo.writeAngle(ANGLE_LEFT); }
    void lookCenter() { _servo.writeAngle(ANGLE_CENTER); }
    void lookRight() { _servo.writeAngle(ANGLE_RIGHT); }
    uint16_t scanDistanceCm() { return _sensor.readDistanceCm(); }
};

class ObstacleAvoidance {
public:
    enum class State : uint8_t {
        IDLE,
        DRIVING,
        LOOK_LEFT,
        LOOK_RIGHT,
        TURNING
    };

private:
    ScannerTurret& _turret;
    DifferentialChassis& _chassis;
    StraightDrivePilot& _pilot;
    ITimeSource& _time;

    State _state = State::IDLE;
    uint32_t _stateEnterMs = 0;
    uint32_t _lastPingMs = 0;

    uint16_t _leftClearanceCm = 0;
    uint16_t _rightClearanceCm = 0;
    bool _turnLeft = true;

    static constexpr uint16_t OBSTACLE_THRESHOLD_CM = 28;
    static constexpr uint32_t PING_INTERVAL_MS = 60;
    static constexpr uint32_t SERVO_SETTLE_MS = 280;
    static constexpr uint32_t TURN_DURATION_MS = 380;
    static constexpr uint8_t CRUISE_SPEED = 165;
    static constexpr uint8_t TURN_SPEED = 175;

    void transitionTo(State next) {
        _state = next;
        _stateEnterMs = _time.millis();
    }

public:
    ObstacleAvoidance(ScannerTurret& turret,
                      DifferentialChassis& chassis,
                      StraightDrivePilot& pilot,
                      ITimeSource& time)
        : _turret(turret), _chassis(chassis), _pilot(pilot), _time(time) {}

    void start() {
        _turret.lookCenter();
        _pilot.engage(CRUISE_SPEED);
        transitionTo(State::DRIVING);
    }

    void stop() {
        _pilot.disengage();
        _chassis.stop();
        _turret.lookCenter();
        transitionTo(State::IDLE);
    }

    bool isRunning() const { return _state != State::IDLE; }

    void update() {
        if (_state == State::IDLE) return;

        uint32_t now = _time.millis();
        uint32_t elapsed = now - _stateEnterMs;

        switch (_state) {
            case State::DRIVING:
                _pilot.update();
                if (now - _lastPingMs >= PING_INTERVAL_MS) {
                    _lastPingMs = now;
                    uint16_t dist = _turret.scanDistanceCm();
                    if (dist <= OBSTACLE_THRESHOLD_CM) {
                        _pilot.disengage();
                        _chassis.stop();
                        _turret.lookLeft();
                        transitionTo(State::LOOK_LEFT);
                    }
                }
                break;

            case State::LOOK_LEFT:
                if (elapsed >= SERVO_SETTLE_MS) {
                    _leftClearanceCm = _turret.scanDistanceCm();
                    _turret.lookRight();
                    transitionTo(State::LOOK_RIGHT);
                }
                break;

            case State::LOOK_RIGHT:
                if (elapsed >= SERVO_SETTLE_MS) {
                    _rightClearanceCm = _turret.scanDistanceCm();
                    _turret.lookCenter();
                    _turnLeft = (_leftClearanceCm >= _rightClearanceCm);
                    if (_turnLeft) {
                        _chassis.leftTurn(TURN_SPEED);
                    } else {
                        _chassis.rightTurn(TURN_SPEED);
                    }
                    transitionTo(State::TURNING);
                }
                break;

            case State::TURNING:
                if (elapsed >= TURN_DURATION_MS) {
                    _chassis.stop();
                    _pilot.engage(CRUISE_SPEED);
                    transitionTo(State::DRIVING);
                }
                break;

            case State::IDLE:
                break;
        }
    }
};
