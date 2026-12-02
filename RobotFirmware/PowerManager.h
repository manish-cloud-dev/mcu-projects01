#pragma once
#include <stdint.h>
#include "HalInterfaces.h"
#include "BatteryMonitor.h"

class IPowerListener {
public:
    virtual void onCriticalBatteryShutdown() = 0;
    virtual ~IPowerListener() = default;
};

// Manages BC547 + P-MOSFET High-Side Self-Power-Off Latch
class PowerManager {
    IDigitalOut& _powerHoldPin;
    BatteryMonitor& _battery;
    ITimeSource& _time;
    IPowerListener* _listener = nullptr;

    uint32_t _debounceMs;
    uint32_t _lowStartMs = 0;
    bool _lowDetected = false;
    bool _shuttingDown = false;

public:
    PowerManager(IDigitalOut& powerHoldPin,
                 BatteryMonitor& battery,
                 ITimeSource& time,
                 uint32_t debounceMs = 3000)
        : _powerHoldPin(powerHoldPin),
          _battery(battery),
          _time(time),
          _debounceMs(debounceMs) {}

    // Must be called immediately at boot to latch P-MOSFET gate ON
    void latchPowerOn() {
        _powerHoldPin.write(true);
    }

    void setListener(IPowerListener* listener) {
        _listener = listener;
    }

    void update() {
        if (_shuttingDown) return;

        uint32_t now = _time.millis();
        if (_battery.isLowBattery()) {
            if (!_lowDetected) {
                _lowDetected = true;
                _lowStartMs = now;
            } else if (now - _lowStartMs >= _debounceMs) {
                executeShutdown();
            }
        } else {
            _lowDetected = false;
        }
    }

    void executeShutdown() {
        _shuttingDown = true;
        if (_listener) {
            _listener->onCriticalBatteryShutdown();
        }
        // Pull POWER_HOLD LOW -> BC547 turns off -> P-MOSFET gate pulls up -> Battery disconnected
        _powerHoldPin.write(false);
    }
};
