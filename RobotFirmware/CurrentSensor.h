#pragma once
#include <stdint.h>
#include "HalInterfaces.h"

class ICurrentSensor {
public:
    virtual void calibrateZero() = 0;
    virtual int32_t readCurrentMilliamps() const = 0;
    virtual ~ICurrentSensor() = default;
};

// ACS712 Hall-Effect Current Sensor (Default: ACS712-05B -> 185 mV/A at 5V)
class ACS712Sensor final : public ICurrentSensor {
public:
    static constexpr LogicVoltage DEVICE_LOGIC = LogicVoltage::V5_0_ONLY;

private:
    IAnalogIn& _adc;
    uint16_t _sensitivityMvPerAmp;
    uint8_t _dividerScalePercent; // 100 for direct 5V, 66 for 1k/2k divider on 3.3V MCU
    uint32_t _zeroOffsetMv = 2500;
    bool _enabled;

public:
    ACS712Sensor(IAnalogIn& adc,
                 uint16_t sensitivityMvPerAmp = 185,
                 uint8_t dividerScalePercent = 100,
                 bool enabled = true)
        : _adc(adc),
          _sensitivityMvPerAmp(sensitivityMvPerAmp),
          _dividerScalePercent(dividerScalePercent),
          _enabled(enabled) {}

    void calibrateZero() override {
        if (!_enabled) return;
        uint32_t sum = 0;
        constexpr uint8_t SAMPLES = 32;
        for (uint8_t i = 0; i < SAMPLES; ++i) {
            sum += _adc.readMillivolts();
        }
        _zeroOffsetMv = sum / SAMPLES;
    }

    int32_t readCurrentMilliamps() const override {
        if (!_enabled || _sensitivityMvPerAmp == 0) return 0;

        uint32_t sum = 0;
        constexpr uint8_t SAMPLES = 8;
        for (uint8_t i = 0; i < SAMPLES; ++i) {
            sum += _adc.readMillivolts();
        }
        int32_t avgMv = static_cast<int32_t>(sum / SAMPLES);
        int32_t deltaMv = avgMv - static_cast<int32_t>(_zeroOffsetMv);

        // Compensate sensitivity if external voltage divider attenuates ACS712 output
        int32_t effectiveSens = (static_cast<int32_t>(_sensitivityMvPerAmp) * _dividerScalePercent) / 100;
        if (effectiveSens <= 0) return 0;

        return (deltaMv * 1000L) / effectiveSens;
    }
};

class ICurrentListener {
public:
    virtual void onOverCurrentDetected(int32_t currentMa) = 0;
    virtual void onCurrentNormal() = 0;
    virtual ~ICurrentListener() = default;
};

class CurrentGuard {
    ICurrentSensor& _sensor;
    IDigitalOut& _warningLed;
    ITimeSource& _time;
    ICurrentListener* _listener = nullptr;

    int32_t _limitMa;
    uint32_t _debounceMs;
    uint32_t _spikeStartMs = 0;
    bool _inSpike = false;
    bool _tripped = false;

public:
    CurrentGuard(ICurrentSensor& sensor,
                 IDigitalOut& warningLed,
                 ITimeSource& time,
                 int32_t limitMa = 2500,
                 uint32_t debounceMs = 150)
        : _sensor(sensor),
          _warningLed(warningLed),
          _time(time),
          _limitMa(limitMa),
          _debounceMs(debounceMs) {}

    void setListener(ICurrentListener* listener) { _listener = listener; }

    void update() {
        int32_t ma = _sensor.readCurrentMilliamps();
        if (ma < 0) ma = -ma; // Absolute current magnitude

        uint32_t now = _time.millis();

        if (ma >= _limitMa) {
            if (!_inSpike) {
                _inSpike = true;
                _spikeStartMs = now;
            } else if (!_tripped && (now - _spikeStartMs >= _debounceMs)) {
                _tripped = true;
                _warningLed.write(true);
                if (_listener) _listener->onOverCurrentDetected(ma);
            }
        } else {
            _inSpike = false;
            if (_tripped) {
                _tripped = false;
                _warningLed.write(false);
                if (_listener) _listener->onCurrentNormal();
            }
        }
    }

    bool isTripped() const { return _tripped; }
};
