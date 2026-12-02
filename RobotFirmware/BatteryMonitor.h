#pragma once
#include <stdint.h>
#include "HalInterfaces.h"

class BatteryMonitor {
public:
    static constexpr LogicVoltage DEVICE_LOGIC = LogicVoltage::V3_3_ONLY; // Scaled via divider

private:
    IAnalogIn& _adc;
    uint32_t _r1Ohms;
    uint32_t _r2Ohms;
    uint32_t _lowThresholdMv;

public:
    static constexpr bool isDividerSafe(uint32_t maxBatteryMv, uint32_t r1, uint32_t r2, uint32_t boardMaxAdcMv) {
        return (r1 + r2 > 0) && (((maxBatteryMv * r2) / (r1 + r2)) <= boardMaxAdcMv);
    }

    BatteryMonitor(IAnalogIn& adc, uint32_t r1Ohms, uint32_t r2Ohms, uint32_t lowThresholdMv)
        : _adc(adc), _r1Ohms(r1Ohms), _r2Ohms(r2Ohms), _lowThresholdMv(lowThresholdMv) {}

    uint32_t readBatteryMillivolts() const {
        uint32_t vAdc = _adc.readMillivolts();
        if (_r2Ohms == 0) return vAdc;
        // Vbat = Vadc * (R1 + R2) / R2
        return (vAdc * (_r1Ohms + _r2Ohms)) / _r2Ohms;
    }

    bool isLowBattery() const {
        return readBatteryMillivolts() <= _lowThresholdMv;
    }
};
