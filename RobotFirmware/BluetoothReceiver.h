#pragma once
#include <Arduino.h>
#include <stdint.h>
#include "HalInterfaces.h"
#include "Action.h"

struct CommandBinding {
    char key;
    Action handler;
};

class CommandRouter {
    const CommandBinding* _table;
    size_t _count;

public:
    CommandRouter(const CommandBinding* table, size_t count)
        : _table(table), _count(count) {}

    bool dispatch(char cmd) const {
        for (size_t i = 0; i < _count; ++i) {
            if (_table[i].key == cmd) {
                _table[i].handler.invoke();
                return true;
            }
        }
        return false;
    }
};

class BluetoothReceiver {
    Stream& _stream;
    const CommandRouter& _router;
    ITimeSource& _time;
    Action _onTimeout;

    uint32_t _timeoutMs;
    uint32_t _lastRxMs = 0;
    bool _connected = false;

public:
    BluetoothReceiver(Stream& stream,
                      const CommandRouter& router,
                      ITimeSource& time,
                      Action onTimeout,
                      uint32_t timeoutMs = 500)
        : _stream(stream),
          _router(router),
          _time(time),
          _onTimeout(onTimeout),
          _timeoutMs(timeoutMs) {}

    void update() {
        uint32_t now = _time.millis();

        while (_stream.available() > 0) {
            int raw = _stream.read();
            if (raw < 0) break;
            char ch = static_cast<char>(raw);

            // Ignore line endings
            if (ch == '\r' || ch == '\n' || ch == ' ') continue;

            _lastRxMs = now;
            _connected = true;
            _router.dispatch(ch);
        }

        if (_connected && (now - _lastRxMs >= _timeoutMs)) {
            _connected = false;
            _onTimeout.invoke();
        }
    }

    void sendTelemetry(uint32_t batteryMv, int32_t currentMa) {
        _stream.print(F("BAT:"));
        _stream.print(batteryMv);
        _stream.print(F("mV,CUR:"));
        _stream.print(currentMa);
        _stream.println(F("mA"));
    }

    void sendAlert(const __FlashStringHelper* msg) {
        _stream.println(msg);
        _stream.flush();
    }
};
