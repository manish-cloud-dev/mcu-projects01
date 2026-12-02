#pragma once
#include <stdint.h>

// Zero-heap, 8-byte compile-time type-erased member delegate
class Action {
    using StubFn = void (*)(void*);

    void* _instance = nullptr;
    StubFn _stub = nullptr;

    template <typename T, void (T::*Method)()>
    static void methodStub(void* instance) {
        (static_cast<T*>(instance)->*Method)();
    }

public:
    constexpr Action() = default;

    template <typename T, void (T::*Method)()>
    static constexpr Action bind(T& instance) {
        Action a;
        a._instance = &instance;
        a._stub = &methodStub<T, Method>;
        return a;
    }

    void invoke() const {
        if (_stub && _instance) {
            _stub(_instance);
        }
    }

    explicit operator bool() const {
        return _stub != nullptr && _instance != nullptr;
    }
};
