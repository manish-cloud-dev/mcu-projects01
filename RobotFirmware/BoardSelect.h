#pragma once

#if defined(ARDUINO_AVR_UNO)
    #include "boards/Board_Uno.h"
#elif defined(ARDUINO_ARCH_RP2040)
    #include "boards/Board_Pico.h"
#elif defined(ESP32)
    #include "boards/Board_ESP32.h"
#else
    #error "Unsupported MCU architecture. Supported: AVR Uno, RP2040 Pico, ESP32."
#endif
