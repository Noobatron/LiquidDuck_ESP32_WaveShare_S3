#pragma once

#include <Arduino.h>
#include "display.h"

namespace hardware
{
    inline void begin()
    {
#ifdef LIQUIDDUCK_WAVESHARE

        // Initialise the Waveshare LCD.
        display().init();

#else

        // Preserve original StickS3 GPIO initialisation.
        const int pins[] = {0, 1, 7, 8};

        for (int pin : pins)
        {
            pinMode(pin, OUTPUT);
            digitalWrite(pin, LOW);
        }

        // Initialise M5Stack hardware.
        auto cfg = M5.config();
        M5Cardputer.begin(cfg, true);

#endif
    }
}