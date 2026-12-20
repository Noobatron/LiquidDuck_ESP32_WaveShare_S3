#pragma once

#include <M5GFX.h>

#ifdef LIQUIDDUCK_WAVESHARE
    #include "../waveshare/waveshare_display.h"
#else
    #include <M5Cardputer.h>
#endif

namespace hardware
{
    inline lgfx::LGFX_Device& display()
    {
#ifdef LIQUIDDUCK_WAVESHARE

        static WaveshareDisplay instance;
        return instance;

#else

        return M5Cardputer.Display;

#endif
    }
}