#pragma once

#include <Arduino.h>
#include "touch.h"

#ifndef LIQUIDDUCK_WAVESHARE
    #include <M5Cardputer.h>
#endif

namespace hardware
{

// ---------------------------------------------------------
// Input abstraction
// ---------------------------------------------------------

namespace input
{

    inline void begin()
    {
        hardware::touch::begin();
    }

#ifdef LIQUIDDUCK_WAVESHARE

    inline void update() { hardware::touch::update(); }
    inline bool keyboardPressed() { return false; }
    inline bool buttonAPressed() { return hardware::touch::wasPressed(); }
    inline bool buttonBPressed() { return false; }
    inline bool buttonBDown() { return false; }
    inline bool buttonBHeldFor(uint32_t) { return false; }
    inline bool buttonBReleased() { return false; }

#else

    inline void update()
    {
        M5.update();
    }

    inline bool keyboardPressed()
    {
        return M5Cardputer.Keyboard.isPressed();
    }

    inline bool buttonAPressed()
    {
        return M5.BtnA.wasPressed();
    }

    inline bool buttonBPressed()
    {
        return M5.BtnB.wasPressed();
    }

    inline bool buttonBDown()
    {
        return M5.BtnB.isPressed();
    }

    inline bool buttonBHeldFor(uint32_t duration)
    {
        return M5.BtnB.pressedFor(duration);
    }

    inline bool buttonBReleased()
    {
        return M5.BtnB.wasReleased();
    }

#endif

}

// ---------------------------------------------------------
// Audio abstraction
// ---------------------------------------------------------

namespace audio
{

#ifdef LIQUIDDUCK_WAVESHARE

    inline bool available() { return false; }
    inline void begin() {}
    inline void setVolume(uint8_t) {}

    inline void playRaw(
        const int16_t*,
        size_t,
        uint32_t,
        bool,
        uint32_t,
        int)
    {
    }

#else

    inline bool available() { return true; }

    inline void begin()
    {
        M5.Speaker.begin();
    }

    inline void setVolume(uint8_t volume)
    {
        M5.Speaker.setVolume(volume);
    }

    inline void playRaw(
        const int16_t* data,
        size_t length,
        uint32_t sampleRate,
        bool stereo,
        uint32_t repeat,
        int channel)
    {
        M5.Speaker.playRaw(
            data,
            length,
            sampleRate,
            stereo,
            repeat,
            channel
        );
    }

#endif

}

// ---------------------------------------------------------
// Power abstraction
// ---------------------------------------------------------

namespace power
{

#ifdef LIQUIDDUCK_WAVESHARE

    inline bool available() { return false; }
    inline int getBatteryLevel() { return -1; }
    inline bool isCharging() { return false; }

#else

    inline bool available() { return true; }

    inline int getBatteryLevel()
    {
        return M5.Power.getBatteryLevel();
    }

    inline bool isCharging()
    {
        return M5.Power.isCharging();
    }

#endif

}

// ---------------------------------------------------------
// Vibration abstraction
// ---------------------------------------------------------

namespace vibration
{

#ifdef LIQUIDDUCK_WAVESHARE

    inline bool available() { return false; }
    inline void begin(int, int, int, int) {}
    inline void write(int, uint8_t) {}

#else

    inline bool available() { return true; }

    inline void begin(
        int pin,
        int channel,
        int frequency,
        int resolution)
    {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);

        ledcSetup(channel, frequency, resolution);
        ledcAttachPin(pin, channel);
        ledcWrite(channel, 0);
    }

    inline void write(int channel, uint8_t duty)
    {
        ledcWrite(channel, duty);
    }

#endif

}

}
