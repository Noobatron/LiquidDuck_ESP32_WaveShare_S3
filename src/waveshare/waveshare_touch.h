#pragma once

#include <Arduino.h>
#include <Wire.h>

// CST816S register format and reset timing based on
// Waveshare's CST816S example (Felix Biego, MIT).

class WaveshareTouch
{
public:

    static constexpr uint8_t ADDRESS = 0x15;
    static constexpr uint8_t PIN_INT = 5;
    static constexpr uint8_t PIN_RST = 13;

    static constexpr uint8_t REG_TOUCH_DATA = 0x01;

    enum Gesture : uint8_t
    {
        NONE         = 0x00,
        SWIPE_UP     = 0x01,
        SWIPE_DOWN   = 0x02,
        SWIPE_LEFT   = 0x03,
        SWIPE_RIGHT  = 0x04,
        SINGLE_CLICK = 0x05,
        DOUBLE_CLICK = 0x0B,
        LONG_PRESS   = 0x0C
    };

    enum Event : uint8_t
    {
        DOWN    = 0,
        UP      = 1,
        CONTACT = 2
    };

    struct TouchData
    {
        uint8_t gesture = 0;
        uint8_t points = 0;
        uint8_t event = 0;

        uint16_t x = 0;
        uint16_t y = 0;
    };

    enum class ReadResult
    {
        NoEvent,
        Success,
        Error
    };

    explicit WaveshareTouch(TwoWire& wire = Wire)
        : _wire(wire)
    {
    }

    void begin()
    {
        // Wire is already initialised by our IMU HAL.

        pinMode(PIN_INT, INPUT);
        pinMode(PIN_RST, OUTPUT);

        // Hardware reset sequence.
        digitalWrite(PIN_RST, HIGH);
        delay(50);

        digitalWrite(PIN_RST, LOW);
        delay(5);

        digitalWrite(PIN_RST, HIGH);
        delay(50);

        attachInterruptArg(
            PIN_INT,
            handleInterrupt,
            this,
            RISING
        );
    }

    ReadResult update(TouchData& touch)
    {
        bool pending;

        // Safely retrieve and clear the interrupt flag.
        portENTER_CRITICAL(&_mux);

        pending = _eventPending;
        _eventPending = false;

        portEXIT_CRITICAL(&_mux);

        if (!pending)
        {
            return ReadResult::NoEvent;
        }

        constexpr uint8_t packetLength = 6;
        uint8_t packet[packetLength] = {};

        // Select the touch data register.
        _wire.beginTransmission(ADDRESS);
        _wire.write(REG_TOUCH_DATA);

        if (_wire.endTransmission(true) != 0)
        {
            return ReadResult::Error;
        }

        // Read the complete six-byte touch packet.
        if (_wire.requestFrom(ADDRESS, packetLength)
            != packetLength)
        {
            while (_wire.available())
            {
                _wire.read();
            }

            return ReadResult::Error;
        }

        for (uint8_t i = 0; i < packetLength; i++)
        {
            packet[i] = _wire.read();
        }

        // Decode the touch packet.
        touch.gesture = packet[0];
        touch.points = packet[1];

        touch.event = packet[2] >> 6;

        touch.x =
            ((packet[2] & 0x0F) << 8) |
            packet[3];

        touch.y =
            ((packet[4] & 0x0F) << 8) |
            packet[5];

        return ReadResult::Success;
    }

    uint32_t interruptCount()
    {
        portENTER_CRITICAL(&_mux);

        uint32_t count = _interruptCount;

        portEXIT_CRITICAL(&_mux);

        return count;
    }

    static const char* gestureName(uint8_t gesture)
    {
        switch (gesture)
        {
            case NONE:         return "NONE";
            case SWIPE_UP:     return "SWIPE UP";
            case SWIPE_DOWN:   return "SWIPE DOWN";
            case SWIPE_LEFT:   return "SWIPE LEFT";
            case SWIPE_RIGHT:  return "SWIPE RIGHT";
            case SINGLE_CLICK: return "SINGLE CLICK";
            case DOUBLE_CLICK: return "DOUBLE CLICK";
            case LONG_PRESS:   return "LONG PRESS";

            default:           return "UNKNOWN";
        }
    }

    static const char* eventName(uint8_t event)
    {
        switch (event)
        {
            case DOWN:    return "DOWN";
            case UP:      return "UP";
            case CONTACT: return "CONTACT";

            default:      return "UNKNOWN";
        }
    }

private:

    static void IRAM_ATTR handleInterrupt(void* argument)
    {
        auto* self =
            static_cast<WaveshareTouch*>(argument);

        portENTER_CRITICAL_ISR(&self->_mux);

        self->_eventPending = true;
        self->_interruptCount++;

        portEXIT_CRITICAL_ISR(&self->_mux);
    }

    TwoWire& _wire;

    portMUX_TYPE _mux = portMUX_INITIALIZER_UNLOCKED;

    volatile bool _eventPending = false;
    volatile uint32_t _interruptCount = 0;
};