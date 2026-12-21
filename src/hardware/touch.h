#pragma once

#include <Arduino.h>

#ifdef LIQUIDDUCK_WAVESHARE
    #include "../waveshare/waveshare_touch.h"
#endif

namespace hardware
{
namespace touch
{

    struct DragSample
    {
        uint16_t fromX = 0;
        uint16_t fromY = 0;
        uint16_t toX = 0;
        uint16_t toY = 0;
        uint32_t elapsedMs = 0;
    };

#ifdef LIQUIDDUCK_WAVESHARE

    struct TouchState
    {
        WaveshareTouch device;
        bool initialised = false;
        bool down = false;
        bool pressed = false;
        bool dragAvailable = false;
        DragSample drag;

        // Software double-tap recognition.
        bool doubleTapped = false;
        bool tapEligible = false;
        bool tapWaiting = false;
        uint32_t pressStartedMs = 0;
        uint32_t lastTapMs = 0;
        uint16_t pressX = 0;
        uint16_t pressY = 0;
        uint16_t lastTapX = 0;
        uint16_t lastTapY = 0;

        // Long press is a one-frame event, once per observed contact.
        bool longPressed = false;
        bool longPressEligible = false;
        bool longPressFired = false;
        bool longPressBlocked = false;

        uint16_t x = 0;
        uint16_t y = 0;
        uint32_t lastContactMs = 0;
    };

    inline TouchState& state()
    {
        static TouchState instance;
        return instance;
    }

    inline void begin()
    {
        auto& s = state();

        if (s.initialised)
        {
            return;
        }

        // The IMU HAL has already initialised the shared Wire bus.
        s.device.begin();
        s.initialised = true;
        Serial.println("Touch HAL: interrupt configured");
    }

    constexpr uint32_t MAX_TAP_MS = 280;
    constexpr uint32_t DOUBLE_TAP_WINDOW_MS = 450;
    constexpr int32_t TAP_MOVEMENT_PX = 14;
    constexpr int32_t DOUBLE_TAP_DISTANCE_PX = 45;
    constexpr uint32_t LONG_PRESS_DURATION_MS = 750;
    constexpr int32_t LONG_PRESS_MOVEMENT_PX = 14;

    inline bool withinDistance(uint16_t x1, uint16_t y1,
                               uint16_t x2, uint16_t y2,
                               int32_t radius)
    {
        const int32_t dx = static_cast<int32_t>(x1) - x2;
        const int32_t dy = static_cast<int32_t>(y1) - y2;
        return dx*dx + dy*dy <= radius*radius;
    }

    inline bool isSwipeGesture(uint8_t gesture)
    {
        return gesture == WaveshareTouch::SWIPE_UP ||
               gesture == WaveshareTouch::SWIPE_DOWN ||
               gesture == WaveshareTouch::SWIPE_LEFT ||
               gesture == WaveshareTouch::SWIPE_RIGHT;
    }

    inline bool isNonTapGesture(uint8_t gesture)
    {
        return isSwipeGesture(gesture) ||
               gesture == WaveshareTouch::LONG_PRESS;
    }

    // Called once per application frame, before input actions.
    inline void update()
    {
        auto& s = state();
        s.pressed = false;
        s.dragAvailable = false;
        s.doubleTapped = false;
        s.longPressed = false;

        if (!s.initialised)
        {
            return;
        }

        const uint32_t now = millis();

        if (s.tapWaiting &&
            now - s.lastTapMs > DOUBLE_TAP_WINDOW_MS)
        {
            s.tapWaiting = false;
        }

        // A release packet can be missed when interrupts coalesce.
        constexpr uint32_t CONTACT_TIMEOUT_MS = 250;

        if (s.down &&
            now - s.lastContactMs >= CONTACT_TIMEOUT_MS)
        {
            s.down = false;
            s.tapEligible = false;
            s.tapWaiting = false;

            // Do not trigger a hold on stale contact data. A fresh DOWN
            // or an observed release is required to re-arm after timeout.
            s.longPressEligible = false;
            s.longPressBlocked = true;
        }

        WaveshareTouch::TouchData sample;

        if (s.device.update(sample) !=
            WaveshareTouch::ReadResult::Success)
        {
            return;
        }

        if (sample.points == 0 ||
            sample.event == WaveshareTouch::UP)
        {
            // Process a release only once, even if the controller
            // reports a second UP packet containing gesture metadata.
            if (s.down)
            {
                const bool shortTap =
                    s.tapEligible &&
                    now - s.pressStartedMs <= MAX_TAP_MS &&
                    !isNonTapGesture(sample.gesture);

                if (shortTap)
                {
                    if (s.tapWaiting &&
                        now - s.lastTapMs <= DOUBLE_TAP_WINDOW_MS &&
                        withinDistance(s.x, s.y, s.lastTapX, s.lastTapY,
                                       DOUBLE_TAP_DISTANCE_PX))
                    {
                        s.doubleTapped = true;
                        s.tapWaiting = false;
                        Serial.println("TOUCH DOUBLE TAP");
                    }
                    else
                    {
                        s.tapWaiting = true;
                        s.lastTapMs = now;
                        s.lastTapX = s.x;
                        s.lastTapY = s.y;
                    }
                }
                else
                {
                    s.tapWaiting = false;
                }
            }

            s.down = false;
            s.tapEligible = false;
            s.longPressEligible = false;
            s.longPressFired = false;
            s.longPressBlocked = false;
            return;
        }

        if (sample.event != WaveshareTouch::DOWN &&
            sample.event != WaveshareTouch::CONTACT)
        {
            return;
        }

        if (sample.x >= 240 || sample.y >= 240)
        {
            return;
        }

        // Never connect the end of one touch to the next touch.
        const bool newPress =
            !s.down || sample.event == WaveshareTouch::DOWN;

        if (newPress)
        {
            // Missing a release must not create a false double tap.
            if (s.down)
            {
                s.tapWaiting = false;
            }

            s.pressStartedMs = now;
            s.pressX = sample.x;
            s.pressY = sample.y;
            s.tapEligible = !isNonTapGesture(sample.gesture);

            if (sample.event == WaveshareTouch::DOWN)
            {
                s.longPressBlocked = false;
            }
            s.longPressEligible =
                !s.longPressBlocked && !isSwipeGesture(sample.gesture);
            s.longPressFired = false;
        }
        else if (!withinDistance(sample.x, sample.y, s.pressX, s.pressY,
                                 TAP_MOVEMENT_PX) ||
                 now - s.pressStartedMs > MAX_TAP_MS ||
                 isNonTapGesture(sample.gesture))
        {
            s.tapEligible = false;
            s.tapWaiting = false;
        }

        // Movement or a swipe cancels long-press recognition for the
        // remainder of this touch, even if the finger returns to its origin.
        if (!withinDistance(sample.x, sample.y, s.pressX, s.pressY,
                            LONG_PRESS_MOVEMENT_PX) ||
            isSwipeGesture(sample.gesture))
        {
            s.longPressEligible = false;
        }

        // Only trigger on a fresh, valid contact packet, never a timer
        // alone. A held finger must continue reporting contact.
        const uint32_t heldMs = now - s.pressStartedMs;
        if (s.longPressEligible && !s.longPressFired &&
            heldMs >= LONG_PRESS_DURATION_MS)
        {
            s.longPressed = true;
            s.longPressFired = true;
            s.tapEligible = false;
            s.tapWaiting = false;
            Serial.printf("TOUCH LONG PRESS | X: %u | Y: %u | Held: %lu ms\n",
                          (unsigned)sample.x, (unsigned)sample.y,
                          (unsigned long)heldMs);
        }

        if (!newPress && (sample.x != s.x || sample.y != s.y))
        {
            s.drag.fromX = s.x;
            s.drag.fromY = s.y;
            s.drag.toX = sample.x;
            s.drag.toY = sample.y;
            s.drag.elapsedMs = now - s.lastContactMs;
            s.dragAvailable = true;
        }

        s.x = sample.x;
        s.y = sample.y;
        s.lastContactMs = now;

        // A contact packet may be the first packet read at frame rate.
        // A fresh DOWN also recovers from a missed release.
        if (newPress)
        {
            s.pressed = true;
            Serial.printf("TOUCH PRESS | X: %u | Y: %u\n",
                          (unsigned)s.x, (unsigned)s.y);
        }

        s.down = true;
    }

    inline bool wasPressed()
    {
        return state().pressed;
    }

    inline bool isPressed()
    {
        return state().down;
    }

    inline bool wasDoubleTapped()
    {
        return state().doubleTapped;
    }

    // True only in the frame in which a stationary hold is recognised.
    inline bool wasLongPressed()
    {
        return state().longPressed;
    }

    // Coordinates are valid for the current frame's press only.
    inline bool getPressPosition(uint16_t& x, uint16_t& y)
    {
        const auto& s = state();

        if (!s.pressed)
        {
            return false;
        }

        x = s.x;
        y = s.y;
        return true;
    }

    // True only for fresh motion received in this application frame.
    inline bool getDragSample(DragSample& drag)
    {
        const auto& s = state();

        if (!s.dragAvailable)
        {
            return false;
        }

        drag = s.drag;
        return true;
    }

#else

    inline void begin() {}
    inline void update() {}
    inline bool wasPressed() { return false; }
    inline bool isPressed() { return false; }
    inline bool wasDoubleTapped() { return false; }
    inline bool wasLongPressed() { return false; }
    inline bool getPressPosition(uint16_t&, uint16_t&) { return false; }
    inline bool getDragSample(DragSample&) { return false; }

#endif

} // namespace touch
} // namespace hardware
