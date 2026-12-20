#pragma once

#include <Arduino.h>

#ifdef LIQUIDDUCK_WAVESHARE
    #include "../waveshare/waveshare_imu.h"
#else
    #include <M5Cardputer.h>
#endif

namespace hardware
{
namespace imu
{

#ifdef LIQUIDDUCK_WAVESHARE

    struct IMUState
    {
        WaveshareIMU device;
        bool sampleValid = false;
    };

    inline IMUState& state()
    {
        static IMUState instance;
        return instance;
    }

    inline bool isSaturated(int16_t value)
    {
        return value == INT16_MIN ||
               value == INT16_MAX;
    }

#endif

    // Initialise the IMU.
    inline bool init()
    {
#ifdef LIQUIDDUCK_WAVESHARE

        state().sampleValid = false;

        // Initialise the Waveshare I2C bus.
        if (!Wire.begin(6, 7, 100000))
        {
            return false;
        }

        // Identify and configure the QMI8658.
        return state().device.begin();

#else

        return M5.Imu.init();

#endif
    }

    // Check whether the IMU has been initialised.
    inline bool isEnabled()
    {
#ifdef LIQUIDDUCK_WAVESHARE

        return state().device.isInitialised();

#else

        return M5.Imu.isEnabled();

#endif
    }

    // Read the latest sensor measurements.
    inline bool update()
    {
#ifdef LIQUIDDUCK_WAVESHARE

        auto& imuState = state();

        imuState.sampleValid = false;

        if (!imuState.device.update())
        {
            return false;
        }

        // Reject accelerometer readings at the
        // sensor's numerical limits.
        if (isSaturated(imuState.device.getRawAccelX()) ||
            isSaturated(imuState.device.getRawAccelY()) ||
            isSaturated(imuState.device.getRawAccelZ()))
        {
            return false;
        }

        imuState.sampleValid = true;

        return true;

#else

        return static_cast<bool>(M5.Imu.update());

#endif
    }

    // Retrieve the latest acceleration measurements in g.
    inline bool getAccel(float* x, float* y, float* z)
    {
        if (x == nullptr ||
            y == nullptr ||
            z == nullptr)
        {
            return false;
        }

#ifdef LIQUIDDUCK_WAVESHARE

        auto& imuState = state();

        if (!imuState.sampleValid)
        {
            *x = 0.0f;
            *y = 0.0f;
            *z = 0.0f;

            return false;
        }

        *x = imuState.device.getAccelX();
        *y = imuState.device.getAccelY();
        *z = imuState.device.getAccelZ();

        return true;

#else

        return M5.Imu.getAccel(x, y, z);

#endif
    }

}
}