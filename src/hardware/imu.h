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

    enum class SampleStatus
    {
        NotReady,
        Valid,
        ReadFailed,
        Saturated
    };

    struct IMUState
    {
        WaveshareIMU device;
        bool sampleValid = false;
        SampleStatus lastStatus = SampleStatus::NotReady;
    };

    inline IMUState& state()
    {
        static IMUState instance;
        return instance;
    }

    inline bool isSaturated(int16_t value)
    {
        return value == INT16_MIN || value == INT16_MAX;
    }

#endif

    inline bool init()
    {
#ifdef LIQUIDDUCK_WAVESHARE
        state().sampleValid = false;
        state().lastStatus = SampleStatus::NotReady;

        if (!Wire.begin(6, 7, 100000))
        {
            return false;
        }

        return state().device.begin();
#else
        return M5.Imu.init();
#endif
    }

    inline bool isEnabled()
    {
#ifdef LIQUIDDUCK_WAVESHARE
        return state().device.isInitialised();
#else
        return M5.Imu.isEnabled();
#endif
    }

    // The return value describes validity of the full three-axis sample.
    inline bool update()
    {
#ifdef LIQUIDDUCK_WAVESHARE
        auto& imuState = state();
        imuState.sampleValid = false;

        if (!imuState.device.update())
        {
            imuState.lastStatus = SampleStatus::ReadFailed;
            return false;
        }

        if (isSaturated(imuState.device.getRawAccelX()) ||
            isSaturated(imuState.device.getRawAccelY()) ||
            isSaturated(imuState.device.getRawAccelZ()))
        {
            imuState.lastStatus = SampleStatus::Saturated;
            return false;
        }

        imuState.sampleValid = true;
        imuState.lastStatus = SampleStatus::Valid;
        return true;
#else
        return static_cast<bool>(M5.Imu.update());
#endif
    }

    // Require a valid sample on all three acceleration axes.
    inline bool getAccel(float* x, float* y, float* z)
    {
        if (x == nullptr || y == nullptr || z == nullptr)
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

    // Only for two-dimensional gravity. This can succeed after a
    // saturated Z reading, but never after a failed I2C read or a
    // saturated X/Y reading. It does not fabricate a Z measurement.
    inline bool getPlanarAccel(float* x, float* y)
    {
        if (x == nullptr || y == nullptr)
        {
            return false;
        }

#ifdef LIQUIDDUCK_WAVESHARE
        *x = 0.0f;
        *y = 0.0f;

        auto& imuState = state();

        if (imuState.lastStatus != SampleStatus::Valid &&
            imuState.lastStatus != SampleStatus::Saturated)
        {
            return false;
        }

        if (isSaturated(imuState.device.getRawAccelX()) ||
            isSaturated(imuState.device.getRawAccelY()))
        {
            return false;
        }

        *x = imuState.device.getAccelX();
        *y = imuState.device.getAccelY();
        return true;
#else
        float z = 0.0f;
        return getAccel(x, y, &z);
#endif
    }

} // namespace imu
} // namespace hardware
