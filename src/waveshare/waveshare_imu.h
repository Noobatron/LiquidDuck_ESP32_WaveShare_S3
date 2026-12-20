#pragma once

#include <Arduino.h>
#include <Wire.h>

class WaveshareIMU
{
public:

    // I2C configuration
    static constexpr uint8_t DEFAULT_ADDRESS = 0x6B;

    // Identification registers
    static constexpr uint8_t REG_WHO_AM_I = 0x00;
    static constexpr uint8_t REG_REVISION_ID = 0x01;

    // Configuration registers
    static constexpr uint8_t REG_CTRL1 = 0x02;
    static constexpr uint8_t REG_CTRL2 = 0x03;
    static constexpr uint8_t REG_CTRL3 = 0x04;
    static constexpr uint8_t REG_CTRL5 = 0x06;
    static constexpr uint8_t REG_CTRL7 = 0x08;

    // Sensor data registers
    static constexpr uint8_t REG_AX_L = 0x35;
    static constexpr uint8_t REG_GX_L = 0x3B;

    // Device identification
    static constexpr uint8_t EXPECTED_DEVICE_ID = 0x05;

    // Interface configuration
    static constexpr uint8_t INTERFACE_CONFIG = 0x60;

    // Accelerometer configuration
    static constexpr uint8_t ACC_RANGE_4G = 0x10;
    static constexpr uint8_t ACC_ODR_250HZ = 0x05;

    // Gyroscope configuration
    static constexpr uint8_t GYRO_RANGE_512DPS = 0x40;
    static constexpr uint8_t GYRO_ODR_250HZ = 0x05;

    // Sensor enable flags
    static constexpr uint8_t SENSOR_DISABLE_ALL = 0x00;
    static constexpr uint8_t SENSOR_ENABLE_ACC = 0x01;
    static constexpr uint8_t SENSOR_ENABLE_GYRO = 0x02;

    // Sensor sensitivity
    static constexpr float ACC_LSB_PER_G = 8192.0f;
    static constexpr float GYRO_LSB_PER_DPS = 64.0f;

    explicit WaveshareIMU(
        TwoWire& wire = Wire,
        uint8_t address = DEFAULT_ADDRESS
    )
        : _wire(wire),
          _address(address)
    {
    }

    bool isConnected()
    {
        _wire.beginTransmission(_address);

        return _wire.endTransmission() == 0;
    }

    bool readRegister(
        uint8_t reg,
        uint8_t& value
    )
    {
        return readRegisters(reg, &value, 1);
    }

    bool writeRegister(
        uint8_t reg,
        uint8_t value
    )
    {
        _wire.beginTransmission(_address);

        _wire.write(reg);
        _wire.write(value);

        return _wire.endTransmission() == 0;
    }

    bool readRegisters(
        uint8_t startRegister,
        uint8_t* buffer,
        uint8_t length
    )
    {
        if (buffer == nullptr || length == 0)
        {
            return false;
        }

        _wire.beginTransmission(_address);

        _wire.write(startRegister);

        if (_wire.endTransmission(false) != 0)
        {
            return false;
        }

        if (_wire.requestFrom(_address, length) != length)
        {
            while (_wire.available())
            {
                _wire.read();
            }

            return false;
        }

        for (uint8_t i = 0; i < length; i++)
        {
            buffer[i] = _wire.read();
        }

        return true;
    }

    bool readDeviceID(uint8_t& value)
    {
        return readRegister(REG_WHO_AM_I, value);
    }

    bool readRevisionID(uint8_t& value)
    {
        return readRegister(REG_REVISION_ID, value);
    }

    bool begin()
    {
        _initialised = false;

        uint8_t deviceID = 0;

        if (!readDeviceID(deviceID))
        {
            return false;
        }

        if (deviceID != EXPECTED_DEVICE_ID)
        {
            return false;
        }

        // Disable all sensors before configuration
        if (!writeRegister(
                REG_CTRL7,
                SENSOR_DISABLE_ALL))
        {
            return false;
        }

        delay(10);

        // Configure interface
        if (!writeRegister(
                REG_CTRL1,
                INTERFACE_CONFIG))
        {
            return false;
        }

        // Configure accelerometer
        if (!writeRegister(
                REG_CTRL2,
                ACC_RANGE_4G | ACC_ODR_250HZ))
        {
            return false;
        }

        // Configure gyroscope
        if (!writeRegister(
                REG_CTRL3,
                GYRO_RANGE_512DPS | GYRO_ODR_250HZ))
        {
            return false;
        }

        // Disable hardware filtering
        if (!writeRegister(REG_CTRL5, 0x00))
        {
            return false;
        }

        // Enable accelerometer and gyroscope
        if (!writeRegister(
                REG_CTRL7,
                SENSOR_ENABLE_ACC | SENSOR_ENABLE_GYRO))
        {
            return false;
        }

        delay(100);

        // Verify configuration
        uint8_t ctrl1 = 0;
        uint8_t ctrl2 = 0;
        uint8_t ctrl3 = 0;
        uint8_t ctrl5 = 0;
        uint8_t ctrl7 = 0;

        if (!readRegister(REG_CTRL1, ctrl1) ||
            !readRegister(REG_CTRL2, ctrl2) ||
            !readRegister(REG_CTRL3, ctrl3) ||
            !readRegister(REG_CTRL5, ctrl5) ||
            !readRegister(REG_CTRL7, ctrl7))
        {
            return false;
        }

        if (ctrl1 != INTERFACE_CONFIG ||
            ctrl2 != (ACC_RANGE_4G | ACC_ODR_250HZ) ||
            ctrl3 != (GYRO_RANGE_512DPS | GYRO_ODR_250HZ) ||
            ctrl5 != 0x00 ||
            ctrl7 != (SENSOR_ENABLE_ACC | SENSOR_ENABLE_GYRO))
        {
            return false;
        }

        _initialised = true;

        return true;
    }

    bool update()
    {
        if (!_initialised)
        {
            return false;
        }

        // Read all six axes in one transaction
        uint8_t data[12];

        if (!readRegisters(REG_AX_L, data, 12))
        {
            return false;
        }

        // Decode accelerometer measurements
        _rawAccelX = decodeInt16(data[0], data[1]);
        _rawAccelY = decodeInt16(data[2], data[3]);
        _rawAccelZ = decodeInt16(data[4], data[5]);

        // Decode gyroscope measurements
        _rawGyroX = decodeInt16(data[6], data[7]);
        _rawGyroY = decodeInt16(data[8], data[9]);
        _rawGyroZ = decodeInt16(data[10], data[11]);

        // Convert acceleration to g
        _accelX = _rawAccelX / ACC_LSB_PER_G;
        _accelY = _rawAccelY / ACC_LSB_PER_G;
        _accelZ = _rawAccelZ / ACC_LSB_PER_G;

        // Convert angular velocity to degrees/sec
        _gyroX = _rawGyroX / GYRO_LSB_PER_DPS;
        _gyroY = _rawGyroY / GYRO_LSB_PER_DPS;
        _gyroZ = _rawGyroZ / GYRO_LSB_PER_DPS;

        return true;
    }

    // Accelerometer getters

    float getAccelX() const
    {
        return _accelX;
    }

    float getAccelY() const
    {
        return _accelY;
    }

    float getAccelZ() const
    {
        return _accelZ;
    }

    int16_t getRawAccelX() const
    {
        return _rawAccelX;
    }

    int16_t getRawAccelY() const
    {
        return _rawAccelY;
    }

    int16_t getRawAccelZ() const
    {
        return _rawAccelZ;
    }

    // Gyroscope getters

    float getGyroX() const
    {
        return _gyroX;
    }

    float getGyroY() const
    {
        return _gyroY;
    }

    float getGyroZ() const
    {
        return _gyroZ;
    }

    int16_t getRawGyroX() const
    {
        return _rawGyroX;
    }

    int16_t getRawGyroY() const
    {
        return _rawGyroY;
    }

    int16_t getRawGyroZ() const
    {
        return _rawGyroZ;
    }

    bool isInitialised() const
    {
        return _initialised;
    }

private:

    static int16_t decodeInt16(
        uint8_t lowByte,
        uint8_t highByte
    )
    {
        return static_cast<int16_t>(
            (static_cast<uint16_t>(highByte) << 8)
            | lowByte
        );
    }

    TwoWire& _wire;

    uint8_t _address;

    bool _initialised = false;

    // Raw accelerometer measurements
    int16_t _rawAccelX = 0;
    int16_t _rawAccelY = 0;
    int16_t _rawAccelZ = 0;

    // Raw gyroscope measurements
    int16_t _rawGyroX = 0;
    int16_t _rawGyroY = 0;
    int16_t _rawGyroZ = 0;

    // Acceleration in g
    float _accelX = 0.0f;
    float _accelY = 0.0f;
    float _accelZ = 0.0f;

    // Angular velocity in degrees/sec
    float _gyroX = 0.0f;
    float _gyroY = 0.0f;
    float _gyroZ = 0.0f;
};