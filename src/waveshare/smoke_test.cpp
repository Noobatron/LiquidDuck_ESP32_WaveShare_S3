#include <Arduino.h>
#include "../hardware/display.h"
#include "../hardware/board.h"
#include "../hardware/imu.h"
#include "../waveshare/waveshare_touch.h"

lgfx::LGFX_Device& display = hardware::display();

WaveshareTouch touch;

void setup()
{
    Serial.begin(115200);
    delay(1000);

    Serial.println();
    Serial.println("==============================");
    Serial.println("LiquidDuck Waveshare Touchscreen Smoke Test");
    Serial.println("==============================");

    Serial.printf(
        "Chip: %s\n",
        ESP.getChipModel()
    );

    Serial.printf(
        "Flash: %lu bytes\n",
        (unsigned long)ESP.getFlashChipSize()
    );

    Serial.printf(
        "Free heap: %lu bytes\n",
        (unsigned long)ESP.getFreeHeap()
    );

    if (psramFound())
    {
        Serial.println("PASS: PSRAM detected");

        Serial.printf(
            "Total PSRAM: %lu bytes\n",
            (unsigned long)ESP.getPsramSize()
        );
    }
    else
    {
        Serial.println("FAIL: PSRAM not detected");
    }

    // Initialise the Waveshare LCD.
    Serial.println("Initialising display...");

    hardware::begin();
    hardware::display().setRotation(0);
    hardware::display().setBrightness(100);

    Serial.printf(
        "Display dimensions: %d x %d\n",
        display.width(),
        display.height()
    );

    // Draw a simple test screen.
    display.fillScreen(TFT_BLACK);

    display.drawCircle(120, 120, 110, TFT_WHITE);

    display.setTextSize(2);
    display.setTextColor(TFT_WHITE, TFT_BLACK);

    display.setCursor(60, 75);
    display.print("LiquidDuck");

    display.setCursor(66, 100);
    display.print("Waveshare");

    display.setTextColor(TFT_GREEN, TFT_BLACK);

    display.setCursor(60, 130);
    display.print("LCD ONLINE");

    // RGB colour validation.
    display.fillRect(70, 160, 30, 20, TFT_RED);
    display.fillRect(105, 160, 30, 20, TFT_GREEN);
    display.fillRect(140, 160, 30, 20, TFT_BLUE);

    Serial.println("Initialising IMU...");

    if (hardware::imu::init())
    {
        Serial.println("PASS: IMU initialised");
    }
    else
    {
        Serial.println("FAIL: IMU initialisation");
    }

    Serial.println("Display test pattern drawn");

    Serial.println("Initialising touchscreen...");

    touch.begin();

    Serial.println("Touch interrupt configured");
    Serial.println("Touch the screen to validate communication");

    Serial.println("SETUP COMPLETE");
    Serial.println("==============================");
}

void loop()
{
    static uint32_t touchReads = 0;
    static uint32_t touchErrors = 0;
    static uint32_t lastReport = 0;

    WaveshareTouch::TouchData data;

    auto result = touch.update(data);

    if (result == WaveshareTouch::ReadResult::Success)
    {
        touchReads++;

        Serial.printf(
            "TOUCH | X: %u | Y: %u | Points: %u | "
            "Event: %s (%u) | Gesture: %s (0x%02X)\n",

            data.x,
            data.y,
            data.points,

            WaveshareTouch::eventName(data.event),
            data.event,

            WaveshareTouch::gestureName(data.gesture),
            data.gesture
        );

        // Draw a marker at the raw touch coordinates.
        if (data.points > 0 &&
            data.x < display.width() &&
            data.y < display.height())
        {
            display.fillCircle(
                data.x,
                data.y,
                4,
                TFT_YELLOW
            );
        }
    }
    else if (result == WaveshareTouch::ReadResult::Error)
    {
        touchErrors++;

        Serial.println("WARNING: Touch I2C read failed");
    }

    // Continue testing the IMU once per second.
    if (millis() - lastReport >= 1000)
    {
        lastReport = millis();

        float ax = 0.0f;
        float ay = 0.0f;
        float az = 0.0f;

        hardware::imu::update();

        if (hardware::imu::getAccel(&ax, &ay, &az))
        {
            float magnitude = sqrtf(
                ax * ax +
                ay * ay +
                az * az
            );

            Serial.printf(
                "IMU | X: %+.3f | Y: %+.3f | "
                "Z: %+.3f | Magnitude: %.3f g\n",
                ax,
                ay,
                az,
                magnitude
            );
        }
                else
                {
                    auto& imuState = hardware::imu::state();

                    switch (imuState.lastStatus)
                    {
                        case hardware::imu::SampleStatus::ReadFailed:

                            Serial.println(
                                "IMU ERROR: Sensor data read failed"
                            );

                            break;

                        case hardware::imu::SampleStatus::Saturated:

                            Serial.printf(
                                "IMU ERROR: Saturated | "
                                "Raw X: %d | Raw Y: %d | Raw Z: %d\n",

                                imuState.device.getRawAccelX(),
                                imuState.device.getRawAccelY(),
                                imuState.device.getRawAccelZ()
                            );

                            break;

                        default:

                            Serial.println(
                                "IMU WARNING: Sample unavailable"
                            );

                            break;
                    }
                }

        float planarX = 0.0f;
        float planarY = 0.0f;

        if (hardware::imu::getPlanarAccel(
                &planarX,
                &planarY))
        {
            Serial.printf(
                "PLANAR IMU | X: %+.3f g | Y: %+.3f g\n",

                planarX,
                planarY
            );
        }
        else
        {
            Serial.println(
                "PLANAR IMU: Invalid sample"
            );
        }
        Serial.printf(
            "Heartbeat: %lu sec | IRQ: %lu | "
            "Touch reads: %lu | Errors: %lu | Heap: %lu\n",

            millis() / 1000UL,
            (unsigned long)touch.interruptCount(),
            (unsigned long)touchReads,
            (unsigned long)touchErrors,
            (unsigned long)ESP.getFreeHeap()
        );
    }

    delay(1);
}