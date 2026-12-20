#include <Arduino.h>
#include "../hardware/display.h"
#include "../hardware/board.h"
#include "../hardware/imu.h"

lgfx::LGFX_Device& display = hardware::display();

void setup()
{
    Serial.begin(115200);
    delay(1000);

    Serial.println();
    Serial.println("==============================");
    Serial.println("LiquidDuck Waveshare IMU HAL Smoke Test");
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
    Serial.println("SETUP COMPLETE");
    Serial.println("==============================");
}

void loop()
{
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
            "Accel X: %+.3f g | "
            "Y: %+.3f g | "
            "Z: %+.3f g | "
            "Magnitude: %.3f g\n",
            ax,
            ay,
            az,
            magnitude
        );
    }
    else
    {
        Serial.println(
            "WARNING: No valid IMU sample"
        );
    }

    Serial.printf(
        "Heartbeat: %lu sec | Heap: %lu | PSRAM: %lu\n",
        millis() / 1000UL,
        (unsigned long)ESP.getFreeHeap(),
        (unsigned long)ESP.getFreePsram()
    );

    delay(1000);
}