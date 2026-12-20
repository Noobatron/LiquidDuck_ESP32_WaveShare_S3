
#pragma once

#include <M5GFX.h>
#include <lgfx/v1/panel/Panel_GC9A01.hpp>

class WaveshareDisplay : public lgfx::LGFX_Device
{
private:
    lgfx::Panel_GC9A01 _panel;
    lgfx::Bus_SPI _bus;
    lgfx::Light_PWM _light;

public:
    WaveshareDisplay()
    {
        // Configure the SPI communication bus.
        {
            auto cfg = _bus.config();

            cfg.spi_host = SPI2_HOST;
            cfg.spi_mode = 0;

            // Initial validated SPI frequency for hardware integration.
            cfg.freq_write = 80000000;
            cfg.freq_read = 10000000;

            cfg.spi_3wire = true;
            cfg.use_lock = true;
            cfg.dma_channel = SPI_DMA_CH_AUTO;

            cfg.pin_sclk = 10;
            cfg.pin_mosi = 11;
            cfg.pin_miso = 12;
            cfg.pin_dc = 8;

            _bus.config(cfg);
            _panel.setBus(&_bus);
        }

        // Configure the GC9A01 display controller.
        {
            auto cfg = _panel.config();

            cfg.pin_cs = 9;
            cfg.pin_rst = 14;
            cfg.pin_busy = -1;

            cfg.memory_width = 240;
            cfg.memory_height = 240;

            cfg.panel_width = 240;
            cfg.panel_height = 240;

            cfg.offset_x = 0;
            cfg.offset_y = 0;
            cfg.offset_rotation = 0;

            cfg.readable = false;
            cfg.invert = true;
            cfg.rgb_order = false;
            cfg.dlen_16bit = false;
            cfg.bus_shared = false;

            _panel.config(cfg);
        }

        // Configure PWM backlight control.
        {
            auto cfg = _light.config();

            cfg.pin_bl = 2;
            cfg.invert = false;
            cfg.freq = 12000;
            cfg.pwm_channel = 0;

            _light.config(cfg);
            _panel.setLight(&_light);
        }

        setPanel(&_panel);
    }
};
