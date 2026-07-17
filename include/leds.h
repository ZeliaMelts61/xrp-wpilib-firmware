#pragma once

#include "ws2812.pio.h"

#include <vector>
#include <cstdint>

namespace xrp {

struct Color {
    Color(uint8_t red, uint8_t green, uint8_t blue) : r(red), g(green), b(blue) {}
    uint8_t r;
    uint8_t g;
    uint8_t b;

    uint32_t ToGRB() const {
    return (static_cast<uint32_t>(g) << 16) |
            (static_cast<uint32_t>(r) << 8)  |
            static_cast<uint32_t>(b);
    }
};

class Leds {
public:
    Leds(uint pin) : m_pin(pin) {}
    Leds(uint pin, uint powerPin) : m_pin(pin), m_powerPin(powerPin) {}
    bool init();
    bool initialized();
    void update();
    void setLedBuffer(const std::vector<Color>& buffer);
    void turnOn();
    void turnOff();
    uint getLedPin();
    uint getPowerPin();

private:
    static void put_pixel(PIO pio, uint sm, uint32_t pixel_grb);
    static void put_buffer(PIO pio, uint sm, const std::vector<Color>& buffer);

    uint m_pin = null;
    uint m_powerPin = null;
    bool m_initialized = false;
    std::vector<Color> m_ledBuffer;

    int StateMachineIdx = -1;
    PIO PioInstance = nullptr;
    int offset = -1;

};

}