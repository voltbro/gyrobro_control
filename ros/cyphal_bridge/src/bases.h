#pragma once

class I_HMI {
public:
    enum class Interface: uint8_t {LED_1 = 0, LED_2 = 1};
    virtual void send_beep(float duration, float frequency) = 0;
    virtual void send_color(uint8_t r, uint8_t g, uint8_t b) = 0;
    virtual void reset_color() = 0;

    virtual void send_color(
        Interface hmi_interface,
        uint8_t r,
        uint8_t g,
        uint8_t b,
        float duration = 0,
        float frequency = 0
    ) = 0;
    virtual void set_last_color(Interface hmi_interface, uint8_t r, uint8_t g, uint8_t b) = 0;
    virtual void reset_color(Interface hmi_interface) = 0;
};
