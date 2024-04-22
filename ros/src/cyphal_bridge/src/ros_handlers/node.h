#pragma once

#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "handlers.h"


class MainNode: public rclcpp::Node, public I_HMI {
private:
    std::unique_ptr<PowerServicesProvider> power_services;
    std::unique_ptr<ResetDriveProvider> reset_drive;
    std::unique_ptr<HMIHandler> hmi;
    std::unique_ptr<StandServiceProvider> stand_service;
    std::array<std::unique_ptr<WheelHandler>, 2> wheel_handlers;
public:
    MainNode(
        const std::shared_ptr<CyphalInterface> interface,
        std::shared_ptr<MotorService> motor_service
    ): Node("translator") {
        power_services = std::make_unique<PowerServicesProvider>(*this, interface);
        reset_drive = std::make_unique<ResetDriveProvider>(*this, motor_service);

        hmi = std::make_unique<HMIHandler>(*this, interface);

        wheel_handlers = {
            std::make_unique<WheelHandler>(*this, 2, motor_service),
            std::make_unique<WheelHandler>(*this, 4, motor_service, true)
        };

        stand_service = std::make_unique<StandServiceProvider>(*this, interface);
    }

    void send_beep(float duration, float frequency) override {
        hmi->send_beep(duration, frequency);
    }
    void send_color(uint8_t r, uint8_t g, uint8_t b) override {
        hmi->send_color(r, g, b);
    }
    void reset_color() override {
        hmi->reset_color();
    }
    void send_color(
        Interface interface,
        uint8_t r,
        uint8_t g,
        uint8_t b,
        float duration = 0,
        float frequency = 0
    ) {
        hmi->send_color(interface, r, g, b, duration, frequency);
    }
    void set_last_color(Interface interface, uint8_t r, uint8_t g, uint8_t b) override {
        hmi->set_last_color(interface, r, g, b);
    }
    void reset_color(Interface interface) override {
        hmi->reset_color(interface);
    }

    void zeroing_check(uint64_t tick) {
        for (auto&& handler: wheel_handlers) {
            handler->zeroing_check(tick);
        }
    }

    void call_reboot() {
        power_services->call_reboot();
    }
};
