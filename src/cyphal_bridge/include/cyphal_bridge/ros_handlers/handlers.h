#pragma once

#include <string>
#include <iostream>
#include <algorithm>
#include <functional>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>

#include <cyphal/subscriptions/subscription.h>
#include <libcanard/canard.h>

#include <cyphal_bridge/msg/hmi_beeper.hpp>
#include <cyphal_bridge/msg/hmi_led.hpp>
#include <cyphal_bridge/srv/reset_drive.hpp>
#include <cyphal_bridge/srv/power_reset.hpp>
#include <cyphal_bridge/srv/stand.hpp>

#include "cyphal_bridge/cyphal_subscriptions/subscriptions.h"
#include "cyphal_bridge/consts.h"
#include "cyphal_bridge/bases.h"

using namespace std::placeholders;

rclcpp::Logger get_logger_with_name(const rclcpp::Node* node, const std::string& in);

template <typename T>
class ROSHandler {
private:
    typename rclcpp::Subscription<T>::SharedPtr subscription;
public:
    rclcpp::Logger logger;

    ROSHandler(rclcpp::Node* node, const std::string& topic, size_t queue_size):
        logger(get_logger_with_name(node, topic)) {
        subscription = node->create_subscription<T>(topic, queue_size, std::bind(&ROSHandler::callback, this, _1));
        RCLCPP_INFO(logger, "Subscribed to topic <%s>", topic.c_str());
    }
    ROSHandler(rclcpp::Node* node, const std::string& topic): ROSHandler(node, topic, 10) {}
    virtual void callback(typename T::ConstSharedPtr) = 0;
};

class WheelCommandHandler : public ROSHandler<std_msgs::msg::Float64> {
friend class WheelHandler;
private:
    rclcpp::Clock& clock;

    const std::function<void(float)> sender;
    const bool is_inverted;
    bool is_zeroed = false;
    uint64_t last_update = 0;
public:
    void callback(std_msgs::msg::Float64::ConstSharedPtr msg) override;

    WheelCommandHandler(
        rclcpp::Node* node,
        const std::string& topic,
        std::function<void(double)> sender
    ) : WheelCommandHandler(node, topic, sender, false) {};
    WheelCommandHandler(
        rclcpp::Node* node,
        const std::string& topic,
        std::function<void(double)> sender,
        bool is_inverted
    ) : ROSHandler(node, topic),
        sender(sender),
        is_inverted(is_inverted),
        clock(*node->get_clock()) {
    };
};

class WheelHandler {
private:
    rclcpp::Logger logger;

    const CanardNodeID target_id;
    const std::shared_ptr<MotorService> motor_service;
    static const uint32_t ZEROING_MILLIS = 350;

    WheelCommandHandler voltage_handler;
    WheelCommandHandler torque_handler;
public:
    void zeroing_check(uint64_t current_time);
    WheelHandler(
        rclcpp::Node* node,
        CanardNodeID target_id,
        const std::shared_ptr<MotorService> motor_service
    ) : WheelHandler(node, target_id, motor_service, false) {};
    WheelHandler(
        rclcpp::Node* node,
        CanardNodeID target_id,
        const std::shared_ptr<MotorService> motor_service,
        bool is_inverted
    );
};

class HMIHandler : public ROSHandler<cyphal_bridge::msg::HMIBeeper>, public ROSHandler<cyphal_bridge::msg::HMILed>, public I_HMI {
private:
    const std::shared_ptr<CyphalInterface> interface;

    std::map<Interface, std::array<uint8_t, 3>> last_colors;
public:

    HMIHandler(
        rclcpp::Node* node,
        const std::shared_ptr<CyphalInterface> interface
    ) : ROSHandler<cyphal_bridge::msg::HMIBeeper>(node, "/hmi/beeper"),
        ROSHandler<cyphal_bridge::msg::HMILed>(node, "/hmi/led"),
        interface(interface) {}
    void send_beep(float duration, float frequency) override;
    void send_color(uint8_t r, uint8_t g, uint8_t b) override;
    void reset_color() override;

    void send_color(
        Interface hmi_interface,
        uint8_t r,
        uint8_t g,
        uint8_t b,
        float duration = 0,
        float frequency = 0
    ) override;
    void set_last_color(Interface hmi_interface, uint8_t r, uint8_t g, uint8_t b) override;
    void reset_color(Interface hmi_interface) override;

    void callback(cyphal_bridge::msg::HMIBeeper::ConstSharedPtr msg) override;
    void callback(cyphal_bridge::msg::HMILed::ConstSharedPtr msg) override;
    ~HMIHandler();
};

template <typename T>
class ServiceProvider {
private:
    std::shared_ptr<rclcpp::Service<T>> service;
public:
    rclcpp::Logger logger;

    ServiceProvider(rclcpp::Node* node, const std::string& service_name):
        logger(get_logger_with_name(node, service_name)) {
        service = node->create_service<T>(service_name, std::bind(&ServiceProvider::callback, this, _1, _2));
        RCLCPP_INFO(logger, "Providing service <%s>", service_name.c_str());
    }
    virtual bool callback(const std::shared_ptr<typename T::Request>, std::shared_ptr<typename T::Response>) = 0;
};

class ResetDriveProvider: ServiceProvider<cyphal_bridge::srv::ResetDrive> {
private:
    const std::shared_ptr<MotorService> motor_service;
public:
    ResetDriveProvider(rclcpp::Node* node, const std::shared_ptr<MotorService> motor_service):
        ServiceProvider(node, "/reset_drives"),
        motor_service(motor_service) {};
    bool callback(
        const std::shared_ptr<cyphal_bridge::srv::ResetDrive::Request>,
        std::shared_ptr<cyphal_bridge::srv::ResetDrive::Response>
    ) override;
};

class PowerServicesProvider: ServiceProvider<cyphal_bridge::srv::PowerReset> {
private:
    const std::shared_ptr<CyphalInterface> interface;
public:
    PowerServicesProvider(rclcpp::Node* node, const std::shared_ptr<CyphalInterface> interface):
        ServiceProvider(node, "/power/reset"),
        interface(interface) {};
    bool callback(
        const std::shared_ptr<cyphal_bridge::srv::PowerReset::Request>,
        std::shared_ptr<cyphal_bridge::srv::PowerReset::Response>
    ) override;
    void call_reboot();
};

class StandServiceProvider : public ServiceProvider<cyphal_bridge::srv::Stand> {
private:
    const std::shared_ptr<CyphalInterface> interface;
public:
    StandServiceProvider(rclcpp::Node* node, const std::shared_ptr<CyphalInterface> interface):
        ServiceProvider(node, "/stand"),
        interface(interface) {};
    bool callback(
        const std::shared_ptr<cyphal_bridge::srv::Stand::Request>,
        std::shared_ptr<cyphal_bridge::srv::Stand::Response>
    ) override;
};
