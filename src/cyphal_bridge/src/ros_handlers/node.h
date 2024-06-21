#pragma once

#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <cyphal/cyphal.h>

#include <visibility.h>

#include "handlers.h"

namespace CyphalBridge {
class BridgeNode:
    public rclcpp::Node,
    public std::enable_shared_from_this<BridgeNode> {
private:
    std::shared_ptr<CyphalInterface> interface;
    std::unique_ptr<HeartbeatService> hbeat_service;
    std::unique_ptr<BatteryService> battery_service;
    std::unique_ptr<WheelFeedbackService> wheel_feedback_service;
    std::shared_ptr<MotorService> motor_service;

    std::unique_ptr<PowerServicesProvider> power_services;
    std::unique_ptr<ResetDriveProvider> reset_drive;
    std::unique_ptr<HMIHandler> hmi;
    std::unique_ptr<StandServiceProvider> stand_service;
    std::array<std::unique_ptr<WheelHandler>, 2> wheel_handlers;

    rclcpp::TimerBase::SharedPtr hbeat_timer;
    rclcpp::TimerBase::SharedPtr system_check_timer;
    rclcpp::TimerBase::SharedPtr wheel_feedback_timer;
    rclcpp::TimerBase::SharedPtr zero_check_timer;

    bool is_recovering = false;

public:
    CYPHAL_BRIDGE_PUBLIC BridgeNode(rclcpp::NodeOptions options);

    void hbeat_cb();
    void system_check_cb();
    void wheel_feedback_cb();
    void zero_check_cb();

    void start() {
        interface->start_threads();
    }

    CYPHAL_BRIDGE_PUBLIC virtual ~BridgeNode();
};
}
