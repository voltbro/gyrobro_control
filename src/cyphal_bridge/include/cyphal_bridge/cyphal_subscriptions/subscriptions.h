#pragma once

#include <array>
#include <map>
#include <utility>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <cyphal/subscriptions/subscription.h>
#include <cyphal/node/registers_handler.hpp>

#include <Eigen/Geometry>

#include <uavcan/_register/Access_1_0.h>
#include <uavcan/node/Heartbeat_1_0.h>
#include <voltbro/battery/state_1_0.h>
#include <uavcan/si/unit/angular_velocity/Scalar_1_0.h>
#include <uavcan/si/unit/angle/Scalar_1_0.h>
#include <uavcan/node/Heartbeat_1_0.h>

#include "cyphal_bridge/consts.h"
#include "cyphal_bridge/bases.h"
#include "cyphal_bridge/utils.h"

TYPE_ALIAS(BatteryState, voltbro_battery_state_1_0)
TYPE_ALIAS(AngularVelocity, uavcan_si_unit_angular_velocity_Scalar_1_0)
TYPE_ALIAS(Angle, uavcan_si_unit_angle_Scalar_1_0)

class MotorService: public AbstractSubscription<RegisterAccessResponse> {
private:
    std::array<CanardNodeID, 2> motors = {CID_L, CID_R};
    const CanardNodeID left_motor = CID_L;
    const CanardNodeID right_motor = CID_R;
public:
    MotorService(const std::shared_ptr<CyphalInterface> interface)
        : AbstractSubscription<RegisterAccessResponse>(
            interface,
            uavcan_register_Access_1_0_FIXED_PORT_ID_,
            CanardTransferKindResponse
        ){};
    void handler(
        const RegisterAccessResponse::Type& reg_response,
        CanardRxTransfer* transfer
    ) override;
    void send_state(CanardNodeID node_id, uint8_t state);
    void send_state_all(uint8_t state);
    void send_on();
    void send_off();
    void send_torque(CanardNodeID node_id, float torque);
    void send_torque_all(float torque);
    void send_voltage(CanardNodeID node_id, float voltage);
    void send_voltage_all(float voltage);
};

class HeartbeatService : public AbstractSubscription<HBeat> {
private:
    std::map<CanardNodeID, uint64_t> last_hbeats = {};
    rclcpp::Logger logger;
public:
    HeartbeatService(
        const std::shared_ptr<CyphalInterface> interface,
        rclcpp::Logger& parent_logger
    ):
        AbstractSubscription<HBeat>(
            interface,
            uavcan_node_Heartbeat_1_0_FIXED_PORT_ID_
        ),
        logger(parent_logger.get_child("heartbeat")) {
        last_hbeats[CID_PWR] = 0;
        last_hbeats[CID_R] = 0;
        last_hbeats[CID_L] = 0;
    };
    void handler(
        const HBeat::Type& hbeat,
        CanardRxTransfer* transfer
    ) override;
    bool is_anyone_down(uint64_t now);
};

class BatteryService : public AbstractSubscription<BatteryState> {
private:
    rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr publisher;
    rclcpp::Logger logger;
public:
    BatteryService(rclcpp::Node* node, const std::shared_ptr<CyphalInterface> interface);
    void handler(
        const voltbro_battery_state_1_0& bat_info,
        CanardRxTransfer* transfer
    ) override;
};

class AngularVelocityService : public AbstractSubscription<AngularVelocity> {
    friend class WheelFeedbackService;
private:
    std::array<float, 2> velocities = {0, 0};
public:
    AngularVelocityService(const std::shared_ptr<CyphalInterface> interface) :
        AbstractSubscription<AngularVelocity>(interface, ANGULAR_VELOCITY_PORT)
        {};
    void handler(
        const uavcan_si_unit_angular_velocity_Scalar_1_0& angular_vel_msg,
        CanardRxTransfer* transfer
    ) override {
        switch (transfer->metadata.remote_node_id) {
            case CID_L:
                velocities[0] = angular_vel_msg.radian_per_second;
                break;
            case CID_R:
                velocities[1] = angular_vel_msg.radian_per_second;
                break;
        }
    }
};

class AngleService : public AbstractSubscription<Angle> {
    friend class WheelFeedbackService;
private:
    std::array<float, 2> angles = {0, 0};
    // TODO: FIXME: Remove or unify across subscribers
    std::array<CanardMicrosecond, 2> recv_ts = {0, 0};
public:
    AngleService(const std::shared_ptr<CyphalInterface> interface) :
        AbstractSubscription<Angle>(interface, ANGLE_PORT)
        {};
    void handler(
        const uavcan_si_unit_angle_Scalar_1_0& angle_msg,
        CanardRxTransfer* transfer
    ) override {
        switch (transfer->metadata.remote_node_id) {
            case CID_L:
                angles[0] = angle_msg.radian;
                recv_ts[0] = transfer->timestamp_usec;
                break;
            case CID_R:
                angles[1] = angle_msg.radian;
                recv_ts[1] = transfer->timestamp_usec;
                break;
        }
    }
};

class WheelFeedbackService {
private:
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher;
    std::unique_ptr<AngleService> angle_service;
    std::unique_ptr<AngularVelocityService> velocity_service;

    rclcpp::Logger logger;
public:
    WheelFeedbackService(
        rclcpp::Node* node,
        const std::shared_ptr<CyphalInterface> interface,
        rclcpp::Logger& parent_logger) :
        angle_service(std::make_unique<AngleService>(interface)),
        velocity_service(std::make_unique<AngularVelocityService>(interface)),
        logger(parent_logger.get_child("wheel_feedback")) {
        std::string topic_name = "wheels/state";
        publisher = node->create_publisher<sensor_msgs::msg::JointState>(topic_name, 5);
        RCLCPP_INFO(logger, "Publishing topic <%s>", topic_name.c_str());
    }
    void publish();
};
