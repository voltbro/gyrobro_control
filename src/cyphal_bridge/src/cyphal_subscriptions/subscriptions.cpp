#include "cyphal_bridge/cyphal_subscriptions/subscriptions.h"
#include "cyphal_bridge/utils.h"

#include <algorithm>
#include <iostream>
#include <string>

#include <uavcan/si/unit/torque/Scalar_1_0.h>
#include <uavcan/si/unit/voltage/Scalar_1_0.h>

TYPE_ALIAS(Torque, uavcan_si_unit_torque_Scalar_1_0)
TYPE_ALIAS(Voltage, uavcan_si_unit_voltage_Scalar_1_0)

void MotorService::send_state(CanardNodeID node_id, uint8_t state) {
    RegisterAccessRequest::Type request = {};
    static CanardTransferID register_request_transfer_id = 0;

    sprintf((char*)request.name.name.elements, "motor.is_on");
    request.name.name.count = strlen((char*)request.name.name.elements);

    uavcan_register_Value_1_0 value = {};
    value._tag_ = 11;

    uavcan_primitive_array_Natural8_1_0 result = {};
    result.value.elements[0] = state;
    result.value.count = 1;

    value.natural8 = result;
    request.value = value;

    interface->send_request<RegisterAccessRequest>(
        &request,
        uavcan_register_Access_1_0_FIXED_PORT_ID_,
        &register_request_transfer_id,
        node_id
    );
}

void MotorService::send_torque(CanardNodeID node_id, float torque) {
    Torque::Type msg = {};
    static CanardTransferID torque_transfer_id = 0;
    msg.newton_meter = torque;
    interface->send_msg<Torque>(&msg, TORQUE_PORT + node_id, &torque_transfer_id);
}

void MotorService::send_torque_all(float torque) {
    send_torque(left_motor, torque);
    send_torque(right_motor, -torque);
}

void MotorService::send_voltage(CanardNodeID node_id, float voltage) {
    Voltage::Type msg = {};
    static CanardTransferID voltage_transfer_id = 0;
    msg.volt = voltage;
    interface->send_msg<Voltage>(&msg, VOLTAGE_PORT + node_id, &voltage_transfer_id);
}

void MotorService::send_voltage_all(float voltage) {
    send_voltage(left_motor, voltage);
    send_voltage(right_motor, -voltage);
}

void MotorService::send_state_all(uint8_t state) {
    send_state(left_motor, state);
    send_state(right_motor, state);
}

void MotorService::send_off() {
    send_state_all(0);
}

void MotorService::send_on() {
    send_state_all(1);
}

void MotorService::handler(
    const RegisterAccessResponse::Type& reg_response,
    CanardRxTransfer* transfer
) {
    // TODO
}

void HeartbeatService::handler(
    const HBeat::Type& hbeat,
    CanardRxTransfer* transfer
) {
    uint8_t node_id = transfer->metadata.remote_node_id;
    // RCLCPP_INFO(logger, "Recieved heartbeat message from: [%d]", node_id);

    if (last_hbeats.count(node_id) == 0) {
        return;
    }

    last_hbeats[node_id] = timeMillis();
}

bool HeartbeatService::is_anyone_down(uint64_t now) {
    bool found_missing = false;
    for (const std::pair<CanardNodeID, uint64_t>& pair : last_hbeats) {
        uint8_t node_id = pair.first;
        uint64_t last_time = pair.second;

        if (last_time == 0) continue;

        auto dt = now - last_time;

        if (dt > 3000) {
            RCLCPP_INFO(logger, "Required node is down: [%d]", node_id);
            found_missing = true;
        }
    }

    return found_missing;
}

BatteryService::BatteryService(
    rclcpp::Node* node,
    const std::shared_ptr<CyphalInterface> interface
) :
    AbstractSubscription<BatteryState>(interface, 7993),
    logger(node->get_logger().get_child("battery"))  {
    std::string topic_name = "/bat";
    publisher = node->create_publisher<sensor_msgs::msg::BatteryState>(topic_name, 5);
    RCLCPP_INFO(logger, "Publishing topic <%s>", topic_name.c_str());
}

void BatteryService::handler(
    const BatteryState::Type& bat_info,
    CanardRxTransfer* transfer
) {
    sensor_msgs::msg::BatteryState battery;
    battery.voltage = bat_info.voltage.volt;
    battery.current = bat_info.current.ampere;
    battery.charge = bat_info.charge.coulomb / 3.6;
    battery.capacity = bat_info.capacity.coulomb / 3.6;
    battery.percentage = battery.charge / battery.capacity;

    battery.design_capacity = bat_info.design_capacity.coulomb / 3.6;

    battery.power_supply_status = bat_info.power_supply_status.value;
    battery.power_supply_health = bat_info.power_supply_health.value;
    battery.power_supply_technology = bat_info.power_supply_technology.value;
    battery.present = bat_info.is_present.value == 1 ? true : false;

    battery.location = std::string(
        (char*)bat_info.location.value.elements,
        bat_info.location.value.count
    );
    battery.serial_number = std::string(
        (char*)bat_info.serial_number.value.elements,
        bat_info.serial_number.value.count
    );

    publisher->publish(battery);
}


void WheelFeedbackService::publish() {
    sensor_msgs::msg::JointState state;
    // TODO: Choose earliest instead of fixed
    state.header.stamp.sec = (int32_t)(angle_service->recv_ts[1] / 1000000);
    state.header.stamp.nanosec = (uint32_t)((angle_service->recv_ts[1] - state.header.stamp.sec*1000000) * 1000);

    state.position.resize(2);
    state.velocity.resize(2);

    state.position[0] = angle_service->angles[0];
    state.position[1] = angle_service->angles[1];

    state.velocity[0] = velocity_service->velocities[0];
    state.velocity[1] = velocity_service->velocities[1];

    publisher->publish(state);
}
