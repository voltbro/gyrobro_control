#include "cyphal_bridge/ros_handlers/handlers.h"
#include "cyphal_bridge/utils.h"

#include <boost/format.hpp>

#include <cyphal/node/registers_handler.hpp>

#include <uavcan/node/ExecuteCommand_1_1.h>
#include <voltbro/hmi/beeper_service_1_0.h>
#include <voltbro/hmi/led_service_1_0.h>

using boost::format;

// Для использования в конструкторах. Ожидаем, что произойдет copy elision (RVO)
rclcpp::Logger get_logger_with_name(const rclcpp::Node* node, const std::string& in) {
    std::string logger_name = in.substr(1);
    std::replace(logger_name.begin(), logger_name.end(), '/', '.');
    return node->get_logger().get_child(logger_name);
}

bool ResetDriveProvider::callback(
    const std::shared_ptr<cyphal_bridge::srv::ResetDrive::Request> request,
    std::shared_ptr<cyphal_bridge::srv::ResetDrive::Response> response
) {
    response->has_responded = false;

    switch (request->drive) {
        case 0:
            RCLCPP_INFO(logger, "Resetting all drives");
            motor_service->send_state_all(false);
            motor_service->send_voltage_all(0);
            motor_service->send_state_all(true);
            break;
        case 2:
        case 4:
        case 8:
        case 16:
            RCLCPP_INFO(logger, "Resetting drive <%d>", request->drive);
            motor_service->send_state(request->drive, false);
            motor_service->send_voltage(request->drive, 0);
            motor_service->send_state(request->drive, true);
            break;
        default:
            return false;
    }

    // TODO: real who responded
    response->has_responded = true;

    return true;
}

TYPE_ALIAS(CommandRequest, uavcan_node_ExecuteCommand_Request_1_1)
void PowerServicesProvider::call_reboot() {
    CommandRequest::Type command = {0};
    static CanardTransferID command_transfer_id = 0;

    command.command = uavcan_node_ExecuteCommand_Request_1_1_COMMAND_RESTART;

    interface->send_request<CommandRequest>(
        &command,
        uavcan_node_ExecuteCommand_1_1_FIXED_PORT_ID_,
        &command_transfer_id,
        CID_PWR
    );
}

bool PowerServicesProvider::callback(
    const std::shared_ptr<cyphal_bridge::srv::PowerReset::Request> request,
    std::shared_ptr<cyphal_bridge::srv::PowerReset::Response> response
) {
    // TODO: real response
    call_reboot();
    response->ok = true;
    return true;
}

void WheelCommandHandler::callback(std_msgs::msg::Float64::ConstSharedPtr msg) {
    // RCLCPP_INFO_THROTTLE(logger, clock, 50, "Sending voltage %f", msg->data);
    double speed = msg->data;
    if (is_inverted) speed = -speed;

    sender(speed);

    last_update = timeMillis();
    if (is_zeroed) {
        RCLCPP_WARN(logger, "Recieved message, waking up");
        is_zeroed = false;
    }
}

void WheelHandler::zeroing_check(uint64_t current_time) {
    uint64_t last_update = std::max(voltage_handler.last_update, torque_handler.last_update);
    bool is_zeroed = true;

    if (!voltage_handler.is_zeroed || !torque_handler.is_zeroed) {
        is_zeroed = false;
    }

    if ((current_time - last_update) < ZEROING_MILLIS || is_zeroed) {
        return;
    }
    RCLCPP_WARN(logger, "Timeout, sending ZERO");
    voltage_handler.sender(0);
    torque_handler.is_zeroed = voltage_handler.is_zeroed = true;
}

// Для использования в конструкторах. Ожидаем, что произойдет copy elision (RVO)
std::string get_readable_name(CanardNodeID id_) {
    switch (id_) {
        case CID_L:
            return std::string("left");
        case CID_R:
            return std::string("right");
        case CID_PWR:
            return std::string("power");
        default:
            return str(format("node_%1%") % +id_);
    }
}

WheelHandler::WheelHandler(
    rclcpp::Node* node,
    CanardNodeID target_id,
    const std::shared_ptr<MotorService> motor_service,
    bool is_inverted
) : voltage_handler(node, str(format("/wheels/%1%/voltage") % get_readable_name(target_id)),
                    std::function<void(double)>(std::bind(&MotorService::send_voltage, motor_service, target_id, _1)),
                    is_inverted),
    torque_handler(node, str(format("/wheels/%1%/torque") % get_readable_name(target_id)),
                    std::function<void(double)>(std::bind(&MotorService::send_torque, motor_service, target_id, _1)),
                    is_inverted),
    motor_service(motor_service),
    target_id(target_id),
    logger(get_logger_with_name(node, str(format("/wheels/%1%") % get_readable_name(target_id))))
    {}

TYPE_ALIAS(BeeperRequest, voltbro_hmi_beeper_service_Request_1_0)
#define SRV_HMI_BEEPER_PORT 258
void HMIHandler::send_beep(float duration, float frequency) {
    BeeperRequest::Type beeper_msg = {0};
    static CanardTransferID beeper_transfer_id = 0;

    beeper_msg.frequency.hertz = frequency;
    beeper_msg.duration.second = duration;

    interface->send_request<BeeperRequest>(
        &beeper_msg,
        SRV_HMI_BEEPER_PORT,
        &beeper_transfer_id,
        CID_PWR
    );
}

void HMIHandler::callback(cyphal_bridge::msg::HMIBeeper::ConstSharedPtr msg) {
    send_beep(msg->duration, msg->frequency);
}

TYPE_ALIAS(LEDRequest, voltbro_hmi_led_service_Request_1_0)
#define SRV_HMI_LED_PORT 172
void HMIHandler::send_color(
    Interface hmi_interface,
    uint8_t r,
    uint8_t g,
    uint8_t b,
    float duration,
    float frequency
) {
    RCLCPP_INFO(
        ROSHandler<cyphal_bridge::msg::HMILed>::logger,
        "Sending color (%d %d %d) to interface %d with d=%f, f=%f",
        r, g, b, static_cast<uint8_t>(hmi_interface), duration, frequency
    );

    LEDRequest::Type led_msg = {0};
    static CanardTransferID led_transfer_id = 0;
    led_msg.r.value = r;
    led_msg.g.value = g;
    led_msg.b.value = b;

    led_msg.duration.second = duration;
    led_msg.frequency.hertz = frequency;

    led_msg.interface.value = static_cast<int8_t>(hmi_interface);

    interface->send_request<LEDRequest>(
        &led_msg,
        SRV_HMI_LED_PORT,
        &led_transfer_id,
        CID_PWR
    );
}

void HMIHandler::send_color(
    uint8_t r,
    uint8_t g,
    uint8_t b
) {
    send_color(Interface::LED_1, r, g, b, 0, 0);
}

void HMIHandler::set_last_color(
    Interface hmi_interface,
    uint8_t r,
    uint8_t g,
    uint8_t b
) {
    last_colors[hmi_interface] = {r, g, b};
}

void HMIHandler::reset_color() {
    for (auto const& [hmi_interface, color] : last_colors) {
        send_color(hmi_interface, color[0], color[1], color[2]);
    }
}

void HMIHandler::reset_color(Interface hmi_interface) {
    std::array<uint8_t, 3>& color = last_colors[hmi_interface];
    send_color(hmi_interface, color[0], color[1], color[2]);
}

void HMIHandler::callback(cyphal_bridge::msg::HMILed::ConstSharedPtr msg) {
    Interface hmi_interface = static_cast<Interface>(msg->interface);

    set_last_color(hmi_interface, msg->r, msg->g, msg->b);
    send_color(hmi_interface, msg->r, msg->g, msg->b, msg->duration, msg->frequency);
}

HMIHandler::~HMIHandler() {
    send_color(Interface::LED_1, 255, 0, 0);
    send_beep(1, 1);
}

bool StandServiceProvider::callback(
    const std::shared_ptr<cyphal_bridge::srv::Stand::Request> request,
    std::shared_ptr<cyphal_bridge::srv::Stand::Response> response
) {
    RegisterAccessRequest::Type reg_access = {};
    static CanardTransferID register_request_transfer_id = 0;

    sprintf((char*)reg_access.name.name.elements, "stand.position");
    reg_access.name.name.count = strlen((char*)reg_access.name.name.elements);

    uavcan_register_Value_1_0 value = {};
    value._tag_ = 11;

    int target_state = 0;
    if (request->move_up) {
        target_state = 2;
    }
    uavcan_primitive_array_Natural8_1_0 result = {};
    result.value.elements[0] = target_state;
    result.value.count = 1;

    value.natural8 = result;
    reg_access.value = value;

    interface->send_request<RegisterAccessRequest>(
        &reg_access,
        uavcan_register_Access_1_0_FIXED_PORT_ID_,
        &register_request_transfer_id,
        CID_S
    );

    // TODO: real response
    response->ok = true;
    return true;
}
