#include "cyphal_bridge/ros_handlers/node.h"
#include "cyphal_bridge/utils.h"

#include <chrono>

#ifdef CYPHAL_BRIDGE_DLL
#include <rclcpp_components/register_node_macro.hpp>
#endif
#include <cyphal/providers/LinuxCAN.h>
#include <cyphal/allocators/o1/o1_allocator.h>

using namespace CyphalBridge;
using namespace std::chrono_literals;

BridgeNode::BridgeNode(const rclcpp::NodeOptions& options) : Node("cyphal_bridge", options) {
    interface = std::shared_ptr<CyphalInterface>(CyphalInterface::create_heap<LinuxCAN, O1Allocator>(
        99,
        "can0",
        1000,
        DEFAULT_CONFIG
    ));

    rclcpp::Logger main_logger = get_logger();
    motor_service = std::make_shared<MotorService>(interface);
    hbeat_service = std::make_unique<HeartbeatService>(interface, main_logger);
    battery_service = std::make_unique<BatteryService>(this, interface);
    wheel_feedback_service = std::make_unique<WheelFeedbackService>(this, interface, main_logger);

    power_services = std::make_unique<PowerServicesProvider>(this, interface);
    reset_drive = std::make_unique<ResetDriveProvider>(this, motor_service);

    hmi = std::make_unique<HMIHandler>(this, interface);

    wheel_handlers = {
        std::make_unique<WheelHandler>(this, 2, motor_service),
        std::make_unique<WheelHandler>(this, 4, motor_service)
    };

    stand_service = std::make_unique<StandServiceProvider>(this, interface);

    hbeat_timer = create_wall_timer(
        1000ms, std::bind(&BridgeNode::hbeat_cb, this)
    );
    system_check_timer = create_wall_timer(
        1000ms, std::bind(&BridgeNode::system_check_cb, this)
    );
    wheel_feedback_timer = create_wall_timer(
        2ms, std::bind(&BridgeNode::wheel_feedback_cb, this)
    );
    zero_check_timer = create_wall_timer(
        50ms, std::bind(&BridgeNode::zero_check_cb, this)
    );

    interface->start_threads();
}

void BridgeNode::hbeat_cb() {
    static uint32_t uptime = 0;
    static CanardTransferID hbeat_transfer_id = 0;
    HBeat::Type heartbeat_msg = {.uptime = uptime, .health = {uavcan_node_Health_1_0_NOMINAL}, .mode = {uavcan_node_Mode_1_0_OPERATIONAL}};
    interface->send_msg<HBeat>(
        &heartbeat_msg,
        uavcan_node_Heartbeat_1_0_FIXED_PORT_ID_,
        &hbeat_transfer_id
    );
    uptime += 1;
}

void BridgeNode::system_check_cb() {
    // RCLCPP_INFO(get_logger(), "FDCAN TX queue size: %zu", interface->queue_size());

    if (hbeat_service->is_anyone_down(timeMillis())) {
        is_recovering = true;
        hmi->send_color(I_HMI::Interface::LED_1, 255, 0, 0);
        hmi->send_beep(1, 1);
        //power_services->call_reboot();
    }
    else {
        if (is_recovering) {
            hmi->reset_color();
            is_recovering = false;
        }
    }
}

void BridgeNode::wheel_feedback_cb() {
    wheel_feedback_service->publish();
}

void BridgeNode::zero_check_cb() {
    for (auto&& handler: wheel_handlers) {
            handler->zeroing_check(timeMillis());
        }
}

BridgeNode::~BridgeNode() {
    std::cout << "Stopping cyphal processing threads" << std::endl;
    interface->stop_all_threads();

    std::cout << "Destroying heartbeat_service" << std::endl;
    hbeat_service.reset();
    std::cout << "Destroying battery_service" << std::endl;
    battery_service.reset();
    std::cout << "Destroying wheel_feedback_service" << std::endl;
    wheel_feedback_service.reset();
    std::cout << "Destroying wheel_handlers" << std::endl;
    for (auto& ptr: wheel_handlers) {
        ptr.reset();
    }

    std::cout << "Destroying power_services" << std::endl;
    power_services.reset();
    std::cout << "Destroying reset_drive" << std::endl;
    reset_drive.reset();
    std::cout << "Destroying stand_service" << std::endl;
    stand_service.reset();

    std::cout << "Destroying motor_service" << std::endl;
    motor_service.reset();

    std::cout << "Destroying hmi" << std::endl;
    hmi.reset();

    if (interface->is_up()) {
        std::cout << "Processing last CAN TX messages. Deadline: +5s" << std::endl;
        uint64_t start = timeMillis();
        uint64_t now = start;
        while (interface->has_unsent_frames() && (now - start) < 5000) {
            interface->process_tx_once();
            now = timeMillis();
        }
        std::cout << "All messages processed" << std::endl;
    }

    std::cout << "Destroying CyphalInterface" << std::endl;
    interface.reset();
    std::cout << "CyphalInterface exists: " << bool(interface) << std::endl;
}

#ifdef CYPHAL_BRIDGE_DLL
RCLCPP_COMPONENTS_REGISTER_NODE(BridgeNode)
#endif
