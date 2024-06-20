#include <array>
#include <csignal>
#include <iostream>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include <cyphal/cyphal.h>
#include <cyphal/providers/LinuxCAN.h>
#include <cyphal/allocators/o1/o1_allocator.h>

#include <boost/stacktrace.hpp>

#include "utils.h"

#include "cyphal_subscriptions/subscriptions.h"
#include "ros_handlers/node.h"

std::shared_ptr<CyphalInterface> interface;

// Unique ptr - сервисы cyphal и ros сервисы БЕЗ подписок
// (которым не нужен spin и соответственно разделямое владение в ROS executor)
std::unique_ptr<HeartbeatService> hbeat_service;
std::unique_ptr<BatteryService> battery_service;
std::unique_ptr<WheelFeedbackService> wheel_feedback_service;

// Shared ptr - ROS ноды, которые передаются в spin и владение ими разделяется с executor
// И сервисы cyphal, используемые в них
std::shared_ptr<MotorService> motor_service;
std::shared_ptr<MainNode> main_node;

void heartbeat() {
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

static bool is_terminating = false;
void signalFinalizer(int signum) {
    if (is_terminating) {
        return;
    }
    is_terminating = true;

    std::cout << "Recieved termination signal" << std::endl;

    std::cout << "Stopping cyphal processing threads" << std::endl;
    interface->stop_all_threads();

    std::cout << "Attempting to delete heartbeat_service" << std::endl;
    hbeat_service.reset();
    std::cout << "Attempting to delete battery_service" << std::endl;
    battery_service.reset();
    std::cout << "Attempting to delete wheel_feedback_service" << std::endl;
    wheel_feedback_service.reset();

    std::cout << "Attempting to delete main_node" << std::endl;
    main_node.reset();
    std::cout << "Attempting to delete motor_service" << std::endl;
    motor_service.reset();

    std::cout << "Checking if cyphal is running" << std::endl;
    if (interface->is_up()) {
        std::cout << "Processing last CAN TX messages. Deadline: +5s" << std::endl;
        uint64_t start = timeMillis();
        uint64_t now = start;
        while (interface->has_unsent_frames() && (now - start) < 5000) {
            interface->process_tx_once();
            now = timeMillis();
        }
    }

    rclcpp::shutdown();

    exit(signum);
}

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::Logger main_logger = rclcpp::get_logger("main");

    signal(SIGINT, signalFinalizer);
    signal(SIGTERM, signalFinalizer);

    interface = std::shared_ptr<CyphalInterface>(CyphalInterface::create_heap<LinuxCAN, O1Allocator>(
        99,
        "can0",
        1000,
        DEFAULT_CONFIG
    ));

    motor_service = std::make_shared<MotorService>(interface);
    main_node = std::make_shared<MainNode>(interface, motor_service);

    hbeat_service = std::make_unique<HeartbeatService>(interface, main_logger);
    battery_service = std::make_unique<BatteryService>(main_node, interface);
    wheel_feedback_service = std::make_unique<WheelFeedbackService>(main_node, interface, main_logger);

    rclcpp::executors::StaticSingleThreadedExecutor executor;
    executor.add_node(main_node);

    uint64_t last_heartbeat_time = 0;
    uint64_t last_system_check = 0;
    uint64_t last_wheel_feedback = 0;
    uint64_t last_zero_check = 0;

    interface->start_threads();

    while (rclcpp::ok()) {
        static bool is_recovering = false;
        uint64_t tick = timeMillis();
        EACH_N_TICKS(1000, last_heartbeat_time, {
            heartbeat();
        })

        EACH_N_TICKS(1000, last_system_check, {
            RCLCPP_INFO(main_logger, "FDCAN TX queue size: %d", interface->queue_size());

            if (hbeat_service->is_anyone_down(tick)) {
                is_recovering = true;
                main_node->send_color(I_HMI::Interface::LED_1, 255, 0, 0);
                main_node->send_beep(1, 1);
                //main_node->call_reboot();
            }
            else {
                if (is_recovering) {
                    main_node->reset_color();
                    is_recovering = false;
                }
            }
        })

        EACH_N_TICKS(2, last_wheel_feedback, {
            wheel_feedback_service->publish();
        })

        EACH_N_TICKS(50, last_zero_check, {
            main_node->zeroing_check(tick);
        })

        executor.spin_some();
    }

    return 0;
}
