#include <array>
#include <csignal>
#include <iostream>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "ros_handlers/node.h"

std::shared_ptr<CyphalBridge::BridgeNode> main_node;

static bool is_terminating = false;
void signalFinalizer(int signum) {
    if (is_terminating) {
        return;
    }
    std::cout << "Recieved termination signal" << std::endl;
    std::cout << "Destroying main node" << std::endl;
    main_node.reset();
    std::cout << "Shutting down ROS" << std::endl;
    rclcpp::shutdown();
    exit(signum);
}

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);

    signal(SIGINT, signalFinalizer);
    signal(SIGTERM, signalFinalizer);

    main_node = std::make_shared<CyphalBridge::BridgeNode>(rclcpp::NodeOptions());

    rclcpp::executors::StaticSingleThreadedExecutor executor;
    executor.add_node(main_node);

    main_node->start();

    while (rclcpp::ok()) {
        executor.spin_some();
    }

    return 0;
}
