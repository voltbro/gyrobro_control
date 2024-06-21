#include <array>
#include <csignal>
#include <iostream>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "cyphal_bridge/ros_handlers/node.h"

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);

    auto options = rclcpp::NodeOptions();
    std::shared_ptr<CyphalBridge::BridgeNode> main_node = std::make_shared<CyphalBridge::BridgeNode>(options);

    rclcpp::spin(main_node);
    rclcpp::shutdown();
    return 0;
}
