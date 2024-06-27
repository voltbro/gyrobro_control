#include <rclcpp/rclcpp.hpp>
#include "class_loader/class_loader.hpp"
#include "rclcpp_components/node_factory.hpp"

int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    rclcpp::Logger logger = rclcpp::get_logger("compositor");

    /*
     * MultiThreadedExecutor позволяет всем нашим нодам исполняться паралельно,
     * но как и любая параллеьная штука, может создать баги, так что если что можно заменить на SingleThreadedExecutor.
     * У меня есть подозрение, что in-memory передача сообщений работает только с SingleThreadedExecutor, но я это не
     * проверял, надо просто позапускать и посмотреть.
     */
    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 3);

    // Загружаем CyphalBridge:BridgeNode
    rclcpp::NodeOptions options;
    auto bridge_loader = std::make_unique<class_loader::ClassLoader>("libtranslator_node.so");
    auto classes = bridge_loader->getAvailableClasses<rclcpp_components::NodeFactory>();
    std::vector<rclcpp_components::NodeInstanceWrapper> node_wrappers;
    for (auto loaded_class : classes) {
        RCLCPP_INFO(logger, "Instantiate class %s", loaded_class.c_str());
        auto node_factory = bridge_loader->createInstance<rclcpp_components::NodeFactory>(loaded_class);
        auto wrapper = node_factory->create_node_instance(options);
        auto node = wrapper.get_node_base_interface();
        node_wrappers.push_back(wrapper);
        exec.add_node(node);
    }

    // Тут обычный ROS код (добавялем свою ноду в executor и тд)
    // exec.add_node(...)
    // ...
    exec.spin();

    // Завершаем CyphalBridge:BridgeNode
    for (auto wrapper : node_wrappers) {
        exec.remove_node(wrapper.get_node_base_interface());
    }
    node_wrappers.clear();

    rclcpp::shutdown();
}
