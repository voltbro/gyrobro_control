#include <rclcpp/rclcpp.hpp>
#include "class_loader/class_loader.hpp"
#include "rclcpp_components/node_factory.hpp"
// #include "pid_balance_cpp/pid_balance_cpp.hpp"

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
    // auto pid = std::make_shared<pid_balance_cpp::LQR_Balance>(options);
    // exec.add_node(pid);
    // TODO: разобраться, как указывать просто имя файла, а не путь к нему целиком
    // auto pid_loader = std::make_unique<class_loader::ClassLoader>("/home/pi/control/install/pid_balance_cpp/lib/libpid_balance_cpp.so");
    auto pid_loader = std::make_unique<class_loader::ClassLoader>("/home/pi/control/install/lqr_balance_cpp/lib/liblqr_balance_cpp.so");
    // auto pid_loader = std::make_unique<class_loader::ClassLoader>("/home/pi/control/install/mpc_balance_cpp/lib/libmpc_balance_cpp.so");
    auto pid_classes = pid_loader->getAvailableClasses<rclcpp_components::NodeFactory>();
    std::vector<rclcpp_components::NodeInstanceWrapper> pid_node_wrappers;
    for (auto loaded_class : pid_classes) {
        RCLCPP_INFO(logger, "Instantiate class %s", loaded_class.c_str());
        auto node_factory = pid_loader->createInstance<rclcpp_components::NodeFactory>(loaded_class);
        auto pid_wrapper = node_factory->create_node_instance(options);
        auto pid_node = pid_wrapper.get_node_base_interface();
        pid_node_wrappers.push_back(pid_wrapper);
        exec.add_node(pid_node);
    }

    exec.spin();

    // Завершаем CyphalBridge:BridgeNode
    for (auto wrapper : node_wrappers) {
        exec.remove_node(wrapper.get_node_base_interface());
    }
    node_wrappers.clear();

    // Завершаем LQR
    for (auto wrapper : pid_node_wrappers) {
        exec.remove_node(wrapper.get_node_base_interface());
    }
    pid_node_wrappers.clear();

    rclcpp::shutdown();
}
