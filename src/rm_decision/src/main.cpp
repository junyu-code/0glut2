#include <rclcpp/rclcpp.hpp>
#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/loggers/groot2_publisher.h"
#include "rm_decision/Pose.hpp"
#include "rm_decision/custume_types.hpp"

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("tree_exec");

    // 声明参数（与你的参数文件对应）
    node->declare_parameter<std::string>("tree_xml_file", "");
    node->declare_parameter<int>("tick_period_milliseconds", 100);
    // 如果需要其他参数，也在此声明

    // 获取参数
    std::string tree_xml_file;
    node->get_parameter("tree_xml_file", tree_xml_file);
    int tick_period_ms;
    node->get_parameter("tick_period_milliseconds", tick_period_ms);

    // 注册你的 Nav2Pose 节点
    BT::BehaviorTreeFactory factory;
    factory.registerNodeType<rm_decision::Nav2Pose>("Nav2Pose", node);

    // 从 XML 文件创建行为树
    auto tree = factory.createTreeFromFile(tree_xml_file);

    // 可选：启动 Groot2 实时监控（端口 5556）
    BT::Groot2Publisher publisher(tree, 5556);

    // 主循环
    while (rclcpp::ok())
    {
        rclcpp::spin_some(node);   // 处理 ROS 回调
        tree.tickOnce();           // 执行一次行为树
        rclcpp::sleep_for(std::chrono::milliseconds(tick_period_ms));
    }

    rclcpp::shutdown();
    return 0;
}