#ifndef TEST_DECISION_POSE_HPP
#define TEST_DECISION_POSE_HPP

//行为树核心
#include "behaviortree_cpp/bt_factory.h"
//ros2基础
#include "rclcpp/rclcpp.hpp"
#include <rclcpp_action/rclcpp_action.hpp>
//Nav2动作消息
#include "nav2_msgs/action/navigate_to_pose.hpp"
//其他消息类型
#include "geometry_msgs/msg/pose_stamped.hpp"//目标位姿
#include "geometry_msgs/msg/point.hpp"//目标点
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"

using namespace BT;

namespace rm_decision
{
    //为简化书写，为Nav2的动作类型起别名
    using NavigateToPose = nav2_msgs::action::NavigateToPose;
    using NavigateToPoseGoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

    class Nav2Pose : public StatefulActionNode
    {
    public:
        Nav2Pose(const std::string& name, const NodeConfig& config,std::shared_ptr<rclcpp::Node> node);

        //行为树节点接口
        virtual NodeStatus onStart() override;
        virtual NodeStatus onRunning() override;
        virtual void onHalted() override;

        static PortsList providedPorts();

    private:
        //ros2节点句柄
        rclcpp::Node::SharedPtr node_;
        //Nav2动作客户端
        rclcpp_action::Client<NavigateToPose>::SharedPtr action_client_;
        //当前目标位姿
        NavigateToPoseGoalHandle::SharedPtr goal_handle_;
        //待发送的目标消息
        nav2_msgs::action::NavigateToPose::Goal navigation_goal_;
        //发送目标的超时时间（ms）
        int send_goal_timeout_;
    };
}


#endif //TEST_DECISION_POSE_HPP