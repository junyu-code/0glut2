#include "rm_decision/Pose.hpp"

/*继承 StatefulActionNode，实现 onStart()、onRunning()、onHalted()。

构造时创建动作客户端，节点执行期间可动态更新目标并自动重发导航请求。*/
using namespace BT;
namespace rm_decision
{
  Nav2Pose::Nav2Pose(const std::string &name, const NodeConfig &config, std::shared_ptr<rclcpp::Node> node) 
  : StatefulActionNode(name, config), node_(node)
  {
    action_client_ = rclcpp_action::create_client<NavigateToPose>(node_, "navigate_to_pose");
    node_->get_parameter_or("send_goal_timeout_ms", send_goal_timeout_, 1000);
    /*创建 navigate_to_pose 动作客户端。

    读取参数 send_goal_timeout_ms（发送目标超时时间），默认 1000ms。*/
  }

  /*从黑板读取 goal 端口（目标位姿 PoseStamped）。

将目标封装为 navigation_goal_，设置坐标系为 map，打上当前时间戳。

调用 async_send_goal 异步发送目标，并同步等待（使用 spin_until_future_complete）最多 send_goal_timeout_ 毫秒。

若发送成功，保存 goal_handle_ 并返回 RUNNING；否则返回 FAILURE。*/
  NodeStatus Nav2Pose::onStart()
  {
    auto goal = getInput<geometry_msgs::msg::PoseStamped>("goal");
    if (!goal)
    {
      RCLCPP_ERROR(node_->get_logger(), "goal is not set");
      return NodeStatus::FAILURE;
    }

    navigation_goal_.pose = goal.value();
    navigation_goal_.pose.header.frame_id = "map";
    navigation_goal_.pose.header.stamp = node_->now();
    // navigation_goal_.behavior_tree = "navigate_to_pose";
    // auto send_goal_options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
    // send_goal_options.goal_response_callback = std::bind(&Nav2Pose::goal_response_callback, this, std::placeholders::_1);
    // send_goal_options.feedback_callback = std::bind(&Nav2Pose::feedback_callback, this, std::placeholders::_1, std::placeholders::_2);
    // send_goal_options.result_callback = std::bind(&Nav2Pose::result_callback, this, std::placeholders::_1);
    // send_goal_options.goal = navigation_goal_;

    auto future_goal_handle = action_client_->async_send_goal(navigation_goal_);
    RCLCPP_DEBUG(node_->get_logger(), "send goal timeout ms: %d", send_goal_timeout_);
    if (rclcpp::spin_until_future_complete(node_, future_goal_handle, std::chrono::milliseconds(send_goal_timeout_)) != rclcpp::FutureReturnCode::SUCCESS)
    {
      RCLCPP_ERROR(node_->get_logger(), "send goal failed");
      return NodeStatus::FAILURE;
    }

    goal_handle_ = future_goal_handle.get();
    if (!goal_handle_)
    {
      RCLCPP_ERROR(node_->get_logger(), "goal handle is null");
      return NodeStatus::FAILURE;
    }

    RCLCPP_INFO(node_->get_logger(), "Navigating to pose [%f, %f, %f]", goal->pose.position.x, goal->pose.position.y, goal->pose.position.z);
    return NodeStatus::RUNNING;
  }

  /*每 tick 都会重新读取黑板 goal 端口，与上次发送的目标比较。

  如果目标位置发生变化（坐标差值超过机器精度），则认为目标更新：

  更新 navigation_goal_ 为新目标。

  直接重新发送新的导航目标（注意：这里未取消旧目标，因为注释掉了取消逻辑，可能依赖 Nav2 服务器自动覆盖旧目标或采取“最新目标优先”策略）。

  等待新目标发送完成。

  通过 goal_handle_->get_status() 获取导航任务状态，并根据状态返回：

  STATUS_SUCCEEDED → 返回 SUCCESS。

  STATUS_ABORTED / STATUS_CANCELED → 返回 FAILURE。

  其他（如 EXECUTING、ACCEPTED）→ 返回 RUNNING，继续等待。*/
  NodeStatus Nav2Pose::onRunning()
  {
    // check if goal update
    auto new_goal = getInput<geometry_msgs::msg::PoseStamped>("goal");
    if (!new_goal)
    {
      RCLCPP_ERROR(node_->get_logger(), "goal is not set");
      return NodeStatus::FAILURE;
    }
    // RCLCPP_INFO(node_->get_logger(), "new goal [%f, %f, %f]", new_goal->pose.position.x, new_goal->pose.position.y, new_goal->pose.position.z);
    // RCLCPP_INFO(node_->get_logger(), "navigation goal [%f, %f, %f]", navigation_goal_.pose.pose.position.x, navigation_goal_.pose.pose.position.y, navigation_goal_.pose.pose.position.z);
    if ((new_goal.value().pose.position.x - navigation_goal_.pose.pose.position.x) > std::numeric_limits<double>::epsilon() ||
      (new_goal.value().pose.position.y - navigation_goal_.pose.pose.position.y) > std::numeric_limits<double>::epsilon() ||
      (new_goal.value().pose.position.z - navigation_goal_.pose.pose.position.z) > std::numeric_limits<double>::epsilon())
    {
      RCLCPP_INFO(node_->get_logger(), "goal updated");
      // auto cancel_future = action_client_->async_cancel_goal(goal_handle_);
      // if (rclcpp::spin_until_future_complete(node_, cancel_future) != rclcpp::FutureReturnCode::SUCCESS)
      // {
      //   RCLCPP_ERROR(node_->get_logger(), "cancel goal failed");
      // }
      // RCLCPP_INFO(node_->get_logger(), "goal canceled");
      // send new goal
      navigation_goal_.pose = new_goal.value();
      navigation_goal_.pose.header.frame_id = "map";
      navigation_goal_.pose.header.stamp = node_->now();
      auto future_goal_handle = action_client_->async_send_goal(navigation_goal_);
      if (rclcpp::spin_until_future_complete(node_, future_goal_handle, std::chrono::milliseconds(send_goal_timeout_)) != rclcpp::FutureReturnCode::SUCCESS)
      {
        RCLCPP_ERROR(node_->get_logger(), "send goal failed");
        return NodeStatus::FAILURE;
      }
      goal_handle_ = future_goal_handle.get();
      if (!goal_handle_)
      {
        RCLCPP_ERROR(node_->get_logger(), "goal handle is null");
        return NodeStatus::FAILURE;
      }
      RCLCPP_INFO(node_->get_logger(), "Navigating to pose [%f, %f, %f]", new_goal->pose.position.x, new_goal->pose.position.y, new_goal->pose.position.z);
    }

    switch (goal_handle_->get_status())
    {
    case action_msgs::msg::GoalStatus::STATUS_UNKNOWN:
      RCLCPP_INFO(node_->get_logger(), "goal status: STATUS_UNKNOWN");
      break;
    case action_msgs::msg::GoalStatus::STATUS_ACCEPTED:
      RCLCPP_INFO(node_->get_logger(), "goal status: STATUS_ACCEPTED");
      break;
    case action_msgs::msg::GoalStatus::STATUS_EXECUTING:
      RCLCPP_INFO(node_->get_logger(), "goal status: STATUS_EXECUTING");
      break;
    case action_msgs::msg::GoalStatus::STATUS_CANCELING:
      RCLCPP_INFO(node_->get_logger(), "goal status: STATUS_CANCELING");
      break;
    case action_msgs::msg::GoalStatus::STATUS_SUCCEEDED:
      RCLCPP_INFO(node_->get_logger(), "goal status: STATUS_SUCCEEDED");
      break;
    case action_msgs::msg::GoalStatus::STATUS_CANCELED:
      RCLCPP_INFO(node_->get_logger(), "goal status: STATUS_CANCELED");
      break;
    case action_msgs::msg::GoalStatus::STATUS_ABORTED:
      RCLCPP_INFO(node_->get_logger(), "goal status: STATUS_ABORTED");
      break;
    default:
      RCLCPP_INFO(node_->get_logger(), "goal status: ERROR CODE");
      break;
    }

    if (goal_handle_->get_status() == action_msgs::msg::GoalStatus::STATUS_SUCCEEDED)
    {
      return NodeStatus::SUCCESS;
    }
    else if (goal_handle_->get_status() == action_msgs::msg::GoalStatus::STATUS_ABORTED ||
              goal_handle_->get_status() == action_msgs::msg::GoalStatus::STATUS_CANCELED)
    {
      return NodeStatus::FAILURE;
    }
    else
    {
      return NodeStatus::RUNNING;
    }
  }

  /*当行为树被其他任务打断（例如更高优先级的 ReactiveFallback 分支激活），立即取消当前导航任务，让机器人停止移动。*/
  void Nav2Pose::onHalted()
  {
    RCLCPP_INFO(node_->get_logger(), "goal halted");
    if (goal_handle_)
    {
      auto cancel_future = action_client_->async_cancel_goal(goal_handle_);
      if (rclcpp::spin_until_future_complete(node_, cancel_future) != rclcpp::FutureReturnCode::SUCCESS)
      {
        RCLCPP_ERROR(node_->get_logger(), "cancel goal failed");
      }
      RCLCPP_INFO(node_->get_logger(), "goal canceled");
    }
  }

  //输入端口 goal，接收导航目标位姿（地图坐标系）。
  PortsList Nav2Pose::providedPorts()
  {
    const char *description = "goal send to navigator.";
    return {InputPort<geometry_msgs::msg::PoseStamped>("goal", description)};
  }

  /*异步导航：使用动作客户端，不阻塞树的其他分支（因为只在 onRunning 中轮询状态，不长时间占用线程）。

  动态目标切换：在导航过程中若黑板 goal 发生变化（如 Attack 节点重新计算了攻击位姿），无需等待当前导航结束，直接发送新目标，实现灵活追逐。

  健壮中断：onHalted 确保被打断时能立即取消导航，避免机器人继续朝旧目标移动*/
} // end namespace rm_decision