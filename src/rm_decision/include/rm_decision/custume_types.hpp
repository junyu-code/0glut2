#pragma once

#include "behaviortree_cpp/behavior_tree.h"
#include "behaviortree_cpp/json_export.h"

#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <chrono>


namespace BT
{
using StringView = std::string_view;

template <> [[nodiscard]]
geometry_msgs::msg::PointStamped convertFromString<geometry_msgs::msg::PointStamped>(StringView str);
/*当行为树 XML 中的端口被标记为 PointStamped 或 PoseStamped 类型时，框架会自动调用这两个函数。

输入是 XML 属性中的字符串（如 "1.0,0.0,0.0,0.0,0.0,0.0,0.0"），输出是填好的消息对象。

[[nodiscard]] 属性表示返回值不应被忽略，避免疏忽丢弃解析结果。*/

inline void PointStampedToJson(nlohmann::json& dest, const geometry_msgs::msg::PointStamped& point)
{
  dest["x"] = point.point.x;
  dest["y"] = point.point.y;
  dest["z"] = point.point.z;
}
/*将消息的字段（坐标、方向）按键值对写入 JSON 对象。

用于行为树的黑板记录、调试输出或 Groot 实时监控面板中查看端口值。

例如，PoseStamped 的 JSON 会包含 x, y, z, qx, qy, qz, qw 七个字段。*/

template <> [[nodiscard]]
geometry_msgs::msg::PoseStamped convertFromString<geometry_msgs::msg::PoseStamped>(StringView str);
//同上模板方法

inline void PoseStampedToJson(nlohmann::json& dest, const geometry_msgs::msg::PoseStamped& pose)
{
  dest["x"] = pose.pose.position.x;
  dest["y"] = pose.pose.position.y;
  dest["z"] = pose.pose.position.z;
  dest["qx"] = pose.pose.orientation.x;
  dest["qy"] = pose.pose.orientation.y;
  dest["qz"] = pose.pose.orientation.z;
  dest["qw"] = pose.pose.orientation.w;
}
//同上 JSON 序列化方法，适用于 PoseStamped 消息。

}   // namespace BT

/*解析 XML 中简写的位姿（逗号分隔的 7 个数字）并填入端口。

在 Groot 里实时查看这些端口的数值（通过 JSON 序列化）。

统一处理所有节点的位姿输入，避免每个节点自己实现字符串解析，保证了代码的简洁性和一致性。

它属于项目的基础设施层，配合 TreeNodesModel 中的类型声明（type="geometry_msgs::msg::PoseStamped_<...>"），构成了一套完整的自定义类型支持体系。*/