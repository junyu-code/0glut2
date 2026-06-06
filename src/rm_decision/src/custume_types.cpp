#include "rm_decision/custume_types.hpp"
#include "rclcpp/rclcpp.hpp"
namespace BT
{

  /*输入：形如 "x,y,z" 的字符串（例如 "1.0,2.0,0.5"）。
  按逗号分割成 3 个部分，依次填入 point.point.x, y, z。
  若分割后数量不为 3，抛出异常。*/
  template <>
  geometry_msgs::msg::PointStamped convertFromString<geometry_msgs::msg::PointStamped>(StringView str)
  {
    const auto parts = BT::splitString(str, ',');
    if (parts.size() != 3)
    {
      throw BT::RuntimeError("invalid input");
    }

    geometry_msgs::msg::PointStamped point;
    point.point.x = convertFromString<double>(parts[0]);
    point.point.y = convertFromString<double>(parts[1]);
    point.point.z = convertFromString<double>(parts[2]);
    return point;
  }

  /*输入：形如 "x,y,z,qx,qy,qz,qw" 的字符串（例如 "1.0,0.0,0.0,0.0,0.0,0.0,1.0"）。
  按逗号分割成 7 个部分，依次填入位置和四元数的分量。
  若数量不为 7，抛出异常。*/
  template <>
  geometry_msgs::msg::PoseStamped convertFromString<geometry_msgs::msg::PoseStamped>(StringView str)
  {
    const auto parts = BT::splitString(str, ',');
    if (parts.size() != 7)
    {
      throw BT::RuntimeError("invalid input");
    }

    geometry_msgs::msg::PoseStamped pose;
    pose.pose.position.x = convertFromString<double>(parts[0]);
    pose.pose.position.y = convertFromString<double>(parts[1]);
    pose.pose.position.z = convertFromString<double>(parts[2]);
    pose.pose.orientation.x = convertFromString<double>(parts[3]);
    pose.pose.orientation.y = convertFromString<double>(parts[4]);
    pose.pose.orientation.z = convertFromString<double>(parts[5]);
    pose.pose.orientation.w = convertFromString<double>(parts[6]);
    return pose;
  }
} // namespace BT

/*行为树引擎通过 convertFromString<PoseStamped> 自动将字符串转为 PoseStamped 对象，填入对应端口。
开发者无需手写冗长的嵌套 XML 结构来传递位姿，提高了行为树配置文件的可读性和编写效率。*/