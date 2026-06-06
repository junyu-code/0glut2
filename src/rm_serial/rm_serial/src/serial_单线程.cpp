// ROS2 版本 - 单线程串口节点
// 决策：自启动开始运行进入自瞄模式，电控选择等5秒自检后发送标志位使烧饼进入导航模式等

#include "rclcpp/rclcpp.hpp"
#include "Serial.h"
#include "rm_msgs/msg/rm_serial.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "tf2/LinearMath/Quaternion.h"

using namespace std;

#define SHOOT 0  // 自瞄模式
#define MOVE  1  // 导航模式

class RmSerialNode : public rclcpp::Node
{
public:
    double pitch, yaw, gyro[3], accel[3];
    int roll;
    char camp;
    int move_flag = SHOOT;        // 当前模式（参数）
    int move_flag_inside = SHOOT; // 内部标志（参数）
    vector<int> _RmSerialData;
    geometry_msgs::msg::Vector3 angle;

    // 串口对象
    SerialPort Sp;

    // 消息发布者
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr Serial_Imu;
    rclcpp::Publisher<rm_msgs::msg::RmSerial>::SharedPtr Serial_Rm;

    // 速度控制变量
    float speed_x, speed_y, speed_w;

    // 构造函数
    RmSerialNode(const string &serial_port = "/dev/ch340")
        : Node("serial_node"), Sp(serial_port.c_str(), 32)
    {
        // 声明并初始化 ROS2 参数（保持与原 ROS1 参数服务器兼容）
        this->declare_parameter<int>("move_flag", SHOOT);
        this->declare_parameter<int>("move_flag_inside", SHOOT);
        this->declare_parameter<int>("target_goal", 0);
        this->declare_parameter<int>("roll", 0);  // 原代码中 roll 来自串口，但也作为参数存放

        // 获取初始参数值
        this->get_parameter("move_flag", move_flag);
        this->get_parameter("move_flag_inside", move_flag_inside);

        // 创建发布者
        Serial_Imu = this->create_publisher<sensor_msgs::msg::Imu>("imu/data_raw", 1000);
        Serial_Rm  = this->create_publisher<rm_msgs::msg::RmSerial>("/RmSerialData", 1000);

        // 创建订阅者
        sub_cmd_vel_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", 1000,
            std::bind(&RmSerialNode::cmd_vel_callback, this, std::placeholders::_1));
        sub_auto_angle_ = this->create_subscription<geometry_msgs::msg::Vector3>(
            "/auto_angle", 1000,
            std::bind(&RmSerialNode::ReceiveYolov8, this, std::placeholders::_1));
    }

private:
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_cmd_vel_;
    rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr sub_auto_angle_;

    // 速度回调（来自 move_base）
    void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        // 获取当前内部模式标志（可能被外部参数更新）
        this->get_parameter("move_flag_inside", move_flag_inside);

        speed_x = msg->linear.x;
        speed_y = msg->linear.y;
        speed_w = msg->angular.z;

        if (move_flag_inside == MOVE)
        {
            Sp.send_cmdvel(0, 0, int(speed_x * 10000), int(speed_y * 10000), int(speed_w * 10000), move_flag_inside);
            RCLCPP_INFO(this->get_logger(), "move_flag_inside_cmd: %d", move_flag_inside);
        }
    }

    // 自瞄角度回调
    void ReceiveYolov8(const geometry_msgs::msg::Vector3::SharedPtr autoAngle)
    {
        this->get_parameter("move_flag_inside", move_flag_inside);
        angle = *autoAngle;

        if (move_flag_inside == SHOOT)
        {
            Sp.send_cmdvel(-(angle.x * 100), angle.y * 100, 0, 0, 0, move_flag_inside);
            RCLCPP_INFO(this->get_logger(), "move_flag_inside_yolox: %d", move_flag_inside);
        }
    }

    // 从串口读取并解析数据
    void ReceiveSerial()
    {
        Sp.Readcom_imu(32);                      // 读取32字节
        _RmSerialData = Sp.Rm_Serial_Data;
        if (!_RmSerialData.empty())
        {
            RmSerialDataInit();
            PubRmSerialData();
        }
    }

    // 解析串口数据
    void RmSerialDataInit()
    {
        roll     = _RmSerialData[0];
        pitch    = _RmSerialData[1] / 100000.0;
        yaw      = _RmSerialData[2] / 100000.0;
        gyro[0]  = _RmSerialData[3] / 100000.0;
        gyro[1]  = _RmSerialData[4] / 100000.0;
        gyro[2]  = _RmSerialData[5] / 100000.0;
        accel[0] = _RmSerialData[6] / 100000.0;
        accel[1] = _RmSerialData[7] / 100000.0;
        accel[2] = _RmSerialData[8] / 100000.0;

        // 阵营判断
        if (_RmSerialData[9] == 1)
            camp = 'r';
        else if (_RmSerialData[9] == 2)
            camp = 'b';

        // 模式判断（根据 roll 值）
        RCLCPP_INFO(this->get_logger(), "roll: %d", roll);
        if (roll == 0)
        {
            move_flag = SHOOT;
            this->set_parameter(rclcpp::Parameter("move_flag", move_flag));
        }
        if (roll == 1)
        {
            move_flag = MOVE;
            this->set_parameter(rclcpp::Parameter("move_flag", move_flag));
        }
        RCLCPP_INFO(this->get_logger(), "move_flag: %d", move_flag);

        // 目标点判断
        if (_RmSerialData[10] == 0)   // 回到己方哨兵区域
        {
            this->set_parameter(rclcpp::Parameter("target_goal", 0));
            this->set_parameter(rclcpp::Parameter("move_flag", MOVE));
        }
        else if (_RmSerialData[10] == 1) // 进攻对方前哨站
        {
            this->set_parameter(rclcpp::Parameter("target_goal", 1));
            this->set_parameter(rclcpp::Parameter("move_flag", MOVE));
        }
        else if (_RmSerialData[10] == 2) // 回防前哨站
        {
            this->set_parameter(rclcpp::Parameter("target_goal", 2));
            // 注意：原代码未在此处设置 move_flag，保留原样
        }
    }

    // 发布 IMU 和自定义消息
    void PubRmSerialData()
    {
        auto imu_msg = std::make_shared<sensor_msgs::msg::Imu>();
        auto rm_msg  = std::make_shared<rm_msgs::msg::RmSerial>();

        tf2::Quaternion Q;
        Q.setRPY(roll, pitch, yaw);

        imu_msg->header.frame_id = "imu_link";
        imu_msg->header.stamp = this->now();

        imu_msg->orientation.w = rm_msg->qw = Q.w();
        imu_msg->orientation.x = rm_msg->qx = Q.x();
        imu_msg->orientation.y = rm_msg->qy = Q.y();
        imu_msg->orientation.z = rm_msg->qz = Q.z();

        rm_msg->roll  = roll;
        rm_msg->pitch = pitch;
        rm_msg->yaw   = yaw;

        imu_msg->angular_velocity.x = rm_msg->angular_velocity_x = gyro[0];
        imu_msg->angular_velocity.y = rm_msg->angular_velocity_y = gyro[1];
        imu_msg->angular_velocity.z = rm_msg->angular_velocity_z = gyro[2];

        imu_msg->linear_acceleration.x = rm_msg->linear_acceleration_x = accel[0];
        imu_msg->linear_acceleration.y = rm_msg->linear_acceleration_y = accel[1];
        imu_msg->linear_acceleration.z = rm_msg->linear_acceleration_z = accel[2];

        rm_msg->camp = camp;

        Serial_Rm->publish(*rm_msg);
        Serial_Imu->publish(*imu_msg);
    }

public:
    // 主循环入口（由 main 调用）
    void Progress()
    {
        ReceiveSerial();
    }
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<RmSerialNode>("/dev/ch340");  // 可根据需要修改串口路径

    // 单线程循环：手动调用 spin_some 处理回调，同时执行 Progress
    while (rclcpp::ok())
    {
        node->Progress();                // 读取串口并发布数据
        rclcpp::spin_some(node);        // 处理订阅话题的回调
        // 简单控制循环频率，避免过高 CPU 占用
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    rclcpp::shutdown();
    return 0;
}