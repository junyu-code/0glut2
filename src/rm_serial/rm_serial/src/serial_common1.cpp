// #include<ros / ros.h>
#include "rclcpp/rclcpp.hpp"

#include "Serial.h"

// #include <std_msgs/Bool.h>
#include "std_msgs/msg/bool.hpp"

// #include <std_msgs/Float32.h>
#include "std_msgs/msg/float32.hpp"

// #include <std_msgs/Int32.h>
#include "std_msgs/msg/int32.hpp"

#include <iostream>

// #include "rm_msgs/RmSerial.h"
#include "rm_msgs/msg/rm_serial.hpp"

// #include "rm_msgs/SentrySerial.h"
#include "rm_msgs/msg/sentry_serial.hpp"

// #include "sensor_msgs/Imu.h"
#include "sensor_msgs/msg/imu.hpp"

// #include "geometry_msgs/Vector3.h"
#include "geometry_msgs/msg/vector3.hpp"

// #include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

// #include "geometry_msgs/TwistStamped.h"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include <bitset> //（树干添加）
#include <string>
#include <chrono>
#include <fstream>
static std::string SPName = "/dev/ttyUSB0";
constexpr char *SerialPrefix = "/dev/";
const std::string Prefix[] = {"ttyUSB", "ttyACM", "ttyCH343USB"};
constexpr int Upper = 10;
constexpr int Lower = 0;

using namespace std;
#define SHOOT 0 // 自瞄模式
#define MOVE 1  // 导航模式
float speed_x, speed_y, speed_w;
int up_flag = 0;
int super_speed = 1;

class RmSerial : public rclcpp::Node
{
public:
    RmSerial() : Node("serial_node"), Sp(SPName.c_str(), 32)
    {
        // 初始化发布器
        Serial_Imu = this->create_publisher<sensor_msgs::msg::Imu>("imu/data_raw", 10);
        Serial_Rm = this->create_publisher<rm_msgs::msg::RmSerial>("/RmSerialData", 10);
        Serial_Sentry = this->create_publisher<rm_msgs::msg::SentrySerial>("/SentrySerial", 10);

        // 创建订阅者 - 使用ROS2风格的QoS配置
        auto qos = rclcpp::QoS(10);

        sub_cmd_vel_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
            "/cmd_vel", qos, std::bind(&RmSerial::cmd_vel_callback, this, std::placeholders::_1));

        sub_yolov8_data_ = this->create_subscription<geometry_msgs::msg::Vector3>(
            "/auto_angle", qos, std::bind(&RmSerial::ReceiveYolov8, this, std::placeholders::_1));

        sub_up_flag_ = this->create_subscription<std_msgs::msg::Bool>(
            "/up_flag", qos, std::bind(&RmSerial::up_flag_callback, this, std::placeholders::_1));

        sub_speed_flag_ = this->create_subscription<std_msgs::msg::Bool>(
            "/super_speed", qos, std::bind(&RmSerial::super_speed_callback, this, std::placeholders::_1));

        angle = std::make_shared<geometry_msgs::msg::Vector3>();
        angle->x = 1.0;
        angle->y = 1.0;
        angle->z = 1.0;

        RCLCPP_INFO(this->get_logger(), "RmSerial node initialized");
    }

    int signal = 0;
    double pitch, yaw, gyro[3], accel[3];
    int roll;
    char camp;
    int move_flag = SHOOT;        // move_flag 默认开始是自瞄模式  0就是自瞄模式 1就是导航模式
    int move_flag_inside = SHOOT; // move_flag 默认开始是自瞄模式  0就是自瞄模式 1就是导航模式
    int arrive = 6;
    vector<int> _RmSerialData;
    geometry_msgs::msg::Vector3::SharedPtr angle;
    char shootFlag;

    float Our_SentryHp;   // 我方哨兵当前血量
    float Enemy_SentryHp; // 敌方哨兵当前血量

    float Our_BaseHp;   // 我方基地当前血量
    float Enemy_BaseHp; // 敌方基地当前血量

    float Our_OutPostHp;   // 我方前哨站当前血量
    float Enemy_OutPostHp; // 敌方前哨站当前血量

    float Holder_Point_X; // 云台手发的X坐标
    float Holder_Point_Y; // 云台手发的Y坐标

    bool HolderFlag; // 判断云台手是否发布了数据

    // 串口函数
    SerialPort Sp;
    // 自定义消息
    rm_msgs::msg::RmSerial PubSerialData;
    rm_msgs::msg::SentrySerial PubSentrySerial;
    // Imu消息
    sensor_msgs::msg::Imu ImuData;
    // 发布方
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr Serial_Imu;
    rclcpp::Publisher<rm_msgs::msg::RmSerial>::SharedPtr Serial_Rm;
    rclcpp::Publisher<rm_msgs::msg::SentrySerial>::SharedPtr Serial_Sentry; // 哨兵自己的血量值和弹丸数

    //-------------------------------回调：发送move_base速度模块--------------------------------------

    //-------------------------------回调：发送自瞄角度模块----------------------------------------
    void ReceiveYolov8(const geometry_msgs::msg::Vector3::SharedPtr autoAngle)
    {
        this->declare_parameter("move_flag_inside", SHOOT);
        this->get_parameter("move_flag_inside", move_flag_inside);

        *angle = *autoAngle;
        signal = (int)angle->z;

        Sp.send_cmdvel(int(speed_x * 100), int(speed_y * 100), int(speed_w * 100), (angle->x * 1000), (angle->y * 1000), 1, up_flag, signal, super_speed); // 这是最后发给电控的数据

        // cout << angle.x << " " << angle.y << endl;
        /*         if(move_flag_inside == SHOOT)
                { */
        // Sp.Sendcom(angle.x * 100, angle.y * 100);
        // Sp.send_cmdvel(int(speed_x*1000), int(speed_y*1000), int(speed_w*1000), -(angle.x * 1000), angle.y * 1000, 1);

        // Sp.send_cmdvel(int(speed_x*100), int(speed_y*100), int(speed_w*100), -(angle.x * 1000), (angle.y* 1000), 1,signal);
        /* Sp.send_cmdvel(int(speed_x*100), int(speed_y*100), int(speed_w*100), 0, 0, 1);
        cout<<"                          目标x:   "<<speed_x<<"   目标y:    "<<speed_y<<endl; */

        // cout<<"                          目标angle.x :   "<<angle.x <<"   目标angle.y :    "<<angle.y <<endl;
        /* cout << "move_flag_inside_yolox:" << move_flag_inside << endl; */
        /*         } */
    }
    //------------------------------------------------------------------------------------------

    void up_flag_callback(const std_msgs::msg::Bool::SharedPtr msg)
    {
        up_flag = msg->data;
    }

    //------------------------------------------------------------------------------------------

    void super_speed_callback(const std_msgs::msg::Bool::SharedPtr msg)
    {
        super_speed = msg->data;
    }

    //------------------------------------------------------------------------------------------

    void cmd_vel_callback(const geometry_msgs::msg::TwistStamped::SharedPtr msg)
    {
        // move_flag_inside = ros::param::param("move_flag_inside",SHOOT);
        /*      ros::param::get("move_flag_inside",move_flag_inside); */
        speed_x = msg->twist.linear.x;
        speed_y = msg->twist.linear.y;
        speed_w = msg->twist.angular.z;
        Sp.send_cmdvel(int(speed_x * 100), int(speed_y * 100), int(speed_w * 100), (angle->x * 1000), (angle->y * 1000), 1, up_flag, signal, super_speed);

        // 发速度和角速度给电控
        //  if(move_flag_inside == MOVE)
        //  {
        //      //Sp.send_cmdvel(int(speed_x*10000)*1.7,int(speed_y*10000)*1.7,int(speed_w*10000)*1.5,move_flag_inside);
        //      cout << "move_flag_inside_cmd:" << move_flag_inside << endl;
        //  }

        // ROS_INFO_STREAM("speed_x:"<<msg->linear.x<<"    speed_y:"<<msg->linear.y<<"    speed_w:"<<msg->angular.z);
    }
    //------------------------------------------------------------------------------------------

    /// dev/ttyACM0      /dev/ttyprintk      /dev/ttyCH343USB0
    // RmSerial(rclcpp::NodeHandle &nh) : Sp(SPName.c_str(), 32) // FIXME
    // {
    //     Serial_Imu = nh.advertise<sensor_msgs::Imu>("imu/data_raw", 1000);
    //     Serial_Rm = nh.advertise<rm_msgs::RmSerial>("/RmSerialData", 1000);
    //     Serial_Sentry = nh.advertise<rm_msgs::SentrySerial>("/SentrySerial", 1000);
    // }

    //-------------------------------------读取电控数据模块-------------------------------------
    // 从串口读到的数据进行赋值
    void RmSerialDataInit()
    {
        roll = _RmSerialData[0] / 100000.0;
        pitch = _RmSerialData[1] / 100000.0;
        yaw = _RmSerialData[2] / 100000.0;
        gyro[0] = _RmSerialData[3] / 100000.0;
        gyro[1] = _RmSerialData[4] / 100000.0;
        gyro[2] = _RmSerialData[5] / 100000.0;
        accel[0] = _RmSerialData[6] / 100000.0;
        accel[1] = _RmSerialData[7] / 100000.0;
        accel[2] = _RmSerialData[8] / 100000.0;

        std::bitset<8> binary_representation(_RmSerialData[9]);
        // 提取最后三位（bit2, bit1, bit0）
        int bit2 = static_cast<int>(binary_representation[2]); // 第3位 → int
        int bit1 = static_cast<int>(binary_representation[1]); // 第2位 → int
        int bit0 = static_cast<int>(binary_representation[0]); // 第1位 → int

        // 设置阵营
        camp = (bit0 == 0) ? 'r' : 'b';

        // 设置哨兵生命状态（修复=为==）
        PubSentrySerial.our_sentry_life = (bit1 == 1);

        // 设置启动标志（修复=为==）
        PubSentrySerial.rm_start = (bit2 == 1);
    }
    //---------------------------------------------------------------------------------------

    // 把imu消息和rm消息发布出去
    void PubRmSerialData()
    {

        tf2::Quaternion Q;
        Q.setRPY(roll, pitch, yaw);
        ImuData.header.frame_id = "imu_link";
        ImuData.header.stamp = this->now();

        ImuData.orientation.w = PubSerialData.qw = Q.w();
        ImuData.orientation.x = PubSerialData.qx = Q.x();
        ImuData.orientation.y = PubSerialData.qy = Q.y();
        ImuData.orientation.z = PubSerialData.qz = Q.z();

        PubSerialData.roll = roll;
        PubSerialData.pitch = pitch;
        PubSerialData.yaw = yaw;

        ImuData.angular_velocity.x = PubSerialData.angular_velocity_x = gyro[0];
        ImuData.angular_velocity.y = PubSerialData.angular_velocity_y = gyro[1];
        ImuData.angular_velocity.z = PubSerialData.angular_velocity_z = gyro[2];

        ImuData.linear_acceleration.x = PubSerialData.linear_acceleration_x = accel[0];
        ImuData.linear_acceleration.y = PubSerialData.linear_acceleration_y = accel[1];
        ImuData.linear_acceleration.z = PubSerialData.linear_acceleration_z = accel[2];

        PubSerialData.camp = camp;
        // PubSerialData.ShootFlag = shootflag;

        Serial_Rm->publish(PubSerialData);
        Serial_Imu->publish(ImuData);
        Serial_Sentry->publish(PubSentrySerial);
    }

    // 从串口读到的数据
    void ReceiveSerial()
    {

        Sp.Readcom_imu(39); // 读串口    32

        _RmSerialData = Sp.Rm_Serial_Data; // 串口赋值
        if (!_RmSerialData.empty())
        {

            // cout<<"************** 从串口读取到数据包  ***********"<<endl;

            RmSerialDataInit();
            PubRmSerialData();
        }
    }

    // 主线
    void Progress()
    {
        // Sp.send_com_test();
        ReceiveSerial(); // 读取电控数据模块
        RCLCPP_DEBUG(this->get_logger(), "Progress function called");
        // cout << angle << endl;
    }

private:
    // 订阅者成员变量
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr sub_cmd_vel_;
    rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr sub_yolov8_data_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_up_flag_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_speed_flag_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    // 查找串口
    std::cout << "Searching for available serial port..." << std::endl;
    bool hasAvailable = false;
    for (int ii = 0; ii < 3; ii++)
    {
        for (int i = Lower; i < Upper; i++)
        {
            SPName = SerialPrefix + *(Prefix + ii) + std::to_string(i);
            std::cout << "Serching " << SPName << " ...                    \r";
            if (ifstream(SPName.c_str()).good())
            {
                std::cout << "Serching " << SPName << " exist!                 \r";
                hasAvailable = true;
                break;
            }
            std::cout << "Serching " << SPName << " not exist!              \r";
        }
        if (hasAvailable)
            break;
    }
    std::cout << std::endl;
    if (!hasAvailable)
    {
        std::cout << "No available serial port!" << std::endl;
        std::cout << "Process will be shutdown after 3 second!" << std::endl;
        std::this_thread::sleep_for(std::chrono::milliseconds(3000));
        return -1;
    }
    std::cout << "Have one serial matched:" << SPName << std::endl;

    auto node = std::make_shared<RmSerial>();

    RCLCPP_INFO(node->get_logger(), "Serial node started with port: %s", SPName.c_str());

    // 使用ROS 2的spin代替原有的循环[5,10](@ref)
    // 如果需要保持原有的循环逻辑，可以使用以下方式：
    rclcpp::WallRate rate(10); // 10Hz

    while (rclcpp::ok())
    {
        node->Progress();
        rclcpp::spin_some(node);
        rate.sleep();
    }

    rclcpp::shutdown();
    return 0;
}