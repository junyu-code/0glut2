// #include<ros / ros.h>
#include "rclcpp/rclcpp.hpp"

// #include "Serial.h"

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
#include "geometry_msgs/msg/twist.hpp"
#include <bitset> //（树干添加）
#include <string>
#include <chrono>
#include <fstream>
#include <random>

#include "Serial.h"

static std::string SPName = "/dev/ttyACM0";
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
    RmSerial() : Node("serial"), Sp(SPName.c_str(), 32) // 注释掉实际的串口初始化
    {
        // 模拟数据相关的参数和初始化
        ///////////////////////////////////////////////////////////////////////////
        ///////////////////////////////////////////////////////////////////////////
        ///////////////////////////////////////////////////////////////////////////
        // 添加模拟数据标志
        use_simulated_data_ = this->declare_parameter("use_simulated_data", false); // 这里是修改是否使用真假串口,1为使用假串口，0为真串口
        ///////////////////////////////////////////////////////////////////////////
        ///////////////////////////////////////////////////////////////////////////
        ///////////////////////////////////////////////////////////////////////////

        // 如果使用模拟数据，就不初始化真实串口
        if (!use_simulated_data_)
        {
            // 这里可以保留串口初始化，但需要处理异常
            // Sp(SPName.c_str(), 32);
            RCLCPP_INFO(this->get_logger(), "Using real serial port");
        }
        else
        {
            RCLCPP_INFO(this->get_logger(), "Using simulated serial data");
        }

        // 初始化随机数生成器
        random_engine_ = std::default_random_engine(std::chrono::system_clock::now().time_since_epoch().count());
        gyro_distribution_ = std::normal_distribution<double>(0.0, 0.01);
        accel_distribution_ = std::normal_distribution<double>(0.0, 0.1);
        angle_distribution_ = std::uniform_real_distribution<double>(-3.14, 3.14);

        // //实际串口初始化
        // RCLCPP_INFO(this->get_logger(),"Using real serial port:%s",SPName.c_str());

        // 初始化发布器
        Serial_Imu = this->create_publisher<sensor_msgs::msg::Imu>("imu/data_raw", 10);
        Serial_Rm = this->create_publisher<rm_msgs::msg::RmSerial>("/RmSerialData", 10);
        Serial_Sentry = this->create_publisher<rm_msgs::msg::SentrySerial>("/SentrySerial", 10);

        // 创建订阅者 - 使用ROS2风格的QoS配置
        auto qos = rclcpp::QoS(10);

        sub_cmd_vel_ = this->create_subscription<geometry_msgs::msg::Twist>(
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

        RCLCPP_INFO(this->get_logger(), "RmSerial node initialized (Simulated mode: %s)",
                    use_simulated_data_ ? "true" : "false");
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

    // 串口函数（注释掉实际串口）
    SerialPort Sp;

    // 模拟数据相关
    bool use_simulated_data_;
    std::default_random_engine random_engine_;
    std::normal_distribution<double> gyro_distribution_;
    std::normal_distribution<double> accel_distribution_;
    std::uniform_real_distribution<double> angle_distribution_;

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
        // this->declare_parameter("move_flag_inside", SHOOT);
        this->get_parameter("move_flag_inside", move_flag_inside);

        *angle = *autoAngle;
        signal = (int)angle->z;

        // 如果使用模拟数据，只打印不发送
        if (use_simulated_data_)
        {
            RCLCPP_DEBUG(this->get_logger(), "Simulated send: speed(%.2f, %.2f, %.2f), angle(%.2f, %.2f), up_flag=%d, signal=%d, super_speed=%d",
                         speed_x, speed_y, speed_w, angle->x, angle->y, up_flag, signal, super_speed);
        }
        else
        {
            // 真实串口发送代码（注释掉）
            Sp.send_cmdvel(int(speed_x * 100), int(speed_y * 100), int(speed_w * 100), (angle->x * 1000), (angle->y * 1000), 1, up_flag, signal, super_speed);
        }
        cout << "这是自瞄" << endl;
    }
    //------------------------------------------------------------------------------------------

    void up_flag_callback(const std_msgs::msg::Bool::SharedPtr msg)
    {
        up_flag = msg->data;
        cout << "这是上坡标志位：" << up_flag << endl;
    }

    //------------------------------------------------------------------------------------------

    void super_speed_callback(const std_msgs::msg::Bool::SharedPtr msg)
    {
        super_speed = msg->data;
        cout << "这是超级速度：" << super_speed << endl;
    }

    //------------------------------------------------------------------------------------------

    void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        speed_x = msg->linear.x;
        speed_y = msg->linear.y;
        speed_w = msg->angular.z;

        // 如果使用模拟数据，只打印不发送
        if (use_simulated_data_)
        {
            RCLCPP_DEBUG(this->get_logger(), "Simulated cmd_vel: (%.2f, %.2f, %.2f)", speed_x, speed_y, speed_w);
        }
        else
        {
            // 真实串口发送代码（注释掉）
            Sp.send_cmdvel(int(speed_x * 100), int(speed_y * 100), int(speed_w * 100), (angle->x * 1000), (angle->y * 1000), 1, up_flag, signal, super_speed);
        }
        cout << "这是导航" << endl;
    }
    //------------------------------------------------------------------------------------------

    //-------------------------------------生成模拟电控数据模块-------------------------------------
    void GenerateSimulatedData()
    {
        _RmSerialData.clear();

        // 生成完整的19个数据元素，匹配原代码的期望格式
        _RmSerialData = {
            0,                               // [0] roll
            0,                               // [1] pitch
            0,                               // [2] yaw
            0,                               // [3] gyro_x
            0,                               // [4] gyro_y
            0,                               // [5] gyro_z
            0,                               // [6] accel_x
            0,                               // [7] accel_y
            static_cast<int>(-9.8 * 100000), // [8] accel_z

            // 状态位 - 使用位操作设置
            5, // [9] 状态位: 0b101 (阵营b, 哨兵生命true, 启动true)

            // 哨兵相关数据
            'a',  // [10] 目标点/ShootFlag
            330,  // [11] 我方哨兵血量
            1000, // [12] 我方基地血量
            0,    // [13] 补给点占用
            1000, // [14] 敌方前哨站血量
            0,    // [15] 云台手标志
            0,    // [16] 云台手x坐标
            0,    // [17] 云台手y坐标
            50    // [18] 剩余弹量
        };
        cout << "使用了假串口" << endl;
    }
    //---------------------------------------------------------------------------------------

    // 从串口读到的数据进行赋值
    void RmSerialDataInit()
    {
        if (_RmSerialData.size() < 19)
        {
            RCLCPP_WARN(this->get_logger(), "Serial data too short, using default values");
            return;
        }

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

        shootFlag = 'a';

        // 设置哨兵生命状态（修复=为==）
        PubSentrySerial.our_sentry_life = (bit1 == 1);

        // 设置启动标志（修复=为==）
        PubSentrySerial.rm_start = (bit2 == 1);

        std::cout << "串口进入下一次初始化" << std::endl;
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
        PubSerialData.shoot_flag = shootFlag;

        Serial_Rm->publish(PubSerialData);
        Serial_Imu->publish(ImuData);
        Serial_Sentry->publish(PubSentrySerial);

        RCLCPP_DEBUG(this->get_logger(), "Published simulated IMU and serial data");
        std::cout << "串口已经发布,shoot_flag为：" << PubSerialData.shoot_flag << "阵营为：" << PubSerialData.camp << std::endl;
    }

    // 从串口读数据或生成模拟数据
    void ReceiveSerial()
    {
        if (use_simulated_data_)
        {
            // 生成模拟数据
            GenerateSimulatedData();
        }
        else
        {
            // 真实串口读取代码（注释掉）
            Sp.Readcom_imu(39);                // 读串口    32
            _RmSerialData = Sp.Rm_Serial_Data; // 串口赋值
        }

        if (!_RmSerialData.empty())
        {
            RmSerialDataInit();
            PubRmSerialData();
        }
    }

    // 主线
    void Progress()
    {
        ReceiveSerial(); // 接收数据（真实或模拟）
        RCLCPP_DEBUG(this->get_logger(), "Progress function called");
    }

private:
    // 订阅者成员变量
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_cmd_vel_;
    rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr sub_yolov8_data_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_up_flag_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_speed_flag_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    std::cout << "Searching for available serial port..." << std::endl;
    bool hasAvailable = false;

    // 直接检查特定的设备
    std::vector<std::string> possiblePorts = {
        "/dev/ttyACM0",
        "/dev/ttyUSB0",
        "/dev/ttyUSB1",
        "/dev/ttyUSB2",
        "/dev/ttyCH343USB0"};

    for (const auto &port : possiblePorts)
    {
        std::cout << "Checking " << port << " ..." << std::endl;
        if (access(port.c_str(), F_OK) != -1)
        {
            std::cout << "Found serial port: " << port << std::endl;
            SPName = port;
            hasAvailable = true;
            break;
        }
    }

    if (!hasAvailable)
    {
        std::cout << "No available serial port! Using simulated mode." << std::endl;
        // 设置模拟模式
        // 你可以在这里设置参数，让节点使用模拟数据
    }

    auto node = std::make_shared<RmSerial>();

    rclcpp::WallRate rate(100); // 帧数

    while (rclcpp::ok())
    {
        node->Progress();
        rclcpp::spin_some(node);
        rate.sleep();
    }

    rclcpp::shutdown();
    return 0;
}