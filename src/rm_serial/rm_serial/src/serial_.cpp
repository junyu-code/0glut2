// // 决策：自启动开始运行进入自瞄模式，电控选择等5秒自检后发送标志位使烧饼进入导航模式，让烧饼抵达目标点
// //      发送16个包，含标志位--烧饼抵达目标点和未抵达目标点，抵达开启自瞄，未抵达则使用2档模式进行导航
// //      接受32个包，含标志位--1.烧饼进攻对方前哨站 2.烧饼回防前哨站 3.烧饼回到己方哨兵区域

// #include <ros/ros.h>
// #include "Serial.h"
// #include "rm_msgs/RmSerial.h"
// #include "sensor_msgs/Imu.h"
// #include "geometry_msgs/Vector3.h"
// #include "tf2/LinearMath/Quaternion.h"

// using namespace std;
// #define SHOOT 0  //自瞄模式
// #define MOVE 1   //导航模式

// class RmSerial
// {
// public:

//     double pitch, yaw, gyro[3],accel[3];
//     int roll;
//     char camp;
//     int move_flag = SHOOT;  //move_flag 默认开始是自瞄模式  0就是自瞄模式 1就是导航模式
//     int move_flag_inside = SHOOT;  //move_flag 默认开始是自瞄模式  0就是自瞄模式 1就是导航模式
//     vector<int> _RmSerialData;
//     geometry_msgs::Vector3 angle;

//     //串口函数
//     SerialPort Sp;
//     //自定义消息
//     rm_msgs::RmSerial PubSerialData;
//     //Imu消息
//     sensor_msgs::Imu ImuData;
//     //发布方
//     ros::Publisher Serial_Imu;
//     ros::Publisher Serial_Rm;

//     //-------------------------------回调：发送move_base速度模块--------------------------------------
//     float speed_x,speed_y,speed_w;
//     void cmd_vel_callback(const geometry_msgs::Twist::ConstPtr msg)
//     {
//         // move_flag_inside = ros::param::param("move_flag_inside",SHOOT);
//         ros::param::get("move_flag_inside",move_flag_inside);
//         speed_x = msg->linear.x;
//         speed_y = msg->linear.y;
//         speed_w = msg->angular.z;
//         //发速度和角速度给电控
//         if(move_flag_inside == MOVE)
//         {
//             Sp.send_cmdvel(0, 0, int(speed_x*10000),int(speed_y*10000),int(speed_w*10000),move_flag_inside);
//             cout << "move_flag_inside_cmd:" << move_flag_inside << endl;
//         }

//         // ROS_INFO_STREAM("speed_x:"<<msg->linear.x<<"    speed_y:"<<msg->linear.y<<"    speed_w:"<<msg->angular.z);
//     }
//     //------------------------------------------------------------------------------------------

//     //-------------------------------回调：发送自瞄角度模块----------------------------------------
//     void ReceiveYolov8(const geometry_msgs::Vector3ConstPtr autoAngle)
//     {
//         move_flag_inside = ros::param::param("move_flag_inside",SHOOT);
//         angle = *autoAngle;
//         // cout << angle.x << " " << angle.y << endl;
//         if(move_flag_inside == SHOOT)
//         {
//             Sp.send_cmdvel(-(angle.x * 100), angle.y * 100,0,0,0,move_flag_inside);
//             cout << "move_flag_inside_yolox:" << move_flag_inside << endl;
//         }

//     }
//     //------------------------------------------------------------------------------------------

//     RmSerial(ros::NodeHandle &nh):Sp("/dev/ch340", 32)   ///dev/ttyCH343USB0
//     {
//         Serial_Imu = nh.advertise<sensor_msgs::Imu>("imu/data_raw",1000);
//         Serial_Rm  = nh.advertise<rm_msgs::RmSerial>("/RmSerialData",1000);
//     }

//     //-------------------------------------读取电控数据模块-------------------------------------
//     //从串口读到的数据进行赋值
//     void RmSerialDataInit()
//     {
//         roll     = _RmSerialData[0];
//         pitch    = _RmSerialData[1] / 100000.0;
//         yaw      = _RmSerialData[2] / 100000.0;
//         gyro[0]  = _RmSerialData[3] / 100000.0;
//         gyro[1]  = _RmSerialData[4] / 100000.0;
//         gyro[2]  = _RmSerialData[5] / 100000.0;
//         accel[0] = _RmSerialData[6] / 100000.0;
//         accel[1] = _RmSerialData[7] / 100000.0;
//         accel[2] = _RmSerialData[8] / 100000.0;
//         //--------------------------------------阵营判断------------------------------------------------------

//         if(_RmSerialData[9] == 1)
//             camp = 'r';
//         else if(_RmSerialData[9] == 2)
//             camp = 'b';
//         else
//             //cout << "无阵营数据且数据 = " << _RmSerialData[9] << endl;;//main里有默认红方

//         //--------------------------------------模式判断------------------------------------------------------
//         cout << "roll: " << roll << endl;
//         if(roll == 0)
//         {
//             move_flag = SHOOT;
//             ros::param::set("move_flag",move_flag); //自瞄模式
//         }
//         if(roll == 1)
//         {
//             move_flag = MOVE;
//             ros::param::set("move_flag",move_flag); //导航模式
//         }

//         cout << "move_flag: " << move_flag << endl;

//         //--------------------------------------目标点判断------------------------------------------------------
//         if(_RmSerialData[10] == 0)    //0.烧饼回到己方哨兵区域   move_flag 0就是不导航 1就是导航
//         {
//             ros::param::set("target_goal",0);
//             ros::param::set("move_flag",MOVE);
//         }
//         if(_RmSerialData[10] == 1) //1.烧饼进攻对方前哨站
//         {
//             ros::param::set("target_goal",1);
//             ros::param::set("move_flag",MOVE);
//         }
//         if(_RmSerialData[10] == 2) //.烧饼回防前哨站
//         {
//             ros::param::set("target_goal",2);
//         }
//         // cout << "target_goal: " << _RmSerialData[10] << endl;
//         //----------------------------------------------------------------------------------------------------
//     }
//     //---------------------------------------------------------------------------------------

//     //把imu消息和rm消息发布出去
//     void PubRmSerialData()
//     {
//         tf2::Quaternion Q;
//         Q.setRPY(roll, pitch, yaw);
//         ImuData.header.frame_id = "imu_link";
//         ImuData.header.stamp = ros::Time::now();

//         ImuData.orientation.w = PubSerialData.Qw = Q.w();
//         ImuData.orientation.x = PubSerialData.Qx = Q.x();
//         ImuData.orientation.y = PubSerialData.Qy = Q.y();
//         ImuData.orientation.z = PubSerialData.Qz = Q.z();

//         PubSerialData.Roll = roll;
//         PubSerialData.Pitch = pitch;
//         PubSerialData.Yaw = yaw;

//         ImuData.angular_velocity.x = PubSerialData.AngularVelocity_X = gyro[0];
//         ImuData.angular_velocity.y = PubSerialData.AngularVelocity_Y = gyro[1];
//         ImuData.angular_velocity.z = PubSerialData.AngularVelocity_Z = gyro[2];

//         ImuData.linear_acceleration.x = PubSerialData.LinearAcceleration_X = accel[0];
//         ImuData.linear_acceleration.y = PubSerialData.LinearAcceleration_Y = accel[1];
//         ImuData.linear_acceleration.z = PubSerialData.LinearAcceleration_Z = accel[2];

//         PubSerialData.Camp = camp;
//         // PubSerialData.ShootFlag = shootflag;

//         Serial_Rm.publish(PubSerialData);
//         Serial_Imu.publish(ImuData);
//     }
//     //从串口读到的数据
//     void ReceiveSerial()
//     {
//         Sp.Readcom_imu(32);     //读串口
//         _RmSerialData = Sp.Rm_Serial_Data;  //串口赋值
//         if(!_RmSerialData.empty()){
//             RmSerialDataInit();
//             PubRmSerialData();
//         }
//     }

//     //主线
//     void Progress()
//     {
//         //Sp.send_com_test();
//         ReceiveSerial();

//         //cout << angle << endl;
//     }

// };

// int main(int argc, char *argv[])
// {
//     ros::init(argc, argv, "serial");
//     ros::NodeHandle nh;
//     RmSerial rs(nh);
//     //订阅方
//     ros::Subscriber sub_cmd_vel = nh.subscribe("/cmd_vel" ,1000, &RmSerial::cmd_vel_callback,&rs);
//     ros::Subscriber SubYolov8Data = nh.subscribe("/auto_angle",1000,&RmSerial::ReceiveYolov8,&rs);
//     ros::AsyncSpinner spinner(2);
//     spinner.start();

//     while(ros::ok())
//     {
//         rs.Progress();
//         ros::spinOnce();
//     }
//     return 0;
// }
// 决策：自启动开始运行进入自瞄模式，电控选择等5秒自检后发送标志位使烧饼进入导航模式，让烧饼抵达目标点
//      发送16个包，含标志位--烧饼抵达目标点和未抵达目标点，抵达开启自瞄，未抵达则使用2档模式进行导航
//      接受32个包，含标志位--1.烧饼进攻对方前哨站 2.烧饼回防前哨站 3.烧饼回到己方哨兵区域

#include <ros/ros.h>
#include "Serial.h"
#include <std_msgs/Bool.h>
#include <std_msgs/Float32.h>
#include <std_msgs/Int32.h>
#include <iostream>
#include "rm_msgs/RmSerial.h"
#include "rm_msgs/SentrySerial.h"
#include "sensor_msgs/Imu.h"
#include "geometry_msgs/Vector3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "geometry_msgs/TwistStamped.h"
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

class RmSerial
{
public:
    int signal = 0;
    double pitch, yaw, gyro[3], accel[3];
    int roll;
    char camp;
    int move_flag = SHOOT;        // move_flag 默认开始是自瞄模式  0就是自瞄模式 1就是导航模式
    int move_flag_inside = SHOOT; // move_flag 默认开始是自瞄模式  0就是自瞄模式 1就是导航模式
    int arrive = 6;
    vector<int> _RmSerialData;
    geometry_msgs::Vector3 angle;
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
    rm_msgs::RmSerial PubSerialData;
    rm_msgs::SentrySerial PubSentrySerial;
    // Imu消息
    sensor_msgs::Imu ImuData;
    // 发布方
    ros::Publisher Serial_Imu;
    ros::Publisher Serial_Rm;     // rm发过来的数据
    ros::Publisher Serial_Sentry; // 哨兵自己的血量值和弹丸数

    //-------------------------------回调：发送move_base速度模块--------------------------------------

    //-------------------------------回调：发送自瞄角度模块----------------------------------------
    void ReceiveYolov8(const geometry_msgs::Vector3ConstPtr autoAngle)
    {
        move_flag_inside = ros::param::param("move_flag_inside", SHOOT);
        angle = *autoAngle;
        signal = (int)angle.z;

        Sp.send_cmdvel(int(speed_x * 100), int(speed_y * 100), int(speed_w * 100), (angle.x * 1000), (angle.y * 1000), 1, up_flag, signal, super_speed);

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

    void up_flag_callback(const std_msgs::Int32::ConstPtr &msg)
    {
        up_flag = msg->data;
    }

    //------------------------------------------------------------------------------------------

    void super_speed_callback(const std_msgs::Int32::ConstPtr &msg)
    {
        super_speed = msg->data;
    }

    //------------------------------------------------------------------------------------------

    void cmd_vel_callback(const geometry_msgs::TwistStamped::ConstPtr &msg)
    {
        // move_flag_inside = ros::param::param("move_flag_inside",SHOOT);
        /*      ros::param::get("move_flag_inside",move_flag_inside); */
        speed_x = msg->twist.linear.x;
        speed_y = msg->twist.linear.y;
        speed_w = msg->twist.angular.z;
        Sp.send_cmdvel(int(speed_x * 100), int(speed_y * 100), int(speed_w * 100), (angle.x * 1000), (angle.y * 1000), 1, up_flag, signal, super_speed);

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
    RmSerial(ros::NodeHandle &nh) : Sp(SPName.c_str(), 32) // FIXME
    {
        Serial_Imu = nh.advertise<sensor_msgs::Imu>("imu/data", 1000);
        Serial_Rm = nh.advertise<rm_msgs::RmSerial>("/RmSerialData", 1000);
        Serial_Sentry = nh.advertise<rm_msgs::SentrySerial>("/SentrySerial", 1000);
    }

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

        //(24.3.8, 22:42 新增)
        //----------------------------------------------------------------------------------（树干注释）
        // PubSentrySerial.OurSentryHp=_RmSerialData[11];                 //哨兵血量
        // PubSentrySerial.OurBaseHp=_RmSerialData[12];                   //基地血量
        //----------------------------------------------------------------------------------（树干注释）
        // SentryHp.data=_RmSerialData[11];                 //哨兵血量
        // BaseHp.data=_RmSerialData[12];                   //基地血量

        // for(auto i:_RmSerialData)
        // {
        //     cout<<"         "<<i/100000<<"  ###############"<<endl;
        // }

        //------------------------------------------------------------------------------------------（树干添加）
        std::bitset<8> binary_representation(_RmSerialData[9]);
        // 提取最后三位（bit2, bit1, bit0）
        int bit2 = static_cast<int>(binary_representation[2]); // 第3位 → int
        int bit1 = static_cast<int>(binary_representation[1]); // 第2位 → int
        int bit0 = static_cast<int>(binary_representation[0]); // 第1位 → int

        // 设置阵营
        camp = (bit0 == 0) ? 'r' : 'b';

        // 设置哨兵生命状态（修复=为==）
        PubSentrySerial.OurSentryLife = (bit1 == 1);

        // 设置启动标志（修复=为==）
        PubSentrySerial.Rm_start = (bit2 == 1);
    }
    //---------------------------------------------------------------------------------------

    // 把imu消息和rm消息发布出去
    void PubRmSerialData()
    {
        tf2::Quaternion Q;
        Q.setRPY(roll, pitch, yaw);
        ImuData.header.frame_id = "imu_link";
        ImuData.header.stamp = ros::Time::now();

        ImuData.orientation.w = PubSerialData.Qw = Q.w();
        ImuData.orientation.x = PubSerialData.Qx = Q.x();
        ImuData.orientation.y = PubSerialData.Qy = Q.y();
        ImuData.orientation.z = PubSerialData.Qz = Q.z();

        PubSerialData.Roll = roll;
        PubSerialData.Pitch = pitch;
        PubSerialData.Yaw = yaw;

        ImuData.angular_velocity.x = PubSerialData.AngularVelocity_X = gyro[0];
        ImuData.angular_velocity.y = PubSerialData.AngularVelocity_Y = gyro[1];
        ImuData.angular_velocity.z = PubSerialData.AngularVelocity_Z = gyro[2];

        ImuData.linear_acceleration.x = PubSerialData.LinearAcceleration_X = accel[0];
        ImuData.linear_acceleration.y = PubSerialData.LinearAcceleration_Y = accel[1];
        ImuData.linear_acceleration.z = PubSerialData.LinearAcceleration_Z = accel[2];

        PubSerialData.Camp = camp;
        // PubSerialData.ShootFlag = shootflag;

        Serial_Rm.publish(PubSerialData);
        Serial_Imu.publish(ImuData);
        Serial_Sentry.publish(PubSentrySerial);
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

        // cout << angle << endl;
    }
};

int main(int argc, char *argv[])
{
    ros::init(argc, argv, "serial");
    ros::NodeHandle nh;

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

    RmSerial rs(nh);

    // 订阅方
    ros::Subscriber sub_cmd_vel = nh.subscribe("/cmd_vel", 1000, &RmSerial::cmd_vel_callback, &rs);
    ros::Subscriber SubYolov8Data = nh.subscribe("/auto_angle", 1000, &RmSerial::ReceiveYolov8, &rs);
    ros::Subscriber sub_up_flag = nh.subscribe("/up_flag", 1000, &RmSerial::up_flag_callback, &rs);
    ros::Subscriber sub_speed_flag = nh.subscribe("/super_speed", 1000, &RmSerial::super_speed_callback, &rs);
    ros::AsyncSpinner spinner(2); // 启用2个线程来回调
    spinner.start();

    ros::Rate rate(10);
    while (ros::ok())
    {

        rs.Progress();

        ros::spinOnce();
    }
    return 0;
}
