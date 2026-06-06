#ifndef _SERIAL_H
#define _SERIAL_H

#include <iostream>
#include <vector>
#include <boost/asio.hpp>
#include <boost/bind.hpp>
#include <chrono> //计时
// #include <geometry_msgs/Twist.h>//定义了线性和角速度的运动控制信息

using namespace std;
using namespace boost::asio;

#define FRAME_HEAD 0xFC
#define FRAME_END 0xFD
#define MSG_IMU 0x40
#define IMU_LEN 0x38
#define AHRS_LEN 0x30
#define MSG_AHRS 0x41
#define MY_PI 3.1415926535

class SerialPort
{
public:
	io_service m_IoService; // 用于处理异步操作的事件循环

	boost::system::error_code ec; // 用于存储错误代码

	serial_port m_serialPort; // 串口对象

	int flag, open_flag, buffer_flag; // 标志位，用于控制程序流程

	double quat[4], gyro[3], accel[3]; // 用于存储四元数、陀螺仪和加速度计数据
	vector<unsigned char> data_read;   // 用于存储读取的数据
	vector<unsigned char> buffer_data; // 用于存储缓冲的数据
	int count;						   // 计数器
	float Heading, Pitch, Roll;		   // 用于存储欧拉角
	float heading, pitch, roll;		   // 用于存储处理后的角度值?
	float Qw, Qx, Qy, Qz;			   // 四元数分量
	long long int Timestamp;		   // 时间戳
	unsigned char data_one;			   // 单个字节数据

	vector<vector<int>> Angle;
	vector<int> Rm_Serial_Data;

	SerialPort(const char *dev_name, int paket_len); // 构造函数，初始化串口设备

	vector<vector<int>> Get_Pitch_Yaw(vector<unsigned char> &_data); // 解析俯仰角和偏航角

	vector<vector<int>> Get_P_Y_R(vector<unsigned char> &_data); // 解析俯仰角、偏航角和滚转角

	vector<int> Get_Imu_C_Dj(vector<unsigned char> &_data); // 解析IMU数据

	bool Readcom(); // 读取串口数据

	bool Readcom_imu(int data_len); // 取IMU数据

	void readn100(unsigned char *data, bool *isuseful); // 读取特定格式的数据

	long long timestamp(unsigned char data_1, unsigned char data_2, unsigned char data_3, unsigned char data_4, unsigned char data_5, unsigned char data_6, unsigned char data_7, unsigned char data_8); // 转换时间戳

	float data_trans(unsigned char data_1, unsigned char data_2, unsigned char data_3, unsigned char data_4); // 转换数据

	void readcomn100(); // 读取并处理N100协议的数据

	void ProtolOfSerial(int euler_angle[3], int angular_velocity[3], int accelerated_velocity[3], char camp, char shoot_flag);

	void send_com_test();

	void send_cmdvel(int lx, int ly, int wz, int tp, int ty, int flag, int fly_flag, int signal, int super_speed);

	long long timestamp(unsigned char Data_1, unsigned char Data_2, unsigned char Data_3, unsigned char Data_4);
};

// #define NO 9999999

// 判断串口是否正常开启
SerialPort::SerialPort(const char *dev_name, int paket_len) : m_serialPort(m_IoService), data_read(paket_len)
{
	buffer_flag = 0;
	flag = 0;

	// 直接等于不就好了吗？
	flag |= m_serialPort.open(dev_name, ec).failed();

	flag |= m_serialPort.set_option(serial_port::baud_rate(115200), ec).failed();
	flag |= m_serialPort.set_option(serial_port::flow_control(serial_port::flow_control::none), ec).failed();
	flag |= m_serialPort.set_option(serial_port::parity(serial_port::parity::none), ec).failed();
	flag |= m_serialPort.set_option(serial_port::stop_bits(serial_port::stop_bits::one), ec).failed();
	flag |= m_serialPort.set_option(serial_port::character_size(8), ec).failed();

	if (flag)
	{
		cout << "Serial port opening failure" << endl;
		open_flag = 1;
		exit(-1);
	}
	else
	{
		cout << "Serial port opening successfully!" << endl;
	}
}

// 串口发送函数
void SerialPort::send_cmdvel(int lx, int ly, int wz, int tp, int ty, int flag, int up_flag, int signal, int super_speed) // FIXME
{
	// 创建数据包
	unsigned char data_write[16] = {0xFF, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0xFE}; // 16字节
	/*帧头-P轴高-P轴低-Y轴高-Y轴低-视标--无---无--X线高-X线低-Y线高-Y线低-z角高-z角低-杂--帧尾*/
	/*00---01---02----03---04---05---06---07---08---09---10---11---12---13---14--15*/

	data_write[5] = signal;		 // 5---视觉标志位
	data_write[14] = up_flag;	 // 14---前哨站，小陀螺，4上坡
	data_write[6] = super_speed; // 6---超电

	//-------------------------------------------------------------------------------------------------------------------------
	// cout<<"---------------	data_write:	"<<int(data_write[5])<<"	---------------------	Yaw	:	"<<ty<<"	------------------"<<endl;

	int high_pitch = 0; // 1
	int low_pitch = 0;	// 2
	int high_yaw = 0;	// 3
	int low_yaw = 0;	// 4
	// 定义高八位第八位

	/*************线速度高位低位**************/
	int line_high_x = 0; // 8
	int line_low_x = 0;	 // 9
	int line_high_y = 0; // 10
	int line_low_y = 0;	 // 11
	/*************角速度高位低位**************/
	int angular_high_z = 0; // 12
	int angular_low_z = 0;	// 13
	/*************P-Y转角高位低位**************/
	int turn_high_p = 0;
	int turn_low_p = 0;
	int turn_high_y = 0;
	int turn_low_y = 0;
	if (flag == 0)
	{
	}

	else
	{
		if (lx >= 0)
		{
			line_high_x = lx >> 8; // 保留高八位
			line_low_x = lx & 255; // 保留低八位
		}
		else
		{
			lx = -lx;			   // 二进制负数在计算机中表示补码，将负的变成正的，方便计算
			line_high_x = lx >> 8; // 保留高八位
			line_low_x = lx & 255; // 保留低八位
			line_high_x += 128;	   // 最后在末尾加上1，标明该数据为负数
		}
		if (ly >= 0)
		{
			line_high_y = ly >> 8; // 保留高八位
			line_low_y = ly & 255; // 保留低八位
		}
		else
		{
			ly = -ly;			   // 二进制负数在计算机中表示补码，将负的变成正的，方便计算
			line_high_y = ly >> 8; // 保留高八位
			line_low_y = ly & 255; // 保留低八位
			line_high_y += 128;	   // 最后在末尾加上1，标明该数据为负数
		}

		if (wz >= 0)
		{
			angular_high_z = wz >> 8;
			angular_low_z = wz & 255;
		}
		else
		{
			wz = -wz;
			angular_high_z = wz >> 8;
			angular_low_z = wz & 255;
			angular_high_z += 128;
		}
		/*-------------------线速度，角速度数据存入包-----------------------*/
		data_write[8] = line_high_x;
		data_write[9] = line_low_x;
		data_write[10] = line_high_y;
		data_write[11] = line_low_y;
		data_write[12] = angular_high_z;
		data_write[13] = angular_low_z;

		if (tp >= 0)
		{
			turn_high_p = tp >> 8;
			turn_low_p = tp & 255;
		}
		else
		{
			tp = -tp;
			turn_high_p = tp >> 8;
			turn_low_p = tp & 255;
			turn_high_p += 128;
		}
		if (ty >= 0)
		{
			turn_high_y = ty >> 8;
			turn_low_y = ty & 255;
		}
		else
		{
			ty = -ty;
			turn_high_y = ty >> 8;
			turn_low_y = ty & 255;
			turn_high_y += 128;
		}

		/*-------------------P-Y轴偏角数据传入数据包-----------------------*/
		data_write[1] = turn_high_p;
		data_write[2] = turn_low_p;
		data_write[3] = turn_high_y;
		data_write[4] = turn_low_y;
	}

	// 写入串口
	//  cout<<"***************************************"<<endl;
	//  cout<<" **************   lx      "<<lx<<"   ly   "<<ly<<"  wz  "<<wz<<"   tp  "<<tp<<"  ty  "<<ty<<"        ******************"<<endl;

	size_t len_write = this->m_serialPort.write_some(buffer(data_write), ec);

	if (ec)
	{
		cout << "m_serialport.write_some fail " << endl;
	}
	else
	{
		cout << "m_serialport.write_some success " << endl;
	}
}

vector<vector<int>> SerialPort::Get_Pitch_Yaw(vector<unsigned char> &_data)
{
	vector<vector<int>> angle_temp;
	vector<int> temp;
	int pitch, yaw;

	if (_data[0] == 0xFF && _data[5] == 0x01 && _data[6] == 0x00 && _data[7] == 0xFE && _data.size() == 8)
	{
		// ���p
		if ((_data[1] & 0x80) == 0x80)
		{
			pitch = -((_data[1] & 0x7F) * 256 + _data[2]);
			temp.push_back(pitch);
		}
		else
		{
			pitch = (_data[1] & 0x7F) * 256 + _data[2];
			temp.push_back(pitch);
		}
		// ���y
		if ((_data[3] & 0x80) == 0x80)
		{
			yaw = -((_data[3] & 0x7F) * 256 + _data[4]);
			temp.push_back(yaw);
		}
		else
		{
			yaw = (_data[3] & 0x7F) * 256 + _data[4];
			temp.push_back(yaw);
		}

		angle_temp.push_back(temp);
	}
	return angle_temp;
}

vector<vector<int>> SerialPort::Get_P_Y_R(vector<unsigned char> &_data)
{
	vector<vector<int>> angle_temp;
	vector<int> temp;
	int pitch, yaw, roll;

	if (_data[0] == 0xFF && _data[7] == 0xFE && _data.size() == 8)
	{
		// ���p
		if ((_data[1] & 0x80) == 0x80)
		{
			pitch = -((_data[1] & 0x7F) * 256 + _data[2]);
			temp.push_back(pitch);
		}
		else
		{
			pitch = (_data[1] & 0x7F) * 256 + _data[2];
			temp.push_back(pitch);
		}
		// ���y
		if ((_data[3] & 0x80) == 0x80)
		{
			yaw = -((_data[3] & 0x7F) * 256 + _data[4]);
			temp.push_back(yaw);
		}
		else
		{
			yaw = (_data[3] & 0x7F) * 256 + _data[4];
			temp.push_back(yaw);
		}
		// ���r
		if ((_data[5] & 0x80) == 0x80)
		{
			roll = -((_data[5] & 0x7F) * 256 + _data[6]);
			temp.push_back(roll);
		}
		else
		{
			roll = (_data[5] & 0x7F) * 256 + _data[6];
			temp.push_back(roll);
		}

		angle_temp.push_back(temp);
	}

	return angle_temp;
}
//-----------------------------------解析串口数据--大疆c板陀螺仪------------------------------------------------
vector<int> SerialPort::Get_Imu_C_Dj(vector<unsigned char> &_data)
{
	vector<int> rmserial; // （共3位）（（共32位），23.3.8 , 22:04修改)
	double num = 0;
	for (int i = 0; i < 3; i++) // 解析[1,2,3],[4,5,6],[7,8,9]的数据										【0 ，1 ， 2】
	{
		if ((_data[3 * i + 1] & 0x80) == 0x80) // 0x80 的十六进制表示对应的二进制数是 10000000
			num = -((_data[3 * i + 1] & 0x7f) * 256 * 256 + _data[3 * i + 2] * 256 + _data[3 * i + 3] * 1);
		else
			num = _data[3 * i + 1] * 256 * 256 + _data[3 * i + 2] * 256 + _data[3 * i + 3] * 1;
		rmserial.push_back(num);
	}
	for (int i = 0; i < 3; i++) // 解析[11,12,13],[14,15,16],[17,18,19]的数据							【3 ， 4 ， 5】
	{
		if ((_data[3 * i + 11] & 0x80) == 0x80)
			num = -((_data[3 * i + 11] & 0x7f) * 256 * 256 + _data[3 * i + 12] * 256 + _data[3 * i + 13] * 1);
		else
			num = _data[3 * i + 11] * 256 * 256 + _data[3 * i + 12] * 256 + _data[3 * i + 13] * 1;
		rmserial.push_back(num);
	}
	for (int i = 0; i < 3; i++) // 解析[21,22,23],[24,25,26],[27,28,29]的数据							【6， 7 ， 8】
	{
		if ((_data[3 * i + 21] & 0x80) == 0x80)
			num = -((_data[3 * i + 21] & 0x7f) * 256 * 256 + _data[3 * i + 22] * 256 + _data[3 * i + 23] * 1);
		else
			num = _data[3 * i + 21] * 256 * 256 + _data[3 * i + 22] * 256 + _data[3 * i + 23] * 1;
		rmserial.push_back(num);
	}
	rmserial.push_back(_data[31]); // 阵营位												【 9 	】
	rmserial.push_back(_data[32]); // 射击位	前哨站是否存活  存活0x02   0x03											【 10 	】
	// 24.3.8  22：16添加数据包新增的哨兵HP和哨兵的射速 只有高八和低八											   【11 ， 12】
	for (int i = 0; i < 2; i++) // 解析[33,34]哨兵hp,[35,36]哨兵射速
	{
		if ((_data[2 * i + 33] & 0x80) == 0x80)							// 检查high_pitch的最高位是否为1
			num = -(((int)_data[2 * i + 33] << 8) | _data[2 * i + 34]); // 合并
		else
			num = (((int)_data[2 * i + 33] << 8) | _data[2 * i + 34]); // 合并
		rmserial.push_back(num);
	}
	// rmserial.push_back(_data[33]);				//比赛状态  中0x04 前0x05 5秒0x06

	rmserial.push_back(_data[37]); // 修改数据包大小为47个，对面机器人那些存活那些死亡  每一个bit位表示一个机器人			 		   【 13 】

	for (int i = 0; i < 1; i++) // 解析[38，39]前哨站HP									   【 14 】
	{
		if ((_data[1 * i + 38] & 0x80) == 0x80)						  // 检查high_pitch的最高位是否为1
			num = -(_data[1 * i + 38] * 256 + _data[1 * i + 39] * 1); // 合并
		else
			num = (_data[1 * i + 38] * 256 + _data[1 * i + 39] * 1); // 合并
		rmserial.push_back(num);
	}
	rmserial.push_back(_data[41]); // 云台手是否发送点位								         【 15 】
	for (int i = 0; i < 2; i++)	   // 解析[42,43] X坐标,[44,45]Y坐标  							【16 ， 17】
	{
		// if((_data[2*i+42] & 0x80) == 0x80)		// 检查high_pitch的最高位是否为1
		// 	num = -(_data[2*i+42]*256 +	_data[2*i+43]*1  );		// 合并
		// else
		num = (_data[2 * i + 42] * 256 + _data[2 * i + 43] * 1); // 合并
		rmserial.push_back(num);
	}
	for (int i = 0; i < 1; i++) // 解析[46,47] 允许发弹量 				     				 【18】
	{
		if ((_data[1 * i + 46] & 0x80) == 0x80)						  // 检查high_pitch的最高位是否为1
			num = -(_data[1 * i + 46] * 256 + _data[1 * i + 47] * 1); // 合并
		else
			num = (_data[1 * i + 46] * 256 + _data[1 * i + 47] * 1); // 合并
		rmserial.push_back(num);
	}

	// 新加	3/10
	//  cout<<"-----串口数据： 	"<<endl;
	//  for(int  j:_data)
	//  {
	//  	cout<<"		"<<j<<"		";
	//  }
	//  cout<<endl;

	return rmserial;
}
//-------------------------------------------------------------------------------------------------------

bool SerialPort::Readcom()
{
	// data_read.clear();

	size_t len_read = this->m_serialPort.read_some(buffer(data_read), ec);
	for (int i = 0; i < 8; i++)
		// 	cout << int(data_read[i]) << " ";
		// cout << endl;
		if (!ec)
		{
			Angle = Get_Pitch_Yaw(data_read);
			return true;
		}
		else
		{
			cout << "Read is fail!" << endl;
			return false;
		}
}

unsigned char My_Data[32] = {0};
// 欧拉角r p y 角速度 x y z 加速度 x y z 阵营(r or b) 击打目标(a of f)
void SerialPort::ProtolOfSerial(int euler_angle[3], int angular_velocity[3], int accelerated_velocity[3], char camp, char shoot_flag)
{
	My_Data[0] = 0xff;
	My_Data[28] = 0x88;
	My_Data[31] = 0xfe;

	// r代表红方 b代表蓝方
	if (camp == 'r')
		My_Data[29] = 0x01;
	else if (camp == 'b')
		My_Data[29] = 0x02;
	// a代表打装甲板 f代表打符
	if (shoot_flag == 'a')
		My_Data[30] = 0x01;
	else if (shoot_flag == 'f')
		My_Data[30] = 0x02;

	for (int i = 0; i < 3; i++)
	{
		char euler_H, angular_H, accelerated_H;
		char euler_M, angular_M, accelerated_M;
		char euler_L, angular_L, accelerated_L;

		// 欧拉角
		if (euler_angle[i] < 0)
		{
			int _ = -euler_angle[i];
			euler_L = _ & 0xff;
			euler_M = (_ >> 8) & 0xff;
			euler_H = (_ >> 16) | 0x80;
		}
		else
		{
			euler_L = euler_angle[i] & 0xff;
			euler_M = (euler_angle[i] >> 8) & 0xff;
			euler_H = (euler_angle[i] >> 16) & 0xff;
		}
		// 角速度
		if (angular_velocity[i] < 0)
		{
			int _ = -angular_velocity[i];
			angular_L = _ & 0xff;
			angular_M = (_ >> 8) & 0xff;
			angular_H = (_ >> 16) | 0x80;
		}
		else
		{
			angular_L = angular_velocity[i] & 0xff;
			angular_M = (angular_velocity[i] >> 8) & 0xff;
			angular_H = (angular_velocity[i] >> 16) & 0xff;
		}
		// 加速度
		if (accelerated_velocity[i] < 0)
		{
			int _ = -accelerated_velocity[i];
			accelerated_L = _ & 0xff;
			accelerated_M = (_ >> 8) & 0xff;
			accelerated_H = (_ >> 16) | 0x80;
		}
		else
		{
			accelerated_L = accelerated_velocity[i] & 0xff;
			accelerated_M = (accelerated_velocity[i] >> 8) & 0xff;
			accelerated_H = (accelerated_velocity[i] >> 16) & 0xff;
		}

		My_Data[i * 3 + 1] = euler_H;
		My_Data[i * 3 + 2] = euler_M;
		My_Data[i * 3 + 3] = euler_L;

		My_Data[i * 3 + 10] = angular_H;
		My_Data[i * 3 + 11] = angular_M;
		My_Data[i * 3 + 12] = angular_L;

		My_Data[i * 3 + 19] = accelerated_H;
		My_Data[i * 3 + 20] = accelerated_M;
		My_Data[i * 3 + 21] = accelerated_L;
	}
}

void SerialPort::send_com_test()
{
	int angle[3] = {1570000, -1570000, 0};
	int g[3] = {0};
	int a[3] = {0};
	ProtolOfSerial(angle, g, a, 'b', 'f');
	size_t len_write = this->m_serialPort.write_some(buffer(My_Data), ec);
	if (!ec)
	{
		// cout << "Send is ok!" << endl;
	}
	else
	{
		cout << "Send is fail!" << endl;
	}
}

//-------------------------------------------------读取串口---------------------------------------------
bool SerialPort::Readcom_imu(int data_len)
{
	std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();

	size_t len_read = this->m_serialPort.read_some(buffer(data_read, data_len), ec); // 读取串口数据
	// cout << len_read << endl;
	//  for(int i = 0; i < 8; i++)
	//  	cout << int(data_read[i]) << " " ;
	//  cout << endl;

	if (ec)
	{ // read_some fail 返回 false
		cout << "----读取电控串口失败----" << endl;
		return false;
	}
	for (size_t i = 0; i < data_read.size(); i++)
	{										 // FIXME
		buffer_data.push_back(data_read[i]); // 承载数据变量 = buffer_data
											 // cout << int(data_read[i]) << " ";
	}
	// buffer_data.insert(buffer_data.end(), data_read.begin(), data_read.end());

	if (buffer_data.size() >= 49 * 3) //>=160
	{
		//		cout << "----------进入判断校验位------------" << endl;
		//		for(int i = 0; i < buffer_data.size();i++)
		//			cout << int(buffer_data[i]) << " " ;
		//		cout << endl << endl;
		//		cout << buffer_data.size() << endl;
		//		cout << "****************" << endl;

		buffer_flag = 0;
		for (size_t i = 0; i < buffer_data.size() - 49; i++)
		{ // for(int i = 0;i < buffer_data.size()-34;i++)（24.3.8 ， 21：35修改大小数据包大小为【49】）

			// 检验校验位

			if (buffer_data[i] == 0xff && buffer_data[i + 10] == 0x66 && buffer_data[i + 20] == 0x77 && buffer_data[i + 30] == 0x88 && buffer_data[i + 40] == 0x99 && buffer_data[i + 48] == 0xfe)
			{
				// cout << int(buffer_data[i]) << " " << int(buffer_data[i+10]) << " " << int(buffer_data[i+20]) << " " << int(buffer_data[i+30]) << " " << int(buffer_data[i+33])<< endl;
				// cout << "1" << endl;
				// cout << int(buffer_data[i]) << " " << int(buffer_data[i+28]) << " " << int(buffer_data[i+31]) << endl;
				// cout << "****************" << endl;

				vector<unsigned char> enable_data; // 符合校验位的数据包
				for (int j = 0; j < 49; j++)
				{											   // for(int j = 0; j < 34; j++)	（24.3.8 ， 21：35修改大小数据包大小为【49】）
					enable_data.push_back(buffer_data[i + j]); // 承载数据变量 = enable_data
															   // cout << int(buffer_data[i+j]) << " ";
															   //  cout << int(buffer_data[i+j]) << " ";
				}
				// cout << endl;
				// enable_data.insert(enable_data.end(),buffer_data[i],buffer_data[i+33]);

				std::chrono::steady_clock::time_point end = std::chrono::steady_clock::now();
				std::chrono::duration<double> time_used = std::chrono::duration_cast<std::chrono::duration<double>>(end - start);
				// cout << "FPS = " << 1/time_used.count() << endl;
				//  cout << endl << "###################" << endl;
				Rm_Serial_Data.clear();
				Rm_Serial_Data = Get_Imu_C_Dj(enable_data); // 解析数据
				buffer_data.clear();
				break;
			}
			else
			{
				// cout << "校验位不正确" << endl;
			}
		}
		// buffer_data.clear();
		// cout << "fl" << endl;
		return true;
	}
	else
	{
		// cout << "------没有----------进入判断校验位------------" << endl;
		return false;
	}
}

/*-------------------------------------N100������---------------------------------------------*/

void SerialPort::readn100(unsigned char *data, bool *isuseful) // ��Ϊ����ֻ��Ҫahrs������ݣ���������ֻ��ȡahrs
{
	bool istype = false;
	bool isimu = false;
	bool isarhs = false;
	unsigned char receive_data[80];
	int count = 0; // �����������ĳ���
	while (1)	   // ����֡ͷ��֡β���������õ�receive_data������
	{
		size_t len;
		len = this->m_serialPort.read_some(buffer(data_read), ec);

		if (ec)
		{
			cout << "read fail" << endl;
			return;
		}

		for (int i = 0; i < data_read.size(); i++)
		{
			receive_data[count] = data_read[i];
			if (data_read[i] == FRAME_HEAD || count > 0)
			{
				count++;
			}
			if (count == 3)
				istype = true;
		}
		if (istype)
		{
			istype = false;
			// �ж���������
			if (receive_data[1] == MSG_IMU && receive_data[2] == IMU_LEN)
				return;
			else if (receive_data[1] == MSG_AHRS && receive_data[2] == AHRS_LEN)
				isarhs = true;
			else
				return;
		}
		if (count >= 56)
			break;
	}
	if (isarhs && receive_data[55] == FRAME_END)
	{
		memcpy(data, receive_data, 56);
		*isuseful = true;
	}
	else
		*isuseful = false;
	return;
}

long long SerialPort::timestamp(unsigned char data_1, unsigned char data_2, unsigned char data_3, unsigned char data_4, unsigned char data_5, unsigned char data_6, unsigned char data_7, unsigned char data_8) // ��ȡʱ���
{
	long long temp;					   // 32λ16������
	uint16_t hh_16, h_16, l_16, ll_16; // ��Ÿ�16λ����16λ
	uint32_t h_32, l_32;

	hh_16 = data_1 << 8 | data_2;
	h_16 = data_3 << 8 | data_4;
	l_16 = data_5 << 8 | data_6;
	ll_16 = data_7 << 8 | data_8;

	h_32 = (uint16_t)hh_16 << 16 | (uint16_t)h_16;
	l_32 = (uint16_t)l_16 << 16 | (uint16_t)ll_16;
	// ���ںϳ�16λ��������ϳ�32λ����
	temp = (uint32_t)h_32 << 32 | (uint32_t)l_32;

	return temp;
}

long long SerialPort::timestamp(unsigned char Data_1, unsigned char Data_2, unsigned char Data_3, unsigned char Data_4) // ��ȡʱ���
{
	unsigned long temp;	 // 32λ16������
	uint16_t H_16, L_16; // ��Ÿ�16λ����16λ

	H_16 = Data_1 << 8 | Data_2;
	L_16 = Data_3 << 8 | Data_4;

	// ���ںϳ�16λ��������ϳ�32λ����
	temp = (unsigned long)H_16 << 16 | (unsigned long)L_16;

	return temp;
}

float SerialPort::data_trans(unsigned char data_1, unsigned char data_2, unsigned char data_3, unsigned char data_4)
{
	long long transition_32 = 0;
	float tmp = 0;
	float last_tmp = 0;
	int sign = 0;
	int exponent = 0;
	float mantissa = 0;
	transition_32 |= data_4 << 24; // �õ����ݵĵ�8λ
	transition_32 |= data_3 << 16;
	transition_32 |= data_2 << 8;
	transition_32 |= data_1;
	sign = (transition_32 & 0x80000000) ? -1 : 1; // ����λ
	// �����Ʋ������ٰ�λ����㣬���������30��23λ��Ӧ��e
	exponent = ((transition_32 >> 23) & 0xff) - 127;
	// ��22~0ת��λ10���ƣ��õ���Ӧ��xϵ��
	mantissa = 1 + ((float)(transition_32 & 0x7fffff) / 0x7fffff);
	tmp = sign * mantissa * pow(2, exponent);
	last_tmp = tmp;
	return tmp;
}

void SerialPort::readcomn100()
{
	unsigned char ahrs_packet[56];
	bool isuseful = false;
	readn100(ahrs_packet, &isuseful);
	if (isuseful)
	{
		// cout << "--------------------------------------------" << endl;
		count = ahrs_packet[3];
		// cout << "count" << endl << count << endl;
		Roll = data_trans(ahrs_packet[19], ahrs_packet[20], ahrs_packet[21], ahrs_packet[22]); // �����(rad)
		roll = (180 * Roll) / MY_PI;
		// cout << "roll" << endl << roll << endl;
		Pitch = data_trans(ahrs_packet[23], ahrs_packet[24], ahrs_packet[25], ahrs_packet[26]); // ������
		pitch = (180 * Pitch) / MY_PI;
		// cout << "pitch" << endl << pitch << endl;
		Heading = data_trans(ahrs_packet[27], ahrs_packet[28], ahrs_packet[29], ahrs_packet[30]); // ƫ����
		heading = (180 * Heading) / MY_PI;

		Qw = data_trans(ahrs_packet[31], ahrs_packet[32], ahrs_packet[33], ahrs_packet[34]);
		Qx = data_trans(ahrs_packet[35], ahrs_packet[36], ahrs_packet[37], ahrs_packet[38]);
		Qy = data_trans(ahrs_packet[39], ahrs_packet[40], ahrs_packet[41], ahrs_packet[42]);
		Qz = data_trans(ahrs_packet[43], ahrs_packet[44], ahrs_packet[45], ahrs_packet[46]);

		// cout << "heading" << endl << heading << endl;
		Timestamp = timestamp(ahrs_packet[50], ahrs_packet[49], ahrs_packet[48], ahrs_packet[47], ahrs_packet[51], ahrs_packet[52], ahrs_packet[53], ahrs_packet[54]); // ʱ���(us)
																																									   // cout <<  Timestamp << "    Timestamp" << endl;
																																									   // cout << "--------------------------------------------" << endl;
																																									   // cout << "pitch:" << pitch << " " << "heading:" << heading << " " << "roll:" << roll << endl;
	}
	return;
}

#endif