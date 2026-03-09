#include <ros/ros.h>
#include <mavros_msgs/ADSBVehicle.h>
#include <iostream>
#include <fstream>
#include <bitset>
#include <unistd.h>

class LaunchControl 
{
public:
    LaunchControl() 
	{
        // 订阅话题
        //sub_ = nh_.subscribe("/mavros/adsb/vehicle", 10, &LaunchControl::adsbCallback, this);
        
        sub_ = nh_.subscribe("/cmd_vel", 10,&LaunchControl::adsbCallback, this);
        
        last_icao_address_ = -1;
    }

    void adsbCallback(const mavros_msgs::ADSBVehicle::ConstPtr& msg) 
	{
        // 解析ICAO_address
        int icao_address = msg->ICAO_address;
		//printf("msg->ICAO_address = %d\r\n",msg->ICAO_address);
		//printf("icao_address = %d\r\n",icao_address);

        icao_address = 1;
        // 将ICAO_address转换为二进制
        std::bitset<32> bits(icao_address);
        //ROS_INFO("Received ICAO Address: %d, Binary: %s", icao_address, bits.to_string().c_str());

        // 如果ICAO_address与上次不同，则执行启动或关闭脚本
        if (icao_address != last_icao_address_) 
		{
            for (size_t i = 0; i < bits.size(); ++i) 
			{
                bool bit_state = bits[i];
                if (bit_state && last_bits_[i] == 0) 
				{
                    startLaunchFile(i);
                } 
				else if (!bit_state && last_bits_[i] == 1) 
				{
                    stopLaunchFile(i);
                }
            }
            last_bits_ = bits;
            last_icao_address_ = icao_address;
        }
    }

private:
    ros::NodeHandle nh_;
    ros::Subscriber sub_;
    int last_icao_address_;
    std::bitset<32> last_bits_;

    // 启动launch文件
    void startLaunchFile(int index) 
	{
	char command[100];	
        std::string script = std::to_string(index) + ".sh";
        sprintf(command,"./%s",script.c_str());
        system(command);  // 使用system()调用shell脚本
       // ROS_INFO("Started launch file: %s", script.c_str());
    }

    // 停止launch文件
    void stopLaunchFile(int index) 
	{
        std::string script = "stop_node_" + std::to_string(index) + ".sh";
        system(script.c_str());  // 使用system()调用shell脚本
        ROS_INFO("Stopped launch file: %s", script.c_str());
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "qgccontrol");
    LaunchControl launchControl;
    ros::spin();
    return 0;
}

