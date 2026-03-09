#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <geometry_msgs/PoseStamped.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/PositionTarget.h>
#include <cmath>
#include <tf/transform_listener.h>
#include <nav_msgs/Odometry.h>
#include <string>
#include <ar_track_alvar_msgs/AlvarMarkers.h>

using namespace std;

mavros_msgs::PositionTarget setpoint_raw;

bool marker_found = false;
int current_target_id = 8;
float last_position_x = 0;
float last_position_y = 0;

float altitude = 1.0;

tf::Quaternion quat; 
double roll, pitch, yaw;
float init_position_x_take_off =0;
float init_position_y_take_off =0;
float init_position_z_take_off =0;
bool  flag_init_position = false;
nav_msgs::Odometry local_pos;
void local_pos_cb(const nav_msgs::Odometry::ConstPtr& msg)
{
    local_pos = *msg;
    if (flag_init_position==false && (local_pos.pose.pose.position.z!=0))
    {
		init_position_x_take_off = local_pos.pose.pose.position.x;
	    init_position_y_take_off = local_pos.pose.pose.position.y;
	    init_position_z_take_off = local_pos.pose.pose.position.z;
        flag_init_position = true;		    
    }
    tf::quaternionMsgToTF(local_pos.pose.pose.orientation, quat);	
	tf::Matrix3x3(quat).getRPY(roll, pitch, yaw);
}

mavros_msgs::State current_state;  
void state_cb(const mavros_msgs::State::ConstPtr& msg)
{
    current_state = *msg;
}


double ar_track_detec_x = 0;
double ar_track_detec_y = 0;
double ar_track_detec_z = 0;
tf::Quaternion quat_ar_track; 
double ar_track_detec_roll, ar_track_detec_pitch, ar_track_detec_yaw;
ar_track_alvar_msgs::AlvarMarker marker;	
void ar_marker_cb(const ar_track_alvar_msgs::AlvarMarkers::ConstPtr &msg)
{
	int count = msg->markers.size();
	if(count!=0)
	{
		for(int i = 0; i<count; i++)
		{
			marker = msg->markers[i];			
			if(marker.id == current_target_id)	marker_found = true;
		}
        ar_track_detec_x = marker.pose.pose.position.x;
        ar_track_detec_y = marker.pose.pose.position.y;
        ar_track_detec_z = marker.pose.pose.position.z; 
        tf::quaternionMsgToTF(marker.pose.pose.orientation, quat_ar_track);	
		tf::Matrix3x3(quat_ar_track).getRPY(ar_track_detec_roll, ar_track_detec_pitch, ar_track_detec_yaw); 
	}
	else
	{
		marker_found = false;
	}
	cout<<ar_track_detec_yaw<<endl;
}



float target_position_x_ar_track = 0;
float target_position_y_ar_track = 0;
float target_yaw_ar_track        = 0;

float position_x_ar_track_threshold = 0.05;
float position_y_ar_track_threshold = 0.05;
float yaw_ar_track_threshold        = 0.05;


float velocity_x_ctrl_p = 1.0;
float velocity_x_ctrl_i = 0.5;
float velocity_x_ctrl_d = 1.0;

float velocity_y_ctrl_p = 1.0;
float velocity_y_ctrl_i = 0.5;
float velocity_y_ctrl_d = 1.0;

float yaw_ctrl_p = 1.0;
float yaw_ctrl_i = 0.5;
float yaw_ctrl_d = 1.0;


bool  flag_position_x_ar_track_success = false;
bool  flag_position_y_ar_track_success = false;
bool  flag_yaw_ar_track_success        = false;

void pid_control()
{
		//静态变量保留看上一次二维码位置误差
		static float last_error_position_x_ar_track = 0;
		static float last_error_position_y_ar_track = 0;
		static float last_error_yaw_ar_track = 0;		

		//局部变量当前的二维码变量值
		float position_x_ar_track;
		float position_y_ar_track;
		float yaw_ar_track;		

		if(ar_track_detec_x == 0 && ar_track_detec_y == 0 && ar_track_detec_z == 0)
		{
			position_x_ar_track  = target_position_x_ar_track;
			position_y_ar_track  = target_position_y_ar_track;
			yaw_ar_track         = target_yaw_ar_track;
		}
		else
		{
			//如果识别到二维码，则把检测到的二维码变量复制给局部变量作为当前值
			position_x_ar_track = ar_track_detec_x;
			position_y_ar_track = ar_track_detec_y;
			yaw_ar_track        = ar_track_detec_yaw;
		}
		
		//定义并初始化局部变量作为当前误差，作为差值变量
		float error_position_x_ar_track = position_x_ar_track  - target_position_x_ar_track;
		float error_position_y_ar_track = position_y_ar_track  - target_position_y_ar_track;
		float error_yaw_ar_track        = yaw_ar_track         - target_yaw_ar_track;


		//允许一定的误差存在，避免震荡
		if(error_position_x_ar_track > -position_x_ar_track_threshold && error_position_x_ar_track < position_x_ar_track_threshold)  
		{
			error_position_x_ar_track = 0; flag_position_x_ar_track_success=true;
		}
		if(error_position_y_ar_track > -position_y_ar_track_threshold && error_position_y_ar_track < position_y_ar_track_threshold)  
		{
			error_position_y_ar_track = 0; flag_position_y_ar_track_success=true;
		}
		if(error_yaw_ar_track > -yaw_ar_track_threshold && error_yaw_ar_track < yaw_ar_track_threshold)  
		{
			error_yaw_ar_track = 0; flag_yaw_ar_track_success=true;
		}
		
  
		setpoint_raw.velocity.x = error_position_x_ar_track*velocity_x_ctrl_p + (error_position_x_ar_track - last_error_position_x_ar_track)*velocity_x_ctrl_d;
		setpoint_raw.velocity.y = error_position_y_ar_track*velocity_y_ctrl_p + (error_position_y_ar_track - last_error_position_y_ar_track)*velocity_y_ctrl_d;
		setpoint_raw.yaw_rate   = error_yaw_ar_track*yaw_ctrl_p + (error_yaw_ar_track - last_error_yaw_ar_track)*yaw_ctrl_d;

		
		//限制幅度X方向速度
		if(setpoint_raw.velocity.x < -0.5) setpoint_raw.velocity.x = -0.5; 
		if(setpoint_raw.velocity.x >  0.5) setpoint_raw.velocity.x =  0.5;	
		
		//限制幅度Y方向速度
		if(setpoint_raw.velocity.y < -0.5) setpoint_raw.velocity.y = -0.5; 
		if(setpoint_raw.velocity.y >  0.5) setpoint_raw.velocity.y =  0.5;	
		
		//限制幅度Y方向速度
		if(setpoint_raw.yaw_rate < -0.5) setpoint_raw.yaw_rate = -0.5; 
		if(setpoint_raw.yaw_rate >  0.5) setpoint_raw.yaw_rate =  0.5;	
		
		//setpoint_raw.type_mask = 1 + 2 /*+ 4 + 8 + 16 + 32*/ + 64 + 128 + 256 + 512 + 1024 /*+ 2048*/;
		//setpoint_raw.coordinate_frame = 8;
		//mavros_setpoint_pos_pub.publish(setpoint_raw);
		
		setpoint_raw.type_mask = 1 + 2 +/* 4 + 8 + 16 + 32*/ + 64 + 128 + 256 + 512 + 1024/* + 2048*/;
		setpoint_raw.coordinate_frame = 1;
		setpoint_raw.position.z = init_position_z_take_off + altitude;
		
		last_error_position_x_ar_track = error_position_x_ar_track;
		last_error_position_y_ar_track = error_position_y_ar_track;
		last_error_yaw_ar_track        = error_yaw_ar_track;
}





int main(int argc, char **argv)
{
    //初始化节点，名称为v2_ar_track_landing
    ros::init(argc, argv, "v2_ar_track_landing");
    
    //创建句柄
    ros::NodeHandle nh;
	 
	//订阅无人机状态话题
	ros::Subscriber state_sub = nh.subscribe<mavros_msgs::State>("mavros/state", 100, state_cb);
		
	//订阅无人机实时位置信息
    ros::Subscriber local_pos_sub = nh.subscribe<nav_msgs::Odometry>("/mavros/local_position/odom", 100, local_pos_cb);
    
    //订阅实时位置信息
    ros::Subscriber ar_pos_sub = nh.subscribe("/ar_pose_marker", 100, ar_marker_cb);
			
	//发布无人机多维控制话题
    ros::Publisher  mavros_setpoint_pos_pub = nh.advertise<mavros_msgs::PositionTarget>("/mavros/setpoint_raw/local", 100);   
		               
	//请求无人机解锁服务        
	ros::ServiceClient arming_client = nh.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");
		
	//请求无人机设置飞行模式，本代码请求进入offboard
	ros::ServiceClient set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");

    ros::Rate rate(20.0); 
         
    ros::param::get("altitude",altitude); 
      
	ros::param::get("velocity_x_ctrl_p",velocity_x_ctrl_p);
	ros::param::get("velocity_x_ctrl_i",velocity_x_ctrl_i);
	ros::param::get("velocity_x_ctrl_d",velocity_x_ctrl_d);
	ros::param::get("velocity_y_ctrl_p",velocity_y_ctrl_p);
	ros::param::get("velocity_y_ctrl_i",velocity_y_ctrl_i);
	ros::param::get("velocity_y_ctrl_d",velocity_y_ctrl_d);
	ros::param::get("yaw_ctrl_p",yaw_ctrl_p);
	ros::param::get("yaw_ctrl_i",yaw_ctrl_i);
	ros::param::get("yaw_ctrl_d",yaw_ctrl_d);
	
	ros::param::get("target_position_x_ar_track", target_position_x_ar_track);
	ros::param::get("target_position_y_ar_track", target_position_y_ar_track);
	ros::param::get("position_x_ar_track_threshold", position_x_ar_track_threshold);
	ros::param::get("position_y_ar_track_threshold", position_y_ar_track_threshold);   
   
    while(ros::ok() && current_state.connected)
    {
        ros::spinOnce();
        rate.sleep();
    }

    setpoint_raw.type_mask = 1 + 2 + /*4 + 8 + 16 + 32*/ + 64 + 128 + 256 + 512 /*+ 1024 + 2048*/;
	setpoint_raw.coordinate_frame = 1;
	setpoint_raw.position.x =init_position_x_take_off + 0;
	setpoint_raw.position.y =init_position_y_take_off + 0;
	setpoint_raw.position.z =init_position_z_take_off + altitude;
	mavros_setpoint_pos_pub.publish(setpoint_raw);
 
    for(int i = 100; ros::ok() && i > 0; --i)
    {
		mavros_setpoint_pos_pub.publish(setpoint_raw);
        ros::spinOnce();
        rate.sleep();
    }
    
    //请求offboard模式变量
    mavros_msgs::SetMode offb_set_mode;
    offb_set_mode.request.custom_mode = "OFFBOARD";
 
    //请求解锁变量
    mavros_msgs::CommandBool arm_cmd;
    arm_cmd.request.value = true;
    
    ros::Time last_request	= ros::Time::now();

    while(ros::ok())
    {
        if( current_state.mode != "OFFBOARD" && (ros::Time::now() - last_request > ros::Duration(5.0)))
        {
            if( set_mode_client.call(offb_set_mode) && offb_set_mode.response.mode_sent)  	ROS_INFO("Offboard enabled");
           	last_request = ros::Time::now();
           	flag_init_position = false;		    
       	}
        else 
		{
			if( !current_state.armed && (ros::Time::now() - last_request > ros::Duration(5.0)))
			{
		        if( arming_client.call(arm_cmd) && arm_cmd.response.success)	ROS_INFO("Vehicle armed");
		        last_request = ros::Time::now();
		        flag_init_position = false;		    
			}
		}
	    //1、添加高度判断，使得无人机跳出模式切换循环
	    if(fabs(local_pos.pose.pose.position.z- init_position_z_take_off -altitude)<0.5)
		{	
			if(ros::Time::now() - last_request > ros::Duration(3.0))	break;
		}
		//2、添加时间判断，使得无人机跳出模式切换循环
		if(ros::Time::now() - last_request > ros::Duration(8.0))	break;		
		//此处添加是为增加无人机的安全性能，在实际测试过程中，采用某款国产的GPS和飞控，气压计和GPS定位误差极大，
		//导致了无人机起飞后直接飘走，高度和位置都不正常，无法跳出模式循环，导致遥控且无法接管
		//因此增加了时间判断，确保无人机在切入offboard模式和解锁后，确保任何情况下，8秒后遥控器都能切入其他模式接管无人机	
		//注意：一定要确定GPS和飞控传感器数据都是正常的			
		setpoint_raw.type_mask = /*1 + 2 + 4 + 8 + 16 + 32*/ + 64 + 128 + 256 + 512 /*+ 1024 + 2048*/;
		setpoint_raw.coordinate_frame = 1;
		setpoint_raw.position.x =init_position_x_take_off + 0;
		setpoint_raw.position.y =init_position_y_take_off + 0;
		setpoint_raw.position.z =init_position_z_take_off + altitude;		
		mavros_setpoint_pos_pub.publish(setpoint_raw);
		last_position_x = local_pos.pose.pose.position.x;
		last_position_y = local_pos.pose.pose.position.y;	
        ros::spinOnce();
        rate.sleep();
    }   	
    last_request = ros::Time::now();
    bool flag_arrive = false;
    while(ros::ok())
    {      
		if(marker_found && flag_arrive==false)
        {
			if(flag_position_x_ar_track_success && flag_position_x_ar_track_success)
			{	
				//记录水平位置，防止风或者GPS误差
				last_position_x = local_pos.pose.pose.position.x;
				last_position_y = local_pos.pose.pose.position.y;				
				//此处添加高度判断，如果高度小于1M则进入降落模式，否则进行动态调整，每次降低0.5米高度进行一次调整
				if(altitude<0.6)
				{
					flag_arrive = true;
				}
				//递减降低高度降落
				else
				{
				 	altitude = altitude - 0.01;
				}
				setpoint_raw.type_mask = /*1 + 2 + 4 + 8 + 16 + 32 +*/ 64 + 128 + 256 + 512 /*+ 1024 + 2048*/;
				setpoint_raw.coordinate_frame = 1;
				setpoint_raw.position.x = last_position_x;
				setpoint_raw.position.y = last_position_y;
				setpoint_raw.position.z = init_position_z_take_off + altitude;
			}
			else
			{
				pid_control();
			}			
			//更新水平位置，确保丢失目标情况下能够保持位置控制
			last_position_x = local_pos.pose.pose.position.x;
			last_position_y = local_pos.pose.pose.position.y;					
		}
		//没识别到二维码，则保持当前位置不动
		else
		{
			setpoint_raw.type_mask = /*1 + 2 + 4 + 8 + 16 + 32*/ + 64 + 128 + 256 + 512 /*+ 1024 + 2048*/;
			setpoint_raw.coordinate_frame = 1;
			setpoint_raw.velocity.x =  0;
			setpoint_raw.velocity.y =  0;
			setpoint_raw.position.x =last_position_x;
			setpoint_raw.position.y =last_position_y;
			setpoint_raw.position.z =init_position_z_take_off + altitude;		
		}
		//此处使用高度低于起飞初始值，可以利用位置环的PID控制，有效的抵消风的影响
		if(flag_arrive == true)
		{
			setpoint_raw.type_mask = /*1 + 2 + 4 + 8 + 16 + 32*/ + 64 + 128 + 256 + 512 + 1024 + 2048;
			setpoint_raw.coordinate_frame = 1;
			setpoint_raw.position.x =last_position_x;
			setpoint_raw.position.y =last_position_y;
			setpoint_raw.position.z =init_position_z_take_off - 1;		
		}			
		mavros_setpoint_pos_pub.publish(setpoint_raw);
		ros::spinOnce();
		rate.sleep();
	}
    return 0;
}






