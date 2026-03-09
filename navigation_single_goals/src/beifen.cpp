#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <nav_msgs/Odometry.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <actionlib/client/simple_action_client.h>
#include <std_msgs/Float32MultiArray.h>
 
typedef actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> MoveBaseClient;

#define ALTITUDE 0.5

//定义变量，用于接收无人机的状态信息
mavros_msgs::State current_state;
//定义变量，用于接收无人机的里程计信息
nav_msgs::Odometry local_pos;
//定义变量，用于接收无人机避障目的地信息
move_base_msgs::MoveBaseGoal goal;

float SAFE_DISTANCE = 1; //无人机安全距离！！！！
int cruise_path_index = 0; //记录巡航任务
float front_house, back_house, left_house, right_house;  //监测房屋整体长宽
float front_distance, back_distance, left_distance, right_distance;   //监测实时前后左右墙距
float house_length, house_width, move_f_b, move_l_r;
float window_center_x,window_center_y;
float target_distance_x = 0, target_distance_y = 0;
float target_distance_ending = 0;
float local_x, local_y;
int mission_num = 0; //记录任务进度

//回调函数接收无人机的状态信息
void state_cb(const mavros_msgs::State::ConstPtr& msg)
{
    current_state = *msg; 
}

//回调函数接收无人机的里程计信息
void local_pos_cb(const nav_msgs::Odometry::ConstPtr& msg)
{
    local_pos = *msg;
} 
 
 
//回调函数接收墙体数据信息
void wall_distance_date(const std_msgs::Float32MultiArray::ConstPtr& msg)
{
    static int times = 1; // 仅使用一次
    if (msg->data.size() != 4)
    {
        ROS_INFO("数据数量不足！");
        return;
    }
    // 订阅初始点距离，计算房间长宽
    else if (times == 1)
    {
        front_house = msg->data[0];
        back_house = msg->data[1];
        left_house = msg->data[2];
        right_house = msg->data[3];
        times = 2;
        ROS_INFO("提取到四个数据：%.3f, %.3f, %.3f, %.3f", front_house, back_house, left_house, right_house);
        if (isinf(front_house) || isinf(back_house) || isinf(left_house) || isinf(right_house))
        {
            ROS_FATAL("激光雷达严重错误！！请重新启动激光雷达");
            while (1)
                ;
        }
        
    }
    // 订阅无人机实时前后墙体距离
    else
    {
        front_distance = msg->data[0];
        back_distance = msg->data[1];
        left_distance = msg->data[2];
        right_distance = msg->data[3];
    }
}

void distance_curise()
{
    house_length = left_house + right_house;
    move_l_r = (house_length-(2 * SAFE_DISTANCE))/5;
    house_width = front_house + back_house;
    move_f_b = house_width - (2 * SAFE_DISTANCE);
}

void window_center_date(const std_msgs::Float32MultiArray::ConstPtr& msg)
{
    if (msg->data.size() != 3)
    {
        ROS_INFO("数据数量不足！");
        return;
    }
    else
    { 
        window_center_x = msg->data[0];
        window_center_y = msg->data[1];
    }

}

void update_cruise_path_distances()
{
    switch (cruise_path_index)
    {
    case 0:
        target_distance_x = local_x + move_f_b;
        target_distance_y = local_y;
        break;
    case 1:
        target_distance_x = local_x + move_f_b;
        target_distance_y = local_y + move_l_r;
        break;
    case 2:
        target_distance_x = local_x;
        target_distance_y = local_y + move_l_r;
        break;
    case 3:
        target_distance_x = local_x;
        target_distance_y = local_y + (2 * move_l_r);
        break;
    case 4:
        target_distance_x = local_x + move_f_b;
        target_distance_y = local_y + (2 * move_l_r);
        break;
    case 5:
        target_distance_x = local_x + move_f_b;
        target_distance_y = local_y + (3 * move_l_r);
        break;
    case 6:
        target_distance_x = local_x;
        target_distance_y = local_y + (3 * move_l_r);
        break;
    case 7:
        target_distance_x = local_x;
        target_distance_y = local_y + (4 * move_l_r);
        break;
    case 8:
        target_distance_x = local_x + move_f_b;
        target_distance_y = local_y + (4 * move_l_r);
        break;
    case 9:
        target_distance_x = local_x + move_f_b;
        target_distance_y = local_y + (5 * move_l_r);
        break;
    case 10:
        target_distance_x = local_x;
        target_distance_y = local_y + (5 * move_l_r);
        break;
    default:
        target_distance_x = local_x;
        target_distance_y = local_y;
        break;
    }
} 


bool reach_position(MoveBaseClient& ac, float x, float y, float z,float w)
{
  // set up the frame parameters
  goal.target_pose.header.frame_id = "map";
  goal.target_pose.header.stamp = ros::Time::now();
  

  // Define a position and orientation for the robot to reach
  goal.target_pose.pose.position.x = x;
  goal.target_pose.pose.position.y = y;
  goal.target_pose.pose.position.z = z;
  goal.target_pose.pose.orientation.w = w;

  // Send the goal 1
  ROS_INFO("Sending goal");
  ROS_INFO("goal position :%f, %f", x, y);
  ac.sendGoal(goal);
  // Wait an infinite time for the results
  ac.waitForResult();
  // Check if the robot reached its goal
  if(ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED) 
  {
    ROS_INFO("Report, the base moved to the first goal");
    return true;
  }
  else 
  {
    ROS_INFO("The base failed to move to the first goal");
    return false;
  }
}



int main(int argc, char** argv)
{
  ros::init(argc, argv, "simple_navigation_goals");
  
  //创建节点句柄
      ros::NodeHandle nh;
     
    ros::Publisher local_pos_pub = nh.advertise<geometry_msgs::PoseStamped>("mavros/setpoint_position/local", 10);

    //创建一个Subscriber订阅者，订阅名为/mavros/state的topic，注册回调函数state_cb
    ros::Subscriber state_sub = nh.subscribe<mavros_msgs::State>("mavros/state", 10, state_cb);
       
    //创建一个Subscriber订阅者，订阅名为/mavros/local_position/odom的topic，注册回调函数local_pos_cb
    ros::Subscriber local_pos_sub = nh.subscribe<nav_msgs::Odometry>("/mavros/local_position/odom", 10, local_pos_cb);

    //创建一个服务客户端，连接名为/mavros/cmd/arming的服务，用于请求无人机解锁
    ros::ServiceClient arming_client = nh.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");

    //创建一个服务客户端，连接名为/mavros/set_mode的服务，用于请求无人机进入offboard模式
    ros::ServiceClient set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");
    
    
    //订阅墙体距离话题信息
    ros::Subscriber distances_subs = nh.subscribe("/wall_distance/distance", 1, wall_distance_date);
    
     //订阅窗户中心距离信息
    ros::Subscriber window_subs = nh.subscribe("window_position/window_height_info", 1, window_center_date);

    //设置话题发布频率，需要大于2Hz，飞控连接有500ms的心跳包
    ros::Rate rate(200.0);
    
    

    //等待连接到飞控
    while(ros::ok() && !current_state.connected)
    {
        ros::spinOnce();
        rate.sleep();
    }

    //设置无人机的期望位置
    geometry_msgs::PoseStamped pose;
    pose.pose.position.x =   0;
    pose.pose.position.y =   0;
    pose.pose.position.z =   ALTITUDE;  

    //send a few setpoints before starting
    for(int i = 100; ros::ok() && i > 0; --i)
    {
        local_pos_pub.publish(pose);
        ros::spinOnce();
        rate.sleep();
    }

    //定义客户端变量，设置为offboard模式
    mavros_msgs::SetMode offb_set_mode;
    offb_set_mode.request.custom_mode = "OFFBOARD";
    
    //定义客户端变量，请求无人机解锁
    mavros_msgs::CommandBool arm_cmd;
    arm_cmd.request.value = true;

    //记录当前时间，并赋值给变量last_request
    ros::Time last_request = ros::Time::now();
 
     //此处满足一次请求进入offboard模式即可，官方例成循环切入offboard会导致无人机无法使用遥控器控制
    while(ros::ok())
    {
        //请求进入OFFBOARD模式
        if( current_state.mode != "OFFBOARD" && (ros::Time::now() - last_request > ros::Duration(5.0)))
        {
            if( set_mode_client.call(offb_set_mode) && offb_set_mode.response.mode_sent)
            {
                ROS_INFO("Offboard enabled");
            }
               last_request = ros::Time::now();
           }
        else 
        {
            //请求解锁
            if( !current_state.armed && (ros::Time::now() - last_request > ros::Duration(5.0)))
            {
                if( arming_client.call(arm_cmd) && arm_cmd.response.success)
                   {
                    ROS_INFO("Vehicle armed");
                }
                    last_request = ros::Time::now();
            }
        }
        
        //当无人机到达起飞点高度后，悬停3秒后进入任务模式，提高视觉效果
        if(fabs(local_pos.pose.pose.position.z-ALTITUDE)<0.1)
        {
            if(ros::Time::now() - last_request > ros::Duration(2.0))
            {
                break;
            }
        }

        //发布期望位置信息
        local_pos_pub.publish(pose);
        
        // 循环等待回调函数
        ros::spinOnce();
        
        // 按照循环频率延时
        rate.sleep();
    }   

    local_x = local_pos.pose.pose.position.x;
    local_y = local_pos.pose.pose.position.y;
    
    ros::Time record_time = ros::Time::now();

    while(ros::ok())
    {
        switch (mission_num)
        {
            case 0:
                pose.pose.position.x = local_x;
                pose.pose.position.y = local_y - right_distance + SAFE_DISTANCE;
                pose.pose.position.z = ALTITUDE;
                mission_num = 99;
                break;
            case 1:
                if (right_distance < SAFE_DISTANCE+0.2)
                {   
                    ROS_INFO("reach right");
                    local_x = local_pos.pose.pose.position.x;
                    local_y = local_pos.pose.pose.position.y;
                    mission_num = 2;
                }
                break;
            case 2:
                pose.pose.position.x = local_x - back_distance + SAFE_DISTANCE;
                pose.pose.position.y = local_y;
                pose.pose.position.z = ALTITUDE;
                mission_num = 3;
                break;
            case 3:
                if (back_distance < SAFE_DISTANCE+0.2)
                {
                    ROS_INFO("reach back");
                    local_x = local_pos.pose.pose.position.x;
                    local_y = local_pos.pose.pose.position.y; 
                    mission_num = 100;
                }
                break;
            case 99:
                if(ros::Time::now() - record_time > ros::Duration(2.0))
                {
                    distance_curise();
                    mission_num = 1;
                }
                break;
        }

        if (mission_num == 100) break;
        ROS_INFO("mission_num: %d flying", mission_num);
        ROS_INFO("position_now_x: %f position_now_y: %f", local_pos.pose.pose.position.x, local_pos.pose.pose.position.y);
        ROS_INFO("position_object_x: %f position_object_y: %f", pose.pose.position.x, pose.pose.position.y);
        ROS_INFO("right_distance: %f, back_distance: %f", right_distance, back_distance);

        //发布期望位置信息
        local_pos_pub.publish(pose);
        
        // 循环等待回调函数
        ros::spinOnce();
        
        // 按照循环频率延时
        rate.sleep(); 
    }   
    
 
    //tell the action client that we want to spin a thread by default
    MoveBaseClient ac("move_base", true);
 
    //wait for the action server to come up
    while(!ac.waitForServer(ros::Duration(1.0)))
    {
        ROS_INFO("Waiting for the move_base action server to come up");
    }


    local_x = local_pos.pose.pose.position.x;
    local_y = local_pos.pose.pose.position.y;

    

    while(cruise_path_index < 11)
    {   
        update_cruise_path_distances();
        ROS_INFO("local position :%f, %f", local_x, local_y);
        reach_position(ac, target_distance_x ,target_distance_y ,ALTITUDE ,1 );
        cruise_path_index ++;
        ROS_INFO("mission_num: %d flying", cruise_path_index);

    }
    ROS_INFO("AUTO.LAND");
    offb_set_mode.request.custom_mode = "AUTO.LAND";
    set_mode_client.call(offb_set_mode);
  return 0;
}