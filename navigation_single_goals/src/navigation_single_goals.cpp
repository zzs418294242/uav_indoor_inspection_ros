#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <nav_msgs/Odometry.h>
#include <std_msgs/Float32MultiArray.h>
#include <vector>
#include <cmath>

#define ALTITUDE 0.3
#define PI 3.14159265358979323846

// int n_box = 0;
// float house_box[30][] = new float[30][2];

// ------------------ 全局变量 ------------------
mavros_msgs::State current_state;
nav_msgs::Odometry local_pos;

// 避障参数
float SAFE_DISTANCE = 1.0;        // 障碍触发距离
float SAFE_DISTANCE_avoid = 0.6;        // 障碍触发距离
float AVOID_GAIN = 2.0;           // 避障反应力度
float MAX_REPULSE = 1.0;          // 避障最大偏�?
std::vector<float> current_obstacles(8, 999.0); 

// 巡航参数
int cruise_path_index = 0; 
float front_house, back_house, left_house, right_house;
float front_distance, back_distance, left_distance, right_distance;
float house_length, house_width, move_f_b, move_l_r;
float target_distance_x = 0, target_distance_y = 0;
float local_x, local_y;
int mission_num = 0;
// 在全局变量区增加平滑变量（初始化为0�?
float smooth_repulse_x = 0.0;
float smooth_repulse_y = 0.0;

// 8向扇区角度映射（0=前，顺时�?0�?右，依次类推�?
double sector_angle[8] = {0, PI/4, PI/2, 3*PI/4, PI, -3*PI/4, -PI/2, -PI/4};

bool flag_init_position=false;
float init_position_x_take_off ,init_position_y_take_off,init_position_z_take_off;

// ------------------ 回调函数 ------------------
void state_cb(const mavros_msgs::State::ConstPtr& msg) { current_state = *msg; }
void local_pos_cb(const nav_msgs::Odometry::ConstPtr& msg) { 
    local_pos = *msg; 
    if (flag_init_position==false && (local_pos.pose.pose.position.z!=0))
    {
		init_position_x_take_off = local_pos.pose.pose.position.x;
	    init_position_y_take_off = local_pos.pose.pose.position.y;
	    init_position_z_take_off = local_pos.pose.pose.position.z;
        flag_init_position = true;		    
    }
}

void obstacle_cb(const std_msgs::Float32MultiArray::ConstPtr& msg) {
    if (msg->data.size() >= 8) {
        for(int i=0; i<8; i++) current_obstacles[i] = msg->data[i];
    } 
    // ROS_INFO("Point_distance: front:%f, front_left:%f, left:%f, left_back:%f, back:%f, back_right:%f, right:%f, right_front:%f  ", current_obstacles[0],current_obstacles[1],current_obstacles[2],current_obstacles[3],current_obstacles[4],current_obstacles[5],current_obstacles[6],current_obstacles[7]);
}   

void wall_distance_date(const std_msgs::Float32MultiArray::ConstPtr& msg) {
    if (msg->data.size() < 4) return;
    static int times = 1;
    if (times == 1) {
        front_house = msg->data[0]; back_house = msg->data[1];
        left_house = msg->data[2]; right_house = msg->data[3];
        times = 2;
        ROS_INFO("Room Size Initialized: L=%.2f, W=%.2f", left_house+right_house, front_house+back_house);
    }
    front_distance = msg->data[0];
    back_distance = msg->data[1];
    left_distance = msg->data[2];
    right_distance = msg->data[3];
}

void distance_curise() {
    house_length = left_house + right_house;
    move_l_r = (house_length - (2 * SAFE_DISTANCE)) / 5.0;
    house_width = front_house + back_house;
    move_f_b = house_width - (2 * SAFE_DISTANCE);
    // house_box[n_box][0] = house_length;
    // house_box[n_box][1] = house_width;
    // n_box++;
    // for(int i = 0; i < n_box; i++){
    //     ROS_INFO("times: %d, house_length: %f, house_width: %f",i ,house_box[i][0], house_box[i][1]);
    // }
}
    

void update_cruise_path_distances() {
    switch (cruise_path_index) {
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
 
// ------------------ 避障控制 ------------------
bool fly_to_point_with_avoidance(ros::Publisher& pub, float tx, float ty, float tz) {
    ros::Rate rate(20.0);
    geometry_msgs::PoseStamped sp;

    const float MIN_RESPONSE_THRESHOLD = 0.25;   // 飞控可响应的最小位�?  
    const float alpha = 0.15;                      // 平滑系数

    // 平滑状态量（应�?static 或全局�?    
    static float smooth_repulse_x = 0.0;
    static float smooth_repulse_y = 0.0;

    while (ros::ok()) {
        ros::spinOnce();

        float cur_x = local_pos.pose.pose.position.x;
        float cur_y = local_pos.pose.pose.position.y;

        /* ---------- 1. 到达目标判断 ---------- */
        float dx = tx - cur_x;
        float dy = ty - cur_y;
        
        /* ---------- 2. 计算原始斥力 ---------- */
        float raw_repulse_x = 0.0;
        float raw_repulse_y = 0.0;
        bool avoidance_active = false;

        for (int i = 0; i < 8; i++) {
            if (current_obstacles[i] < (SAFE_DISTANCE_avoid + 0.1)) {
                avoidance_active = true;

                float force = (SAFE_DISTANCE_avoid + 0.1 - current_obstacles[i]) * AVOID_GAIN;
                double angle = i * (PI / 4.0);

                raw_repulse_x -= std::cos(angle) * force;
                raw_repulse_y -= std::sin(angle) * force;
            }
        }

        float raw_norm = std::sqrt(raw_repulse_x*raw_repulse_x +
                                   raw_repulse_y*raw_repulse_y);

        /* ---------- ★FIX 1：raw_norm == 0 防护 ---------- */
        if (avoidance_active && raw_norm > 1e-3) {
            
            /* ---------- ★FIX 2：MIN_RESPONSE 只在危险时放�?---------- */
            if (raw_norm < MIN_RESPONSE_THRESHOLD &&
                raw_norm < MAX_REPULSE * 0.5) {

                raw_repulse_x = (raw_repulse_x / raw_norm) * MIN_RESPONSE_THRESHOLD;
                raw_repulse_y = (raw_repulse_y / raw_norm) * MIN_RESPONSE_THRESHOLD;
            }

            /* ---------- 最大偏移限�?---------- */
            if (raw_norm > MAX_REPULSE) {
                raw_repulse_x = (raw_repulse_x / raw_norm) * MAX_REPULSE;
                raw_repulse_y = (raw_repulse_y / raw_norm) * MAX_REPULSE;
            }
        } else {
            // 没有有效斥力
            raw_repulse_x = 0.0;
            raw_repulse_y = 0.0;
        }
 
        /* ---------- 平滑滤波 ---------- */
        smooth_repulse_x = (1.0 - alpha) * smooth_repulse_x + alpha * raw_repulse_x;
        smooth_repulse_y = (1.0 - alpha) * smooth_repulse_y + alpha * raw_repulse_y;

        /* ---------- ★FIX 3：无障碍时斥力自动衰�?---------- */
        if (!avoidance_active) {
            smooth_repulse_x *= 0.9;
            smooth_repulse_y *= 0.9;
        }
 
        /* ---------- 3. 发布 setpoint ---------- */
        sp.header.stamp = ros::Time::now();
        sp.header.frame_id = "map";
        sp.pose.position.z = tz;
        sp.pose.orientation = local_pos.pose.pose.orientation;

        if (avoidance_active || std::fabs(smooth_repulse_x) > 0.05) {
            // 避障中：当前位置 + 平滑斥力
            sp.pose.position.x = cur_x + smooth_repulse_x;
            sp.pose.position.y = cur_y + smooth_repulse_y;
            ROS_INFO("position_mubiaodianwei_x = %f, position_mubiaodianwei_y = %f", sp.pose.position.x, sp.pose.position.y);
        } else {
            // 正常飞向目标
            sp.pose.position.x = tx;
            sp.pose.position.y = ty;
            ROS_INFO("position_mubiaodianwei_x = %f, position_mubiaodianwei_y = %f", sp.pose.position.x, sp.pose.position.y);
            
        }

        if (std::sqrt(dx*dx + dy*dy) < 0.2) {
            // 到达目标，清空避障残�?            smooth_repulse_x = 0.0;
            smooth_repulse_y = 0.0;
            return true;//测试阶段使用false查看避障功能
            
        } 

         
        pub.publish(sp);
        rate.sleep();
    }
  
    return false;
  
}

 
// ------------------ 主程�?------------------
int main(int argc, char** argv) {
    ros::init(argc, argv, "uav_avoidance_mission");
    ros::NodeHandle nh;

    ros::Publisher local_pos_pub = nh.advertise<geometry_msgs::PoseStamped>("mavros/setpoint_position/local", 10);
    ros::Subscriber state_sub = nh.subscribe<mavros_msgs::State>("mavros/state", 10, state_cb);
    ros::Subscriber local_pos_sub = nh.subscribe<nav_msgs::Odometry>("/mavros/local_position/odom", 10, local_pos_cb);
    ros::Subscriber obstacle_sub = nh.subscribe("/wall_distance/sectors", 1, obstacle_cb);
    ros::Subscriber wall_sub = nh.subscribe("/wall_distance/distance", 1, wall_distance_date);


    ros::ServiceClient arming_client = nh.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");
    ros::ServiceClient set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");

    ros::Rate rate(50.0);
  

    // 等待连接
    while(ros::ok() && !current_state.connected) {
        ros::spinOnce();
        rate.sleep();
    }

    // ------------------ 起飞保持不变 ------------------
    geometry_msgs::PoseStamped pose;
    pose.pose.position.z = init_position_z_take_off + ALTITUDE;
    pose.pose.position.x = init_position_x_take_off;
    pose.pose.position.y = init_position_y_take_off;
    for(int i = 100; ros::ok() && i > 0; --i) {
        local_pos_pub.publish(pose);
        ros::spinOnce();
        rate.sleep();
    }

    mavros_msgs::SetMode offb_set_mode;
    offb_set_mode.request.custom_mode = "OFFBOARD";
    mavros_msgs::CommandBool arm_cmd;
    arm_cmd.request.value = true;
    ros::Time last_request = ros::Time::now();

    while(ros::ok()) {
        if(current_state.mode != "OFFBOARD" && (ros::Time::now() - last_request > ros::Duration(5.0))) {
            set_mode_client.call(offb_set_mode);
            last_request = ros::Time::now();
        } else if(!current_state.armed && (ros::Time::now() - last_request > ros::Duration(5.0))) {
            arming_client.call(arm_cmd);
            last_request = ros::Time::now();
        }
        if(fabs(local_pos.pose.pose.position.z - (init_position_z_take_off + ALTITUDE)) < 0.1) break;
        local_pos_pub.publish(pose);
        ros::spinOnce();
        rate.sleep();
    }
  
    
    // ------------------ Mission 0-3 飞向右下�?------------------
    local_x = local_pos.pose.pose.position.x;
    local_y = local_pos.pose.pose.position.y;
    ros::Time record_time = ros::Time::now();

    ROS_INFO("xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx");
    ROS_INFO("left_distance:%f, right_distace:%f", left_distance, right_distance);

    while(ros::ok()) {
        switch (mission_num) {
            case 0:
                pose.pose.position.y = local_y - right_distance + SAFE_DISTANCE;
                mission_num = 99; break;
            case 1:
                if(right_distance < SAFE_DISTANCE + 0.2) {
                    local_x = local_pos.pose.pose.position.x;
                    local_y = local_pos.pose.pose.position.y;
                    mission_num = 2;
                } break;
            case 2:
                pose.pose.position.x = local_x - back_distance + SAFE_DISTANCE;
                mission_num = 3; break;
            case 3:
                if(back_distance < SAFE_DISTANCE + 0.2) {
                    local_x = local_pos.pose.pose.position.x;
                    local_y = local_pos.pose.pose.position.y;
                    mission_num = 100;
                } break;
            case 99:
                if(ros::Time::now() - record_time > ros::Duration(2.0)) {
                    distance_curise();
                    mission_num = 1;
                } break;
        }
        if(mission_num == 100) break;
        pose.header.stamp = ros::Time::now(); 
        local_pos_pub.publish(pose);
        ros::spinOnce();
        rate.sleep();
    }
      /*
    */
    ROS_INFO("xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx");
    ROS_INFO("left_distance:%f, right_distace:%f", left_distance, right_distance);

    // ------------------ 巡航开�?------------------
    local_x = local_pos.pose.pose.position.x;
    local_y = local_pos.pose.pose.position.y;
    
    int time = 0;  //记录目标�?    
    float target_distance_ending_x = 0;
    float target_distance_ending_y = 0;

    ROS_INFO("xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx");
    ROS_INFO("left_distance:%f, right_distace:%f", left_distance, right_distance);

    while(ros::ok() && cruise_path_index < 11) {
        update_cruise_path_distances();
        ROS_INFO("xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx");
        ROS_INFO("left_distance:%f, right_distace:%f", left_distance, right_distance);
        
        // ROS_INFO("Going to Cruise Point %d", cruise_path_index);
        if(fly_to_point_with_avoidance(local_pos_pub, target_distance_x, target_distance_y, ALTITUDE)) {
            ROS_INFO("Point %d Reached", cruise_path_index);
            cruise_path_index++;
        } 
    }
    

    // ------------------ 自动着�?------------------
    offb_set_mode.request.custom_mode = "AUTO.LAND";
    set_mode_client.call(offb_set_mode);

    ROS_INFO("Mission Finished. Landing.");
/*
*/
    return 0;
}
