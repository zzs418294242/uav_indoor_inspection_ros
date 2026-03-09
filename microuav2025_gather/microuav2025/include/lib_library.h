#ifndef __LIB_LIBRARY__
#define __LIB_LIBRARY__

#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/CommandLong.h>
#include <mavros_msgs/State.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <tf/transform_listener.h>

using namespace std;
mavros_msgs::State lib_current_state;
void lib_state_cb(const mavros_msgs::State::ConstPtr& msg);

tf::Quaternion lib_quat;
nav_msgs::Odometry lib_local_pos;
double lib_roll, lib_pitch, lib_yaw;
float lib_init_position_x_take_off = 0;
float lib_init_position_y_take_off = 0;
float lib_init_position_z_take_off = 0;
bool lib_flag_init_position = false;
void lib_lib_local_pos_cb(const nav_msgs::Odometry::ConstPtr& msg);

ros::Time lib_mission_success_time_record;
bool lib_time_record_start_flag = false;
bool lib_time_record_func(float time_duration, ros::Time time_now);

mavros_msgs::CommandLong lib_ctrl_pwm;
void lib_pwm_control(int pwm_channel_5, int pwm_channel_6);

#endif
