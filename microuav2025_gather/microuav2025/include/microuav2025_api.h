#ifndef MICROUAV2025_API_H
#define MICROUAV2025_API_H

#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/CommandLong.h>
#include <mavros_msgs/PositionTarget.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <nav_msgs/Odometry.h>
#include <quadrotor_msgs/PositionCommand.h>
#include <ros/ros.h>
#include <std_msgs/String.h>
#include <tf/transform_datatypes.h>
#include <yolov8_ros_msgs/BoundingBoxes.h>

#include <string>

#include "lib_library.h"

class MICROUAV2025 {
 public:
  explicit MICROUAV2025(ros::NodeHandle& nh);

  // 控制接口
  bool initializeAndTakeoff(float rel_z = 0.6f, float timeout = 15.0f);
  bool goToLocalPosition(float dx, float dy, float dz, float relative_yaw,
                         float tol = 0.2);
  bool navigationToLocalPosition(float dx, float dy, float dz,
                                 float relative_yaw, float tol = 0.2);
  bool trackYoloAndDrop(float drop_height = 0.3f, float max_distance = 0.35f,
                        int tol = 30, int pwm_5 = 10, int pwm_6 = 10);
  void resetSafePosition();
  void setpointPublish();
  std::string getQrDirection() const;
  bool isYoloRecognized() const;
  bool land(float descend_z = 0.5f);

  struct YoloBox {
    std::string Class;
    float probability;
    float cameraXCenter, cameraYCenter;
  };

 private:
  float distanceTo(float target_x, float target_y, float target_z) const;
  // MAVROS组件回调
  void mavros_state_cb(const mavros_msgs::State::ConstPtr& msg);
  void mavros_local_position_odom_cb(const nav_msgs::Odometry::ConstPtr& msg);
  // 非MAVROS组件回调
  void ego_planner_pos_cmd_cb(
      const quadrotor_msgs::PositionCommand::ConstPtr& msg);
  void qr_code_info_cb(const std_msgs::String::ConstPtr& msg);
  void yolo_info_cb(const yolov8_ros_msgs::BoundingBoxes::ConstPtr& msg);

  // ROS及MAVROS组件
  ros::NodeHandle nh_;
  ros::Subscriber mavros_state_sub_, mavros_local_position_odom_sub_;
  ros::Publisher mavros_setpoint_raw_local_pub_;
  ros::ServiceClient mavros_cmd_arming_client_, mavros_set_mode_client_,
      mavros_cmd_command_client_;

  // 非MAVROS组件(ego避障规划器以及二维码识别)
  ros::Subscriber ego_planner_pos_cmd_sub_, qr_code_info_sub_, yolo_info_sub_;
  ros::Publisher goal_pub_;

  // MAVROS相关变量
  bool is_position_inited_ = false;
  mavros_msgs::State current_mavros_state_;
  nav_msgs::Odometry current_local_position_odom_;
  mavros_msgs::PositionTarget current_target_;
  float initial_x_ = 0.0f, initial_y_ = 0.0f, initial_z_ = 0.0f,
        initial_yaw_ = 0.0f;
  float current_x_ = 0.0f, current_y_ = 0.0f, current_z_ = 0.0f,
        current_yaw_ = 0.0f;

  // EGO 规划器指令缓存
  quadrotor_msgs::PositionCommand ego_cmd_;
  bool ego_cmd_received_ = false;
  // qr 二维码识别信息缓存
  std::string qr_word_1_, qr_word_2_, qr_direction_;
  bool qr_info_received_ = false;
  // yolo识别信息缓存
  YoloBox yolo_box_info_;
  float integral_error_x_ = 0.0f;
  float integral_error_y_ = 0.0f;
  bool is_safe_pos_inited_ = false;
  float safe_x_ = 0.0f, safe_y_ = 0.0f, safe_z_ = 0.0f, safe_yaw_ = 0.0f;
};

#endif  // MICROUAV2025_API_H