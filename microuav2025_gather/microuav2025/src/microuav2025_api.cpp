#include "microuav2025_api.h"

MICROUAV2025::MICROUAV2025(ros::NodeHandle& nh) : nh_(nh) {
  // 初始化MAVROS组件
  mavros_state_sub_ =
      nh_.subscribe("/mavros/state", 10, &MICROUAV2025::mavros_state_cb, this);
  mavros_local_position_odom_sub_ =
      nh_.subscribe("/mavros/local_position/odom", 10,
                    &MICROUAV2025::mavros_local_position_odom_cb, this);
  mavros_setpoint_raw_local_pub_ = nh_.advertise<mavros_msgs::PositionTarget>(
      "/mavros/setpoint_raw/local", 100);
  mavros_cmd_arming_client_ =
      nh_.serviceClient<mavros_msgs::CommandBool>("/mavros/cmd/arming");
  mavros_set_mode_client_ =
      nh_.serviceClient<mavros_msgs::SetMode>("/mavros/set_mode");
  mavros_cmd_command_client_ =
      nh_.serviceClient<mavros_msgs::CommandLong>("/mavros/cmd/command");

  // 非mavros组件
  ego_planner_pos_cmd_sub_ =
      nh_.subscribe("/drone_0_planning/pos_cmd", 10,
                    &MICROUAV2025::ego_planner_pos_cmd_cb, this);
  qr_code_info_sub_ =
      nh_.subscribe("/qr_code_data", 10, &MICROUAV2025::qr_code_info_cb, this);
  yolo_info_sub_ = nh_.subscribe("/yolov8/BoundingBoxes", 10,
                                 &MICROUAV2025::yolo_info_cb, this);
  goal_pub_ =
      nh.advertise<geometry_msgs::PoseStamped>("/move_base_simple/goal", 1);
}

bool MICROUAV2025::initializeAndTakeoff(float rel_z, float timeout) {
  ros::Rate rate(20);

  // ✅ 等待 MAVROS 和飞控连接
  while (!current_mavros_state_.connected && ros::ok()) {
    ROS_INFO_THROTTLE(1.0, "等待 MAVROS 连接中...");
    ros::spinOnce();
    rate.sleep();
  }

  ROS_INFO("MAVROS 连接成功，进行100次初始化回调");

  for (int i = 0; i < 100 && ros::ok(); ++i) {
    ros::spinOnce();
    rate.sleep();
  }

  goToLocalPosition(0.0f, 0.0f, rel_z, 0.0f, 0.2f);

  for (int i = 0; i < 100 && ros::ok(); ++i) {
    setpointPublish();
    ros::spinOnce();
    rate.sleep();
  }
  if (!is_position_inited_) {
    ROS_WARN("初始位置未就绪，无法执行初始化起飞");
    return false;
  }
  ros::Time start_time = ros::Time::now();
  ros::Time last_request = ros::Time::now();
  bool is_offboard_mode = false;
  bool is_armed = false;

  while (ros::ok()) {
    setpointPublish();
    ros::Time now = ros::Time::now();

    if (!is_offboard_mode && current_mavros_state_.mode != "OFFBOARD" &&
        (now - last_request > ros::Duration(1.0))) {
      mavros_msgs::SetMode mode_cmd;
      mode_cmd.request.custom_mode = "OFFBOARD";
      if (mavros_set_mode_client_.call(mode_cmd) &&
          mode_cmd.response.mode_sent) {
        is_offboard_mode = true;
        ROS_INFO("OFFBOARD 模式切换成功");
      }
      last_request = now;
    }

    if (is_offboard_mode && !is_armed &&
        (now - last_request > ros::Duration(1.0)) &&
        !current_mavros_state_.armed) {
      mavros_msgs::CommandBool arm_cmd;
      arm_cmd.request.value = true;
      if (mavros_cmd_arming_client_.call(arm_cmd) && arm_cmd.response.success) {
        is_armed = true;
        ROS_INFO("飞控已解锁");
      }
      last_request = now;
    }
    // 判定是否成功起飞
    if (std::fabs(current_z_ - initial_z_ - rel_z) < 0.1f) {
      ROS_INFO("起飞完成，高度稳定，准备执行任务");
      return true;
    }
    // 超时退出
    if (now - start_time > ros::Duration(timeout)) {
      ROS_WARN("初始化起飞超时 %.1f 秒", timeout);
      return false;
    }
    ros::spinOnce();
    rate.sleep();
  }
  return false;
}

bool MICROUAV2025::goToLocalPosition(float dx, float dy, float dz,
                                     float relative_yaw, float tol) {
  if (!is_position_inited_) return false;

  float cos_yaw = cos(initial_yaw_);
  float sin_yaw = sin(initial_yaw_);

  float rotated_dx = cos_yaw * dx - sin_yaw * dy;
  float rotated_dy = sin_yaw * dx + cos_yaw * dy;

  float target_x = initial_x_ + rotated_dx;
  float target_y = initial_y_ + rotated_dy;
  float target_z = initial_z_ + dz;
  float target_yaw = initial_yaw_ + relative_yaw;

  current_target_.header.stamp = ros::Time::now();
  current_target_.coordinate_frame =
      mavros_msgs::PositionTarget::FRAME_LOCAL_NED;
  current_target_.type_mask = mavros_msgs::PositionTarget::IGNORE_VX |
                              mavros_msgs::PositionTarget::IGNORE_VY |
                              mavros_msgs::PositionTarget::IGNORE_VZ |
                              mavros_msgs::PositionTarget::IGNORE_AFX |
                              mavros_msgs::PositionTarget::IGNORE_AFY |
                              mavros_msgs::PositionTarget::IGNORE_AFZ |
                              mavros_msgs::PositionTarget::FORCE |
                              mavros_msgs::PositionTarget::IGNORE_YAW_RATE;
  current_target_.position.x = target_x;
  current_target_.position.y = target_y;
  current_target_.position.z = target_z;
  current_target_.yaw = target_yaw;

  return distanceTo(target_x, target_y, target_z) < tol;
}

bool MICROUAV2025::navigationToLocalPosition(float dx, float dy, float dz,
                                             float relative_yaw, float tol) {
  if (!is_position_inited_) return false;

  float cos_yaw = cos(initial_yaw_);
  float sin_yaw = sin(initial_yaw_);

  float rotated_dx = cos_yaw * dx - sin_yaw * dy;
  float rotated_dy = sin_yaw * dx + cos_yaw * dy;

  float target_x = initial_x_ + rotated_dx;
  float target_y = initial_y_ + rotated_dy;
  float target_z = initial_z_ + dz;
  float target_yaw = initial_yaw_ + relative_yaw;

  static float last_x = 0.0f, last_y = 0.0f, last_z = 0.0f, last_yaw = 0.0f;
  static int publish_counter = 0;

  if (std::fabs(target_x - last_x) > 1e-3 ||
      std::fabs(target_y - last_y) > 1e-3 ||
      std::fabs(target_z - last_z) > 1e-3 ||
      std::fabs(target_yaw - last_yaw) > 1e-3) {
    last_x = target_x;
    last_y = target_y;
    last_z = target_z;
    last_yaw = target_yaw;
    publish_counter = 30;
  }

  if (publish_counter > 0) {
    geometry_msgs::PoseStamped goal;
    goal.header.stamp = ros::Time::now();
    goal.header.frame_id = "map";
    goal.pose.position.x = target_x;
    goal.pose.position.y = target_y;
    goal.pose.position.z = target_z;
    goal.pose.orientation = tf::createQuaternionMsgFromYaw(target_yaw);
    goal_pub_.publish(goal);
    --publish_counter;

    ROS_INFO_THROTTLE(1, "[导航] 目标: x=%.2f y=%.2f z=%.2f yaw=%.2f", target_x,
                      target_y, target_z, target_yaw);
  }

  if (ego_cmd_received_) {
    current_target_.header.stamp = ros::Time::now();
    current_target_.coordinate_frame =
        mavros_msgs::PositionTarget::FRAME_LOCAL_NED;
    current_target_.type_mask = mavros_msgs::PositionTarget::IGNORE_PX |
                                mavros_msgs::PositionTarget::IGNORE_PY |
                                mavros_msgs::PositionTarget::IGNORE_VZ |
                                mavros_msgs::PositionTarget::IGNORE_AFX |
                                mavros_msgs::PositionTarget::IGNORE_AFY |
                                mavros_msgs::PositionTarget::IGNORE_AFZ |
                                mavros_msgs::PositionTarget::FORCE |
                                mavros_msgs::PositionTarget::IGNORE_YAW_RATE;
    current_target_.velocity.x = ego_cmd_.velocity.x;
    current_target_.velocity.y = ego_cmd_.velocity.y;
    current_target_.position.z = initial_z_ + dz;
    current_target_.yaw = ego_cmd_.yaw;
  }

  if (distanceTo(target_x, target_y, target_z) < tol) {
    // 用精定位控制目标替换 setpoint
    bool arrived = goToLocalPosition(dx, dy, dz, relative_yaw, tol * 0.5f);
    if (arrived) {
      ROS_INFO_THROTTLE(1, "[导航→点位控制] 已精确到达目标点");
    } else {
      ROS_INFO_THROTTLE(1, "[导航→点位控制] 正在精确靠近目标...");
    }
    return arrived;
  }

  return false;
}

bool MICROUAV2025::trackYoloAndDrop(float drop_height, float max_distance,
                                    int tol, int pwm_5, int pwm_6) {
  // 只记录一次二维码目标类别
  const static std::string class_first = this->qr_word_1_;
  const static std::string class_second = this->qr_word_2_;

  if (!is_safe_pos_inited_ && is_position_inited_) {
    safe_x_ = current_x_;
    safe_y_ = current_y_;
    safe_z_ = current_z_;
    safe_yaw_ = current_yaw_;
    is_safe_pos_inited_ = true;
  }

  if (!is_safe_pos_inited_) return false;

  std::string detected_class = yolo_box_info_.Class;

  // 如果识别到的目标不匹配二维码任务
  if (detected_class != class_first && detected_class != class_second) {
    ROS_WARN("YOLO识别目标 %s 不属于二维码目标 %s 或 %s",
             detected_class.c_str(), class_first.c_str(), class_second.c_str());

    current_target_.header.stamp = ros::Time::now();
    current_target_.coordinate_frame =
        mavros_msgs::PositionTarget::FRAME_LOCAL_NED;
    current_target_.type_mask = mavros_msgs::PositionTarget::IGNORE_VX |
                                mavros_msgs::PositionTarget::IGNORE_VY |
                                mavros_msgs::PositionTarget::IGNORE_VZ |
                                mavros_msgs::PositionTarget::IGNORE_AFX |
                                mavros_msgs::PositionTarget::IGNORE_AFY |
                                mavros_msgs::PositionTarget::IGNORE_AFZ |
                                mavros_msgs::PositionTarget::FORCE |
                                mavros_msgs::PositionTarget::IGNORE_YAW_RATE;
    current_target_.position.x = safe_x_;
    current_target_.position.y = safe_y_;
    current_target_.position.z = safe_z_;
    current_target_.yaw = safe_yaw_;
    return false;
  }

  // 计算图像误差
  float err_x = yolo_box_info_.cameraXCenter - 320.0f;
  float err_y = yolo_box_info_.cameraYCenter - 240.0f;

  // PI 积分控制
  integral_error_x_ += err_x;
  integral_error_y_ += err_y;
  integral_error_x_ = std::clamp(integral_error_x_, -1000.0f, 1000.0f);
  integral_error_y_ = std::clamp(integral_error_y_, -1000.0f, 1000.0f);

  float Kp = 0.003f;
  float Ki = 0.0002f;
  float offset_x = -(Kp * err_y + Ki * integral_error_y_);
  float offset_y = -(Kp * err_x + Ki * integral_error_x_);

  float step_mag = std::sqrt(offset_x * offset_x + offset_y * offset_y);
  if (step_mag > max_distance) {
    float scale = max_distance / step_mag;
    offset_x *= scale;
    offset_y *= scale;
  }

  current_target_.header.stamp = ros::Time::now();
  current_target_.coordinate_frame =
      mavros_msgs::PositionTarget::FRAME_LOCAL_NED;
  current_target_.type_mask = mavros_msgs::PositionTarget::IGNORE_VX |
                              mavros_msgs::PositionTarget::IGNORE_VY |
                              mavros_msgs::PositionTarget::IGNORE_VZ |
                              mavros_msgs::PositionTarget::IGNORE_AFX |
                              mavros_msgs::PositionTarget::IGNORE_AFY |
                              mavros_msgs::PositionTarget::IGNORE_AFZ |
                              mavros_msgs::PositionTarget::FORCE |
                              mavros_msgs::PositionTarget::IGNORE_YAW_RATE;

  current_target_.position.x = current_x_ + offset_x;
  current_target_.position.y = current_y_ + offset_y;
  current_target_.position.z = safe_z_;
  current_target_.yaw = safe_yaw_;

  // 判断是否已对准目标
  if (std::abs(err_x) < tol && std::abs(err_y) < tol) {
    ROS_INFO("图像目标已对准，准备投放");

    // 记录当前相对初始坐标位置
    safe_x_ = current_x_ - initial_x_;
    safe_y_ = current_y_ - initial_y_;
    safe_z_ = current_z_ - initial_z_;
    safe_yaw_ = current_yaw_ - initial_yaw_;

    ros::Time start_time = ros::Time::now();
    while (!goToLocalPosition(safe_x_, safe_y_, drop_height, safe_yaw_, 0.2f)) {
      if (ros::Time::now() - start_time > ros::Duration(10.0)) {
        ROS_WARN("下降超时，直接投放");

        break;
      }
      ros::spinOnce();
      ros::Duration(0.05).sleep();
      setpointPublish();
    }

    for (int i = 0; i < 30; ++i) {
      lib_pwm_control(pwm_5, pwm_6);
      mavros_cmd_command_client_.call(lib_ctrl_pwm);
      ROS_INFO_ONCE("投放指令已发送，PWM 5: %d, PWM 6: %d", pwm_5, pwm_6);
      ros::Duration(0.05).sleep();
    }
    start_time = ros::Time::now();
    // 返回原高度
    while (!goToLocalPosition(safe_x_, safe_y_, safe_z_, safe_yaw_, 0.2f)) {
      if (ros::Time::now() - start_time > ros::Duration(10.0)) {
        ROS_WARN("上升超时");
        break;
      }
      ros::spinOnce();
      ros::Duration(0.05).sleep();
      setpointPublish();
    }

    integral_error_x_ = 0.0f;
    integral_error_y_ = 0.0f;
    is_safe_pos_inited_ = false;
    ROS_INFO("任务完成，返回相对位置 (%.2f, %.2f, %.2f), yaw %.2f", safe_x_,
             safe_y_, safe_z_, safe_yaw_);

    return true;
  }
  return false;
}

void MICROUAV2025::resetSafePosition() {
  is_safe_pos_inited_ = false;
  safe_x_ = current_x_;
  safe_y_ = current_y_;
  safe_z_ = current_z_;
  safe_yaw_ = current_yaw_;
  integral_error_x_ = 0.0f;
  integral_error_y_ = 0.0f;
  ROS_INFO("安全位置已重置为当前坐标: (%.2f, %.2f, %.2f), yaw %.2f", safe_x_,
           safe_y_, safe_z_, safe_yaw_);
}

void MICROUAV2025::setpointPublish() {
  mavros_setpoint_raw_local_pub_.publish(current_target_);
}

std::string MICROUAV2025::getQrDirection() const {
  std::string direction = "unknown";
  if (qr_direction_ == "left" || qr_direction_ == "right") {
    direction = qr_direction_;
  }
  return direction;
}

bool MICROUAV2025::isYoloRecognized() const {
  return yolo_box_info_.Class == qr_word_1_ ||
         yolo_box_info_.Class == qr_word_2_;
}

bool MICROUAV2025::land(float descend_z) {
  static bool land_pos_inited = false;
  static float land_x, land_y, land_z, land_yaw;

  if (!land_pos_inited) {
    land_x = current_x_;
    land_y = current_y_;
    land_z = current_z_;
    land_yaw = current_yaw_;
    land_pos_inited = true;
    ROS_INFO("降落起点记录完成：x=%.2f y=%.2f z=%.2f yaw=%.2f", land_x, land_y,
             land_z, land_yaw);
  }

  float target_z = initial_z_ - descend_z;

  // 发送 setpoint 降落控制
  current_target_.header.stamp = ros::Time::now();
  current_target_.coordinate_frame =
      mavros_msgs::PositionTarget::FRAME_LOCAL_NED;
  current_target_.type_mask = mavros_msgs::PositionTarget::IGNORE_VX |
                              mavros_msgs::PositionTarget::IGNORE_VY |
                              mavros_msgs::PositionTarget::IGNORE_VZ |
                              mavros_msgs::PositionTarget::IGNORE_AFX |
                              mavros_msgs::PositionTarget::IGNORE_AFY |
                              mavros_msgs::PositionTarget::IGNORE_AFZ |
                              mavros_msgs::PositionTarget::FORCE |
                              mavros_msgs::PositionTarget::IGNORE_YAW_RATE;

  current_target_.position.x = land_x;
  current_target_.position.y = land_y;
  current_target_.position.z = target_z;
  current_target_.yaw = land_yaw;

  // 判断是否已接近目标高度
  if (std::abs(current_z_ - initial_z_) < 0.15f) {
    ROS_INFO("已到达降落高度");
    return true;
  }
  return false;
}

float MICROUAV2025::distanceTo(float target_x, float target_y,
                               float target_z) const {
  return std::sqrt(std::pow(current_x_ - target_x, 2) +
                   std::pow(current_y_ - target_y, 2) +
                   std::pow(current_z_ - target_z, 2));
}

void MICROUAV2025::mavros_state_cb(const mavros_msgs::State::ConstPtr& msg) {
  current_mavros_state_ = *msg;
}

void MICROUAV2025::mavros_local_position_odom_cb(
    const nav_msgs::Odometry::ConstPtr& msg) {
  current_local_position_odom_ = *msg;

  current_x_ = msg->pose.pose.position.x;
  current_y_ = msg->pose.pose.position.y;
  current_z_ = msg->pose.pose.position.z;

  tf::Quaternion quat;
  tf::quaternionMsgToTF(msg->pose.pose.orientation, quat);
  double roll, pitch, yaw;
  tf::Matrix3x3(quat).getRPY(roll, pitch, yaw);
  current_yaw_ = static_cast<float>(yaw);

  if (!is_position_inited_ && current_x_ != 0.0f && current_y_ != 0.0f &&
      current_z_ != 0.0f && current_yaw_ != 0.0f) {
    initial_x_ = current_x_;
    initial_y_ = current_y_;
    initial_z_ = current_z_;
    initial_yaw_ = current_yaw_;
    is_position_inited_ = true;
    ROS_INFO(
        "Local position initialized: x = %.2f, y = %.2f, z = %.2f, yaw = %.2f",
        initial_x_, initial_y_, initial_z_, initial_yaw_);
  }
}

void MICROUAV2025::ego_planner_pos_cmd_cb(
    const quadrotor_msgs::PositionCommand::ConstPtr& msg) {
  ego_cmd_ = *msg;
  ego_cmd_received_ = true;
}

void MICROUAV2025::qr_code_info_cb(const std_msgs::String::ConstPtr& msg) {
  if (qr_info_received_) return;

  std::stringstream ss(msg->data);
  std::string item;
  std::vector<std::string> parts;

  while (std::getline(ss, item, ',')) {
    parts.push_back(item);
  }

  if (parts.size() == 3) {
    qr_word_1_ = parts[0];
    qr_word_2_ = parts[1];
    qr_direction_ = parts[2];
    qr_info_received_ = true;
    ROS_INFO("二维码信息解析成功: [%s] [%s] [%s]", qr_word_1_.c_str(),
             qr_word_2_.c_str(), qr_direction_.c_str());
  } else {
    ROS_WARN("二维码内容格式异常: %s", msg->data.c_str());
  }
}

void MICROUAV2025::yolo_info_cb(
    const yolov8_ros_msgs::BoundingBoxes::ConstPtr& msg) {
  if (msg->bounding_boxes.empty()) {
    ROS_WARN_THROTTLE(1, "YOLO识别结果为空");
    return;
  }

  // 只取第0个框
  const auto& box = msg->bounding_boxes[0];
  // 计算中心点（相对于图像坐标）
  float cx = (box.xmin + box.xmax) * 0.5f;
  float cy = (box.ymin + box.ymax) * 0.5f;

  // 存入成员结构体
  yolo_box_info_.Class = box.Class;
  yolo_box_info_.probability = box.probability;
  yolo_box_info_.cameraXCenter = cx;
  yolo_box_info_.cameraYCenter = cy;
}
