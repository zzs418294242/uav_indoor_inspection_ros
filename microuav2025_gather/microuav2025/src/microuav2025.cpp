#include "lib_library.h"
#include "microuav2025_api.h"

int main(int argc, char** argv) {
  setlocale(LC_ALL, "");
  ros::init(argc, argv, "microuav2025_node");
  ros::NodeHandle nh;

  MICROUAV2025 uav(nh);
  ros::Rate rate(20);

  static constexpr float height_global = 0.55f;

  if (!uav.initializeAndTakeoff(height_global, 15.0f)) {
    ROS_ERROR("起飞失败，任务终止");
    return 1;
  }

  int mission_stage = 0;

  while (ros::ok()) {
    switch (mission_stage) {
      case 0:  // 阶段0：起飞
        if (lib_time_record_func(3.0f, ros::Time::now())) {
          ROS_INFO("阶段0：起飞成功，准备前往二维码区域");
          mission_stage = 1;
        }
        break;

      case 1:  // 阶段1：导航到二维码区域
        if (uav.goToLocalPosition(1.0f, 0.0f, height_global, 0, 0.2f)) {
          if (lib_time_record_func(1.0f, ros::Time::now())) {
            ROS_INFO("阶段1：已稳定到达二维码区域，等待识别...");
            mission_stage = 2;
          }
        }
        break;

      case 2:  // 阶段2：等待二维码识别
        if (uav.getQrDirection() == "left" || uav.getQrDirection() == "right") {
          ROS_INFO("阶段2：二维码识别完成，方向为 %s",
                   uav.getQrDirection().c_str());
          mission_stage = 3;
        } else {
          ROS_INFO_THROTTLE(2, "阶段2：等待二维码识别中...");
        }
        break;

      case 3:  // 阶段3：导航至目标点1（含自动精定位）
        if (uav.navigationToLocalPosition(2.3f, 1.5f, height_global, 0, 0.4f)) {
          if (lib_time_record_func(1.0f, ros::Time::now())) {
            ROS_INFO("阶段3：目标点1已精确定位并稳定，准备执行投放");
            mission_stage = 4;
          } else {
            ROS_INFO_THROTTLE(1, "阶段3：目标点1已到达，等待稳定...");
          }
        }
        break;

      case 4:  // 阶段4：执行YOLO识别与投放（点1）
        if (uav.trackYoloAndDrop(0.3f, 0.3f, 30, 10, 10)) {
          ROS_INFO("阶段4：投放完成，前往目标点2");
          mission_stage = 5;
        } else if (lib_time_record_func(30.0f, ros::Time::now())) {
          ROS_WARN("阶段4：目标点1未识别成功，跳过执行前往目标点2");
          uav.resetSafePosition();
          mission_stage = 5;
        }
        break;

      case 5:  // 阶段5：导航至目标点2（含自动精定位）
        if (uav.navigationToLocalPosition(2.3f, -1.5f, height_global, 0,
                                          0.4f)) {
          if (lib_time_record_func(1.0f, ros::Time::now())) {
            ROS_INFO("阶段5：目标点2已精确定位并稳定，准备执行投放");
            mission_stage = 6;
          } else {
            ROS_INFO_THROTTLE(1, "阶段5：目标点2已到达，等待稳定...");
          }
        }
        break;

      case 6:  // 阶段6：执行YOLO识别与投放（点2）
        if (uav.trackYoloAndDrop(0.3f, 0.35f, 20, 10, 10)) {
          ROS_INFO("阶段6：目标点2投放完成，根据二维码方向降落");
          mission_stage = (uav.getQrDirection() == "left") ? 7 : 8;
        } else if (lib_time_record_func(10.0f, ros::Time::now())) {
          ROS_WARN("阶段6：目标点2识别超时，跳转至降落");
          uav.resetSafePosition();
          mission_stage = (uav.getQrDirection() == "left") ? 7 : 8;
        }
        break;

      case 7:  // 阶段7：导航至左侧降落点
        if (uav.navigationToLocalPosition(0.0f, 1.5f, height_global, 0, 0.4f)) {
          if (lib_time_record_func(1.0f, ros::Time::now())) {
            ROS_INFO("阶段7：已到达左侧降落点，准备降落");
            mission_stage = 9;
          }
        }
        break;

      case 8:  // 阶段8：导航至右侧降落点
        if (uav.navigationToLocalPosition(0.0f, -1.5f, height_global, 0,
                                          0.4f)) {
          if (lib_time_record_func(1.0f, ros::Time::now())) {
            ROS_INFO("阶段8：已到达右侧降落点，准备降落");
            mission_stage = 9;
          }
        }
        break;

      case 9:  // 阶段9：降落完成
        if (uav.land(0.5f)) {
          ROS_INFO("阶段9：任务完成，准备降落或返航");
          mission_stage = 10;
        }
        break;

      case 10:  // 阶段10：结束
        ROS_INFO("任务已完成");
        ros::shutdown();
        return 0;
        break;

      default:
        ROS_WARN("未知任务阶段：%d", mission_stage);
        break;
    }

    uav.setpointPublish();
    ros::spinOnce();
    rate.sleep();
  }

  return 0;
}
