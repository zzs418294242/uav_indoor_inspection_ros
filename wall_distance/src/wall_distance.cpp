#include "ros/ros.h"
#include "std_msgs/Float32MultiArray.h"
#include "livox_ros_driver2/CustomMsg.h" // 订阅 Livox 点云消息
#include <vector>
#include <cmath>       // For std::atan2, std::abs, M_PI
#include <algorithm>   // For std::sort

// 定义一个简单的点结构体，用于存储x, y, z坐标
struct Point3D {
    float x;
    float y;
    float z;
}; 

// 辅助函数：计算一组浮点数的中间值
float calculateMedian(std::vector<float>& data) {
    if (data.empty()) {
        return std::numeric_limits<float>::infinity(); // 没有数据，返回无穷大 
    }
    // 对数据进行排序，然后找到中位数
    std::sort(data.begin(), data.end());
    size_t mid = data.size() / 2;
    if (data.size() % 2 == 0) {
        // 偶数个元素，取中间两个的平均值
        return (data[mid - 1] + data[mid]) / 2.0f;
    } else {
        // 奇数个元素，取中间值
        return data[mid];
    }
}

class WallDistanceCalculator {
public:
    WallDistanceCalculator() : nh_("~") { // "~" 表示节点句柄，用于获取私有参数
        // 从参数服务器获取配置参数
        nh_.param<double>("z_min", z_min_, 0.4);
        nh_.param<double>("z_max", z_max_, 0.8);
        nh_.param<double>("angle_threshold", angle_threshold_, 0.2); // 弧度
        nh_.param<int>("min_points", min_points_, 20);
 
        // 订阅 Livox 点云话题
        cloud_sub_ = nh_.subscribe("/livox/lidar", 1, &WallDistanceCalculator::cloudCallback, this);

        // 发布四个方向的墙体距离
        distance_pub_ = nh_.advertise<std_msgs::Float32MultiArray>("/wall_distance/distance", 5);

        ROS_INFO("  Initate Successfully");
        ROS_INFO("  Z_range: %.2f ~ %.2f meters", z_min_, z_max_);
        ROS_INFO("  the threshold of direction_angle: %.1f ", angle_threshold_ * 180.0 / M_PI);
        ROS_INFO("  min_points_limit: %d", min_points_);
    }

    void cloudCallback(const livox_ros_driver2::CustomMsg::ConstPtr& msg) {
        // 1. 将 Livox CustomMsg 的点数据提取到临时向量
        std::vector<Point3D> all_points;
        all_points.reserve(msg->points.size()); // 预留空间以提高效率

        for (const auto& p : msg->points) {
            all_points.push_back({p.x, p.y, p.z}); // 使用自定义的 Point3D 结构体
        }

        if (all_points.size() < min_points_) {
            ROS_WARN("原始点云点数过少，跳过处理。当前点数: %zu", all_points.size());
            return;
        }

        // 2. Z轴过滤：保留在指定高度范围内的点
        std::vector<Point3D> filtered_points;
        filtered_points.reserve(all_points.size());
        for (const auto& p : all_points) {
            if (p.z >= z_min_ && p.z <= z_max_) {
                filtered_points.push_back(p);
            }
        } 

        if (filtered_points.size() < min_points_) {
            ROS_WARN("Z轴过滤后点云点数过少，跳过处理。当前点数: %zu", filtered_points.size());
            return;
        }

        // 3. 按方向分类点云
        std::vector<Point3D> front_points, back_points, left_points, right_points;
        front_points.reserve(filtered_points.size()/4); // 粗略预留空间
        back_points.reserve(filtered_points.size()/4);
        left_points.reserve(filtered_points.size()/4);
        right_points.reserve(filtered_points.size()/4);

        for (const auto& p : filtered_points) {
            float x = p.x;
            float y = p.y;

            // 计算点在 XY 平面上的极角 (弧度)，范围从 -pi 到 pi
            float angle = std::atan2(y, x);

            // 判断点所属的方向
            // 前方：角度接近 0 (X轴正方向)
            if (angle > -angle_threshold_ && angle < angle_threshold_) {
                front_points.push_back(p);
            }
            // 后方：角度接近 pi 或 -pi (X轴负方向)
            else if ((angle > M_PI - angle_threshold_ && angle <= M_PI) ||
                     (angle >= -M_PI && angle < -M_PI + angle_threshold_)) {
                back_points.push_back(p);
            }
            // 左方：角度接近 pi/2 (Y轴正方向)
            else if (angle > M_PI/2 - angle_threshold_ && angle < M_PI/2 + angle_threshold_) {
                left_points.push_back(p);
            }
            // 右方：角度接近 -pi/2 (Y轴负方向)
            else if (angle > -M_PI/2 - angle_threshold_ && angle < -M_PI/2 + angle_threshold_) {
                right_points.push_back(p);
            }
            // 其他角度的点将被忽略
        }

        // 4. 计算各方向的墙体距离
        float front_dist = calculateDirectionalDistance(front_points, "front");
        float back_dist = calculateDirectionalDistance(back_points, "back");
        float left_dist = calculateDirectionalDistance(left_points, "left");
        float right_dist = calculateDirectionalDistance(right_points, "right");

        // 5. 发布距离数据
        std_msgs::Float32MultiArray combined_msg;
        combined_msg.data.push_back(front_dist);
        combined_msg.data.push_back(back_dist);
        combined_msg.data.push_back(left_dist);
        combined_msg.data.push_back(right_dist);
        distance_pub_.publish(combined_msg);

        // 6. 输出日志信息
        ROS_INFO("Distance: front=%.2fm, back=%.2fm, left=%.2fm, right=%.2fm",
                 front_dist, back_dist, left_dist, right_dist);
    } 

private:
    ros::NodeHandle nh_;
    ros::Subscriber cloud_sub_;
    ros::Publisher distance_pub_;

    double z_min_;
    double z_max_;
    double angle_threshold_;
    int min_points_;

    // 辅助函数：计算某个方向上点云到原点的距离中位数
    float calculateDirectionalDistance(const std::vector<Point3D>& points, const std::string& direction) {
        if (points.empty()) {
            return std::numeric_limits<float>::infinity();
        }

        std::vector<float> distances;
        distances.reserve(points.size());

        for (const auto& p : points) {
            if (direction == "front" || direction == "back") {
                // 对于前/后方，距离是点的 X 坐标的绝对值
                distances.push_back(std::abs(p.x));
            } else { // "left" or "right"
                // 对于左/右方，距离是点的 Y 坐标的绝对值
                distances.push_back(std::abs(p.y));
            }
        }
        return calculateMedian(distances);
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "wall_distance_calculator_cpp_no_eigen");
    WallDistanceCalculator calculator;
    ros::spin(); // 进入 ROS 事件循环
    return 0;
}