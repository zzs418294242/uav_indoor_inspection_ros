#include "ros/ros.h"
#include "std_msgs/Float32MultiArray.h"
#include "livox_ros_driver2/CustomMsg.h"
#include <vector>
#include <cmath>
#include <algorithm>
#include <limits>

struct Point3D {
    float x;
    float y;
    float z;
    float dist; // 保存点到雷达的平面距离，避免重复计算
};

// 高效中位数计算
float calculateMedian(std::vector<float>& data) {
    if (data.empty()) return std::numeric_limits<float>::infinity();
    size_t mid = data.size() / 2;
    std::nth_element(data.begin(), data.begin() + mid, data.end());
    float med = data[mid];
    if (data.size() % 2 == 0) {
        auto max_it = std::max_element(data.begin(), data.begin() + mid);
        med = (*max_it + med) / 2.0f;
    }
    return med;
}

class ObstacleDistanceCalculator {
public:
    ObstacleDistanceCalculator() : nh_("~") {
        nh_.param<double>("z_min", z_min_, -0.3); 
        nh_.param<double>("z_max", z_max_, 0.3);
        nh_.param<int>("min_points", min_points_, 5);
        nh_.param<int>("num_sectors", num_sectors_, 8);
        nh_.param<double>("self_filter_radius", self_filter_radius_, 0.2); 

        cloud_sub_ = nh_.subscribe("/livox/lidar", 1, &ObstacleDistanceCalculator::cloudCallback, this);
        distance_pub_ = nh_.advertise<std_msgs::Float32MultiArray>("/wall_distance/sectors", 5);

        ROS_INFO("Obstacle Detector Initialized: %d sectors, Z: [%.2f, %.2f]", 
            num_sectors_, z_min_, z_max_);
    }

    void cloudCallback(const livox_ros_driver2::CustomMsg::ConstPtr& msg) {
        std::vector<std::vector<Point3D>> sectors(num_sectors_);
        const double sector_width = 2.0 * M_PI / num_sectors_;

        for (const auto& p : msg->points) {
            // 高度过滤
            if (p.z < z_min_ || p.z > z_max_) continue;

            // 计算欧几里得距离
            float dist = std::sqrt(p.x * p.x + p.y * p.y);

            // 自过滤
            if (dist < self_filter_radius_) continue;

            // 扇区索引
            double angle = std::atan2(p.y, p.x) + (sector_width / 2.0);
            if (angle < 0) angle += 2.0 * M_PI;
            if (angle >= 2.0 * M_PI) angle -= 2.0 * M_PI;

            int idx = static_cast<int>(angle / sector_width) % num_sectors_;
            sectors[idx].push_back({p.x, p.y, p.z, dist}); // 保存距离
        }

        // 计算每个扇区中位数距离
        std_msgs::Float32MultiArray dist_msg;
        dist_msg.data.reserve(num_sectors_);

        for (int i = 0; i < num_sectors_; ++i) {
        dist_msg.data.push_back(calculateSectorDistance(sectors[i]));
        }

        distance_pub_.publish(dist_msg);
    }

private:
    ros::NodeHandle nh_;
    ros::Subscriber cloud_sub_;
    ros::Publisher distance_pub_;
    double z_min_, z_max_, self_filter_radius_;
    int min_points_;
    int num_sectors_;

    float calculateSectorDistance(const std::vector<Point3D>& points) {
        if (points.size() < min_points_) return 999.0f;

        std::vector<float> dists;
        dists.reserve(points.size());
        for (const auto& p : points) {
            dists.push_back(p.dist); // 直接使用预先计算的距离
        }
        return calculateMedian(dists);
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "obstacle_sector_calculator");
    ObstacleDistanceCalculator calculator;
    ros::spin();
    return 0;
}

