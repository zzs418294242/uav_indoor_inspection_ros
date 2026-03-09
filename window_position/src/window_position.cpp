#include <ros/ros.h>
#include <std_msgs/Float32MultiArray.h>
#include <livox_ros_driver2/CustomMsg.h>

#include <map>
#include <vector>
#include <deque>
#include <algorithm>
#include <numeric>
#include <cmath>

class WindowHeightFinder
{
public:
    WindowHeightFinder() : nh_("~")
    {
        // ===== 参数 =====
        nh_.param("dist_to_wall", dist_to_wall_, 1.2);          // 已知墙距
        nh_.param("threshold", threshold_, 0.5);                // 深度突变阈值
        nh_.param("bin_size", bin_size_, 0.05);                 // 高度分桶
        nh_.param("min_height", min_height_, -0.5);             // 扫描高度范围
        nh_.param("max_height", max_height_, 3.0);
        nh_.param("min_points_per_bin", min_pts_, 15);          // 每层最少点数
        nh_.param("confirm_frames", confirm_frames_, 5);        // 连续确认帧数
        nh_.param("stable_eps", stable_eps_, 0.1);              // 高度稳定阈值
        nh_.param("min_window_height", min_window_height_, 0.4);// 最小窗高
        nh_.param("y_limit", y_limit_, 0.2);                    // 只看正前方

        cloud_sub_ = nh_.subscribe("/livox/lidar", 1,
                                   &WindowHeightFinder::cloudCallback, this);
        height_pub_ = nh_.advertise<std_msgs::Float32MultiArray>(
            "window_position/window_height_info", 1);

        ROS_INFO("WindowHeightFinder (real-flight version) started.");
    }

private:
    void cloudCallback(const livox_ros_driver2::CustomMsg::ConstPtr& msg)
    {
        // ===== 1. 高度分桶 =====
        std::map<int, std::vector<float>> z_bins;

        for (const auto& p : msg->points)
        {
            if (std::abs(p.y) > y_limit_) continue;
            if (p.z < min_height_ || p.z > max_height_) continue;

            int idx = static_cast<int>((p.z - min_height_) / bin_size_);
            z_bins[idx].push_back(p.x);
        }

        // ===== 2. 从下往上扫描 =====
        bool detecting = false;
        float bottom_z = -1.0f;
        float top_z = -1.0f;

        for (const auto& kv : z_bins)
        {
            const auto& xs = kv.second;
            if ((int)xs.size() < min_pts_) continue;

            // 80% 分位数（抗窗框）
            std::vector<float> tmp = xs;
            size_t k = static_cast<size_t>(tmp.size() * 0.8);
            std::nth_element(tmp.begin(), tmp.begin() + k, tmp.end());
            float x80 = tmp[k];

            bool is_hole = (x80 > dist_to_wall_ + threshold_);

            float z = min_height_ + kv.first * bin_size_;

            if (!detecting && is_hole)
            {
                bottom_z = z;
                detecting = true;
            }
            else if (detecting && !is_hole)
            {
                top_z = z;
                break;
            }
        }

        // ===== 3. 合法性检查 =====
        if (bottom_z < 0 || top_z < 0) return;
        if ((top_z - bottom_z) < min_window_height_) return;

        float center_z = 0.5f * (bottom_z + top_z);

        // ===== 4. 多帧稳定确认 =====
        center_hist_.push_back(center_z);
        if ((int)center_hist_.size() > confirm_frames_)
            center_hist_.pop_front();

        if ((int)center_hist_.size() < confirm_frames_) return;

        auto minmax = std::minmax_element(center_hist_.begin(),
                                          center_hist_.end());
        if ((*minmax.second - *minmax.first) > stable_eps_) return;

        float stable_center =
            std::accumulate(center_hist_.begin(), center_hist_.end(), 0.0f)
            / center_hist_.size();

        // ===== 5. 发布结果 =====
        std_msgs::Float32MultiArray window_distance_date;
        window_distance_date.data = {bottom_z, top_z, stable_center};
        height_pub_.publish(window_distance_date);

        ROS_INFO_THROTTLE(1.0,
            "Window detected: [%.2f, %.2f], center = %.2f m",
            bottom_z, top_z, stable_center);
    }
 
private:
    ros::NodeHandle nh_;
    ros::Subscriber cloud_sub_;
    ros::Publisher height_pub_;

    double dist_to_wall_;
    double threshold_;
    double bin_size_;
    double min_height_;
    double max_height_;
    double stable_eps_;
    double y_limit_;
    int min_pts_;
    int confirm_frames_;
    double min_window_height_;

    std::deque<float> center_hist_;
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "window_height_finder");
    WindowHeightFinder finder;
    ros::spin();
    return 0;
}