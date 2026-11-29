#include "lidar_based_obstacle_detection/lidar_based_obstacle_detection_component.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

using namespace std::chrono_literals;
using std::placeholders::_1;

namespace lidar_based_obstacle_detection {

    LidarBasedObstacleDetection::LidarBasedObstacleDetection(const rclcpp::NodeOptions & options)
    : Node("lidar_based_obstacle_detection", options)
    {
        this->declare_parameter("frame_id", "laser");
        this->declare_parameter<int>("downsample_rate", 5);
    
        // ★ 追加: 長方形領域のパラメータ（デフォルト: 前方0.3〜1.0m, 横±0.5m）
        this->declare_parameter<double>("forward_min_x", 0.3);
        this->declare_parameter<double>("forward_max_x", 1.0);
        this->declare_parameter<double>("lateral_half_width", 0.5);
    
        this->get_parameter("frame_id", frame_id_);
        this->get_parameter("downsample_rate", downsample_rate_);
    
        // ★ 追加: 長方形パラメータの取得
        this->get_parameter("forward_min_x", forward_min_x_);
        this->get_parameter("forward_max_x", forward_max_x_);
        this->get_parameter("lateral_half_width", lateral_half_width_);
        filtered_forward_min_x_ = this->declare_parameter<double>(
            "filtered_forward_min_x", forward_min_x_);
        filtered_forward_max_x_ = this->declare_parameter<double>(
            "filtered_forward_max_x", forward_max_x_);
        filtered_lateral_half_width_ = this->declare_parameter<double>(
            "filtered_lateral_half_width", lateral_half_width_);
    
        RCLCPP_INFO(this->get_logger(), "Using frame_id: %s", frame_id_.c_str());
    
        // ★ ここから下は全部コンストラクタの中！
        subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>("/scan", 10, std::bind(&LidarBasedObstacleDetection::filter_callback, this, _1));

        publisher_               = this->create_publisher<sensor_msgs::msg::LaserScan>("/filtered_scan", 10);
        marker_publisher_        = this->create_publisher<visualization_msgs::msg::MarkerArray>("/closest_point_marker", 10);
        closest_point_publisher_ = this->create_publisher<geometry_msgs::msg::Point>("/closest_point", 10);
        fov_marker_publisher_    = this->create_publisher<visualization_msgs::msg::Marker>("/fov_marker", 10);
        obstacle_detected_pub    = this->create_publisher<std_msgs::msg::Bool>("/obstacle_detected", 10);
    }    

    void LidarBasedObstacleDetection::filter_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        this->get_parameter("downsample_rate", downsample_rate_);
        const auto downsample_rate = static_cast<size_t>(std::max(1, downsample_rate_));
        const auto sample_count = msg->ranges.size();
        const auto filtered_count = sample_count == 0 ? 0 : 1 + (sample_count - 1) / downsample_rate;
        constexpr auto no_return = std::numeric_limits<float>::infinity();

        sensor_msgs::msg::LaserScan filtered_msg;
        filtered_msg.header = msg->header;
        filtered_msg.angle_min = msg->angle_min;
        filtered_msg.angle_increment = msg->angle_increment * downsample_rate;
        filtered_msg.angle_max = filtered_msg.angle_min;
        if (filtered_count > 0) {
            filtered_msg.angle_max += (filtered_count - 1) * filtered_msg.angle_increment;
        }
        filtered_msg.time_increment = msg->time_increment * downsample_rate;
        filtered_msg.scan_time = msg->scan_time;
        filtered_msg.range_min = msg->range_min;
        filtered_msg.range_max = msg->range_max;
        filtered_msg.ranges.resize(filtered_count, no_return);
        const bool has_intensities = msg->intensities.size() == sample_count;
        if (has_intensities) {
            filtered_msg.intensities.resize(filtered_count);
        }

        float closest_distance = no_return;
        float closest_x = 0.0;
        float closest_y = 0.0;

        for (size_t i = 0; i < sample_count; ++i)
        {
            const bool keep_sample = i % downsample_rate == 0;
            if (keep_sample && has_intensities) {
                filtered_msg.intensities[i / downsample_rate] = msg->intensities[i];
            }
            const float range = msg->ranges[i];
            if (!std::isfinite(range) || range <= 0.0f ||
                range < msg->range_min || range > msg->range_max) {
                continue;
            }

            const float angle = msg->angle_min + i * msg->angle_increment;
            const float x = range * std::cos(angle);
            const float y = range * std::sin(angle);
            const float lateral_distance = std::abs(y);

            // 停止領域は間引き前のすべての有効点で判定する。
            if (x >= forward_min_x_ && x <= forward_max_x_ &&
                lateral_distance <= lateral_half_width_ && range < closest_distance) {
                closest_distance = range;
                closest_x = x;
                closest_y = y;
            }
            if (keep_sample && x >= filtered_forward_min_x_ && x <= filtered_forward_max_x_ &&
                lateral_distance <= filtered_lateral_half_width_) {
                filtered_msg.ranges[i / downsample_rate] = range;
            }
        }

        const bool obstacle_detected = closest_distance != no_return;
        // 最も近い点の可視化マーカー
        visualization_msgs::msg::MarkerArray marker_array;
        if (obstacle_detected)
        {
            visualization_msgs::msg::Marker marker;
            marker.header.frame_id = frame_id_;
            marker.header.stamp = this->get_clock()->now();
            marker.ns = "closest_point";
            marker.id = 0;
            marker.type = visualization_msgs::msg::Marker::SPHERE;
            marker.action = visualization_msgs::msg::Marker::ADD;
            marker.pose.position.x = closest_x;
            marker.pose.position.y = closest_y;
            marker.pose.position.z = 0.0;
            marker.pose.orientation.w = 1.0;
            marker.scale.x = marker.scale.y = marker.scale.z = 0.1;
            marker.color.a = 1.0;
            marker.color.r = 0.0;
            marker.color.g = 0.0;
            marker.color.b = 1.0;
            marker_array.markers.push_back(marker);

            geometry_msgs::msg::Point point;
            point.x = closest_x;
            point.y = closest_y;
            point.z = 0.0;
            closest_point_publisher_->publish(point);
        }
        else
        {
            visualization_msgs::msg::Marker marker;
            marker.header.frame_id = frame_id_;
            marker.header.stamp = this->get_clock()->now();
            marker.ns = "closest_point";
            marker.id = 0;
            marker.action = visualization_msgs::msg::Marker::DELETE;
            marker_array.markers.push_back(marker);
        }

        marker_publisher_->publish(marker_array);

        std_msgs::msg::Bool flag;
        flag.data = obstacle_detected;
        obstacle_detected_pub->publish(flag);

        // 前方扇形のマーカー
        std_msgs::msg::ColorRGBA green;
        green.a = 0.5; green.r = 0.0; green.g = 1.0; green.b = 1.0;

        visualization_msgs::msg::Marker fov_marker;
        createFOVMarker(fov_marker,
                        forward_min_x_, forward_max_x_,
                        lateral_half_width_,
                        frame_id_, green);
        fov_marker.ns = "fov";
        fov_marker.id = 1;
        fov_marker_publisher_->publish(fov_marker);        

        publisher_->publish(filtered_msg);
    }

    void LidarBasedObstacleDetection::createFOVMarker(
        visualization_msgs::msg::Marker &marker,
        float forward_min_x, float forward_max_x,
        float lateral_half_width,
        const std::string &frame_id,
        const std_msgs::msg::ColorRGBA &color)
    {
        marker.header.frame_id = frame_id;
        marker.header.stamp = this->get_clock()->now();
        marker.type = visualization_msgs::msg::Marker::CUBE;
        marker.action = visualization_msgs::msg::Marker::ADD;
    
        // 長方形の中心位置
        marker.pose.position.x = (forward_min_x + forward_max_x) * 0.5f;
        marker.pose.position.y = 0.0f;
        marker.pose.position.z = 0.0f;
        marker.pose.orientation.w = 1.0f;
    
        // 長方形のサイズ
        marker.scale.x = forward_max_x - forward_min_x;      // 前後長さ (例: 1.0 - 0.3 = 0.7m)
        marker.scale.y = 2.0f * lateral_half_width;          // 横幅 (例: 2 * 0.5 = 1.0m)
        marker.scale.z = 0.01f;                              // 薄い板にしておく
    
        marker.color = color;
    
        // TRIANGLE_LIST 用の points は不要なので、念のためクリア
        marker.points.clear();
    }

    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr publisher_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_publisher_;
    rclcpp::Publisher<geometry_msgs::msg::Point>::SharedPtr closest_point_publisher_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr fov_marker_publisher_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr obstacle_detected_pub;

    int downsample_rate_;
    std::string frame_id_;

}  // namespace lidar_based_obstacle_detection
