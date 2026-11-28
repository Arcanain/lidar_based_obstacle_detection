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
        // 既存
        this->declare_parameter<double>("threshold", 1.0); // obstacle_detected を true にする最近傍点の距離 [m]
        this->declare_parameter<double>("min_threshold", 0.3);
        this->declare_parameter<double>("forward_angle_min", -0.785398); // もう使わない予定
        forward_angle_max_ = this->declare_parameter<double>("forward_angle_max", 0.785398);
        num_points_ = static_cast<size_t>(this->declare_parameter<int>("num_points", 30));
        this->declare_parameter("frame_id", "laser");
        this->declare_parameter<int>("downsample_rate", 5);
        const auto virtual_wall_topic =
            this->declare_parameter<std::string>("virtual_wall_topic", "/virtual_wall_scan");
        virtual_wall_timeout_ = this->declare_parameter<double>("virtual_wall_timeout", 0.5);
    
        // ★ 追加: 長方形領域のパラメータ（デフォルト: 前方0.3〜1.0m, 横±0.5m）
        this->declare_parameter<double>("forward_min_x", 0.3);
        this->declare_parameter<double>("forward_max_x", 1.0);
        this->declare_parameter<double>("lateral_half_width", 0.5);
    
        // get_parameter
        this->get_parameter("threshold", threshold_);
        this->get_parameter("min_threshold", min_threshold_);
        this->get_parameter("forward_angle_min", forward_angle_min_);
        this->get_parameter("forward_angle_max", forward_angle_max_);
        this->get_parameter("num_points", num_points_);
        this->get_parameter("frame_id", frame_id_);
        this->get_parameter("downsample_rate", downsample_rate_);
    
        // ★ 追加: 長方形パラメータの取得
        this->get_parameter("forward_min_x", forward_min_x_);
        this->get_parameter("forward_max_x", forward_max_x_);
        this->get_parameter("lateral_half_width", lateral_half_width_);

        if (virtual_wall_timeout_ <= 0.0) {
            RCLCPP_WARN(
                this->get_logger(),
                "virtual_wall_timeout must be positive. Falling back to 0.5 seconds.");
            virtual_wall_timeout_ = 0.5;
        }
    
        RCLCPP_INFO(this->get_logger(), "Using frame_id: %s", frame_id_.c_str());
    
        // ★ ここから下は全部コンストラクタの中！
        scan_subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", 10, std::bind(&LidarBasedObstacleDetection::filter_callback, this, _1));
        virtual_wall_subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            virtual_wall_topic, 10,
            std::bind(&LidarBasedObstacleDetection::virtual_wall_callback, this, _1));
        publisher_ = this->create_publisher<sensor_msgs::msg::LaserScan>("/filtered_scan", 10);
        marker_publisher_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/closest_point_marker", 10);
        closest_point_publisher_ = this->create_publisher<geometry_msgs::msg::Point>("/closest_point", 10);
        fov_marker_publisher_ = this->create_publisher<visualization_msgs::msg::Marker>("/fov_marker", 10);
        obstacle_detected_pub = this->create_publisher<std_msgs::msg::Bool>("obstacle_detected", 10);
    }    

    void LidarBasedObstacleDetection::virtual_wall_callback(
        const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(virtual_wall_mutex_);
        latest_virtual_wall_scan_ = msg;
        latest_virtual_wall_received_time_ = this->now();
    }

    void LidarBasedObstacleDetection::merge_virtual_wall(sensor_msgs::msg::LaserScan & scan)
    {
        sensor_msgs::msg::LaserScan::SharedPtr virtual_scan;
        rclcpp::Time received_time;
        {
            std::lock_guard<std::mutex> lock(virtual_wall_mutex_);
            virtual_scan = latest_virtual_wall_scan_;
            received_time = latest_virtual_wall_received_time_;
        }

        if (!virtual_scan) {
            return;
        }

        const double scan_age = (this->now() - received_time).seconds();
        if (scan_age > virtual_wall_timeout_) {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(), *this->get_clock(), 5000,
                "Ignoring stale virtual wall scan (age: %.2f s).", scan_age);
            return;
        }

        if (virtual_scan->header.frame_id != scan.header.frame_id) {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(), *this->get_clock(), 5000,
                "Cannot merge virtual wall frame '%s' into real scan frame '%s'.",
                virtual_scan->header.frame_id.c_str(), scan.header.frame_id.c_str());
            return;
        }

        if (scan.ranges.empty() || scan.angle_increment <= 0.0F ||
            virtual_scan->angle_increment <= 0.0F) {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(), *this->get_clock(), 5000,
                "Cannot merge an invalid real or virtual LaserScan.");
            return;
        }

        for (std::size_t i = 0; i < virtual_scan->ranges.size(); ++i) {
            const float virtual_range = virtual_scan->ranges[i];
            if (!std::isfinite(virtual_range) ||
                virtual_range < virtual_scan->range_min ||
                virtual_range > virtual_scan->range_max ||
                virtual_range < scan.range_min || virtual_range > scan.range_max) {
                continue;
            }

            const double angle =
                virtual_scan->angle_min + static_cast<double>(i) * virtual_scan->angle_increment;
            if (angle < scan.angle_min || angle > scan.angle_max) {
                continue;
            }

            const auto target_index = static_cast<std::size_t>(std::llround(
                (angle - scan.angle_min) / scan.angle_increment));
            if (target_index >= scan.ranges.size()) {
                continue;
            }

            float & current_range = scan.ranges[target_index];
            if (!std::isfinite(current_range) || virtual_range < current_range) {
                current_range = virtual_range;
            }
        }
    }

    void LidarBasedObstacleDetection::filter_callback(
        const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        // --- 追加パラメータ ---
        this->get_parameter("downsample_rate", downsample_rate_);
        const int downsample_rate = std::max(1, downsample_rate_);
        auto filtered_msg = *msg;
    
        // rangesを間引く
        std::vector<float> downsampled_ranges;
        downsampled_ranges.reserve(
            (msg->ranges.size() + static_cast<std::size_t>(downsample_rate) - 1U) /
            static_cast<std::size_t>(downsample_rate));
        std::vector<float> downsampled_intensities;
        if (!msg->intensities.empty()) {
            downsampled_intensities.reserve(downsampled_ranges.capacity());
        }
    
        float new_angle_min = msg->angle_min;
        float new_angle_increment = msg->angle_increment * downsample_rate;
    
        for (size_t i = 0; i < msg->ranges.size(); i += downsample_rate)
        {
            downsampled_ranges.push_back(msg->ranges[i]);
            if (!msg->intensities.empty()) {
                downsampled_intensities.push_back(
                    i < msg->intensities.size() ? msg->intensities[i] : 0.0F);
            }
        }
    
        // downsampled_rangesをfiltered_msgに反映
        filtered_msg.ranges = downsampled_ranges;
        filtered_msg.intensities = downsampled_intensities;
        filtered_msg.angle_min = new_angle_min;
        filtered_msg.angle_increment = new_angle_increment;
        filtered_msg.angle_max = downsampled_ranges.empty()
            ? new_angle_min
            : new_angle_min +
                static_cast<float>(downsampled_ranges.size() - 1U) * new_angle_increment;

        // Map every virtual-wall beam onto the downsampled real scan before filtering.
        // This avoids losing sparse virtual points when downsample_rate is large.
        merge_virtual_wall(filtered_msg);
    
        // ---- 以下、元の処理をそのま0ま利用 ----
        float closest_distance = std::numeric_limits<float>::infinity();
        float closest_x = 0.0;
        float closest_y = 0.0;
        bool obstacle_detected = false;
    
        for (size_t i = 0; i < filtered_msg.ranges.size(); ++i)
        {
            float angle = filtered_msg.angle_min + i * filtered_msg.angle_increment;
            float range = filtered_msg.ranges[i];
        
            if (!std::isfinite(range) || range <= 0.0f) {
                filtered_msg.ranges[i] = std::numeric_limits<float>::infinity();
                continue;
            }
        
            float x = range * std::cos(angle);
            float y = range * std::sin(angle);
            float distance = std::hypot(x, y);
        
            // ★ ここを「長方形判定」に変更
            // 前方 0.3〜1.0 m, 横 ±0.5 m をデフォルトとした長方形
            if (x < forward_min_x_ || x > forward_max_x_ || std::fabs(y) > lateral_half_width_)
            {
                // 長方形外 → 無視
                filtered_msg.ranges[i] = std::numeric_limits<float>::infinity();
            }
            else
            {
                // 長方形内 → 障害物候補
                if (distance < closest_distance)
                {
                    closest_distance = distance;
                    closest_x = x;
                    closest_y = y;
                }
                obstacle_detected = true;
            }
        }

        // filtered_scan は長方形全体を出すが、obstacle_detected は
        // 長方形内の最近傍点が threshold 以内のときだけ true にする
        //obstacle_detected = (closest_distance <= threshold_);

        // 最も近い点の可視化マーカー
        visualization_msgs::msg::MarkerArray marker_array;
        if (closest_distance != std::numeric_limits<float>::infinity())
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

}  // namespace lidar_based_obstacle_detection
