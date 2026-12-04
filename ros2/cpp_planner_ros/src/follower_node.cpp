// Stage 4b: follow /planned_path with pure pursuit, and stop if the LiDAR
// sees something too close in front of the robot.
#include <algorithm>
#include <cmath>
#include <memory>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

using namespace std::chrono_literals;

class FollowerNode : public rclcpp::Node {
public:
    FollowerNode() : Node("follower_node") {
        lookahead_ = declare_parameter("lookahead", 0.4);       // m
        max_speed_ = declare_parameter("max_speed", 0.25);      // m/s
        max_turn_ = declare_parameter("max_turn", 1.0);         // rad/s
        stop_distance_ = declare_parameter("stop_distance", 0.5);  // m, measured from the LiDAR
        goal_tolerance_ = declare_parameter("goal_tolerance", 0.1);  // m

        path_sub_ = create_subscription<nav_msgs::msg::Path>(
            "/planned_path", 10, [this](nav_msgs::msg::Path::SharedPtr msg) {
                path_ = *msg;
                next_ = 0;
                RCLCPP_INFO(get_logger(), "New path with %zu points", path_.poses.size());
            });
        scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", rclcpp::SensorDataQoS(),
            [this](sensor_msgs::msg::LaserScan::SharedPtr msg) { on_scan(msg); });
        cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
        timer_ = create_wall_timer(50ms, [this] { control_step(); });   // 20 Hz
        RCLCPP_INFO(get_logger(), "Follower ready");
    }

private:
    // Closest obstacle in the front 60 degrees (your LiDAR code from Week 1, in C++).
    void on_scan(sensor_msgs::msg::LaserScan::SharedPtr scan) {
        double closest = INFINITY;
        for (size_t i = 0; i < scan->ranges.size(); ++i) {
            double r = scan->ranges[i];
            double angle = scan->angle_min + i * scan->angle_increment;
            if (std::isfinite(r) && r >= scan->range_min && std::abs(angle) <= 0.5236)
                closest = std::min(closest, r);
        }
        front_distance_ = closest;
    }

    void stop() { cmd_pub_->publish(geometry_msgs::msg::Twist()); }

    void control_step() {
        if (path_.poses.empty()) return;

        geometry_msgs::msg::TransformStamped tf;
        try {
            tf = tf_buffer_->lookupTransform("map", "base_footprint", tf2::TimePointZero);
        } catch (const tf2::TransformException&) {
            return;
        }
        const double rx = tf.transform.translation.x, ry = tf.transform.translation.y;
        const auto& q = tf.transform.rotation;
        const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));

        // 1. Goal reached?
        const auto& last = path_.poses.back().pose.position;
        if (std::hypot(last.x - rx, last.y - ry) < goal_tolerance_) {
            stop();
            path_.poses.clear();
            RCLCPP_INFO(get_logger(), "Goal reached");
            return;
        }

        // 2. Safety stop: something too close in front
        if (front_distance_ < stop_distance_) {
            stop();
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                                 "Obstacle %.2f m ahead - stopping", front_distance_);
            return;
        }

        // 3. Pure pursuit: walk along the path to the first point at least 'lookahead' away
        while (next_ + 1 < path_.poses.size()) {
            const auto& p = path_.poses[next_].pose.position;
            if (std::hypot(p.x - rx, p.y - ry) >= lookahead_) break;
            ++next_;
        }
        const auto& target = path_.poses[next_].pose.position;

        // Target point in the robot's own frame (x forward, y left)
        const double dx = target.x - rx, dy = target.y - ry;
        const double tx = std::cos(yaw) * dx + std::sin(yaw) * dy;
        const double ty = -std::sin(yaw) * dx + std::cos(yaw) * dy;
        const double angle = std::atan2(ty, tx);

        geometry_msgs::msg::Twist cmd;
        if (std::abs(angle) > 0.8) {
            // Target is far to the side or behind: turn on the spot first
            cmd.angular.z = angle > 0 ? 0.6 : -0.6;
        } else {
            // Pure pursuit: drive along a circle through the target point
            const double dist2 = tx * tx + ty * ty;
            const double curvature = 2.0 * ty / dist2;
            cmd.linear.x = max_speed_;
            cmd.angular.z = std::clamp(max_speed_ * curvature, -max_turn_, max_turn_);
        }
        cmd_pub_->publish(cmd);
    }

    double lookahead_, max_speed_, max_turn_, stop_distance_, goal_tolerance_;
    double front_distance_ = INFINITY;
    nav_msgs::msg::Path path_;
    size_t next_ = 0;

    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<FollowerNode>());
    rclcpp::shutdown();
    return 0;
}
