// Stage 4a: ROS 2 node that plans a path with YOUR A* planner when you click
// "2D Goal Pose" in RViz, and publishes it as nav_msgs/Path on /planned_path.
#include <chrono>
#include <memory>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include "planner/astar.hpp"
#include "planner/grid_map.hpp"

class PlannerNode : public rclcpp::Node {
public:
    PlannerNode() : Node("planner_node") {
        robot_radius_ = declare_parameter("robot_radius", 0.33);

        // The map is published once and kept ("transient local"), like in RViz.
        map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
            "/map", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
            [this](nav_msgs::msg::OccupancyGrid::SharedPtr msg) { on_map(msg); });

        goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
            "/goal_pose", 10,
            [this](geometry_msgs::msg::PoseStamped::SharedPtr msg) { on_goal(msg); });

        path_pub_ = create_publisher<nav_msgs::msg::Path>("/planned_path", 10);

        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        RCLCPP_INFO(get_logger(), "Planner node ready, waiting for /map ...");
    }

private:
    void on_map(nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
        const int w = msg->info.width, h = msg->info.height;
        // OccupancyGrid: row 0 is the bottom, values -1 = unknown, 0..100 = occupied probability.
        std::vector<planner::Cell> cells(w * h);
        for (int i = 0; i < w * h; ++i) {
            int v = msg->data[i];
            cells[i] = v < 0    ? planner::Cell::Unknown
                     : v >= 65  ? planner::Cell::Occupied
                                : planner::Cell::Free;
        }
        map_ = planner::GridMap(w, h, cells);
        info_.resolution = msg->info.resolution;
        info_.origin_x = msg->info.origin.position.x;
        info_.origin_y = msg->info.origin.position.y;
        blocked_ = planner::inflate(map_, robot_radius_, info_.resolution);
        have_map_ = true;
        RCLCPP_INFO(get_logger(), "Map received: %d x %d cells, %.2f m/cell", w, h, info_.resolution);
    }

    int to_cell(double wx, double wy) const {
        int x = static_cast<int>((wx - info_.origin_x) / info_.resolution);
        int y = static_cast<int>((wy - info_.origin_y) / info_.resolution);
        return map_.inside(x, y) ? map_.index(x, y) : -1;
    }

    void on_goal(geometry_msgs::msg::PoseStamped::SharedPtr goal) {
        if (!have_map_) {
            RCLCPP_WARN(get_logger(), "No map yet");
            return;
        }
        // Where is the robot? Ask TF for map -> base_footprint (provided by AMCL + odometry).
        geometry_msgs::msg::TransformStamped robot;
        try {
            robot = tf_buffer_->lookupTransform("map", "base_footprint", tf2::TimePointZero);
        } catch (const tf2::TransformException& e) {
            RCLCPP_WARN(get_logger(), "Robot pose unknown: %s", e.what());
            return;
        }
        int start = to_cell(robot.transform.translation.x, robot.transform.translation.y);
        int target = to_cell(goal->pose.position.x, goal->pose.position.y);
        if (start < 0 || target < 0) {
            RCLCPP_WARN(get_logger(), "Start or goal outside the map");
            return;
        }
        if (blocked_[target]) {
            RCLCPP_WARN(get_logger(), "Goal is inside a wall or safety zone");
            return;
        }
        if (blocked_[start]) RCLCPP_WARN(get_logger(), "Robot is inside a safety zone");

        auto t0 = std::chrono::steady_clock::now();
        planner::PlanResult result = planner::astar(blocked_, map_.width(), map_.height(), start, target);
        double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

        if (result.path.empty()) {
            RCLCPP_WARN(get_logger(), "No path found");
            return;
        }

        nav_msgs::msg::Path path;
        path.header.frame_id = "map";
        path.header.stamp = now();
        for (int i : result.path) {
            geometry_msgs::msg::PoseStamped p;
            p.header = path.header;
            p.pose.position.x = info_.origin_x + (i % map_.width() + 0.5) * info_.resolution;
            p.pose.position.y = info_.origin_y + (i / map_.width() + 0.5) * info_.resolution;
            p.pose.orientation.w = 1.0;
            path.poses.push_back(p);
        }
        path_pub_->publish(path);
        RCLCPP_INFO(get_logger(), "Path: %zu cells, %.2f m, %d cells expanded, %.1f ms",
                    result.path.size(), result.length_cells * info_.resolution, result.expanded, ms);
    }

    double robot_radius_;
    bool have_map_ = false;
    planner::GridMap map_;
    planner::MapInfo info_;
    std::vector<bool> blocked_;

    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PlannerNode>());
    rclcpp::shutdown();
    return 0;
}
