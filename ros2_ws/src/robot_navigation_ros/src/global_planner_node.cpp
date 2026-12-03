#include "robot_navigation/GridMap.hpp"
#include "robot_navigation/GridPoint.hpp"
#include "robot_navigation/AStarPlanner.hpp"
#include "robot_navigation/DijkstraPlanner.hpp"
#include "robot_navigation/SearchResult.hpp"

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <cstdint>
#include <functional>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <vector>

class GlobalPlannerNode : public rclcpp::Node {
public:
    GlobalPlannerNode()
        : Node("global_planner_node") {

        start_row_ = declare_parameter<int>(
            "start_row", 60
        );

        start_col_ = declare_parameter<int>(
            "start_col", 8
        );

        algorithm_ = declare_parameter<std::string>(
            "algorithm", "astar"
        );

        map_topic_ = declare_parameter<std::string>(
            "map_topic", "/map"
        );

        goal_topic_ = declare_parameter<std::string>(
            "goal_topic", "/goal"
        );

        plan_topic_ = declare_parameter<std::string>(
            "plan_topic", "/plan"
        );

        auto map_qos = rclcpp::QoS(
            rclcpp::KeepLast(1)
        ).reliable().transient_local();

        map_subscription_ =
            create_subscription<nav_msgs::msg::OccupancyGrid>(
                map_topic_,
                map_qos,
                std::bind(
                    &GlobalPlannerNode::mapCallback,
                    this,
                    std::placeholders::_1
                )
            );

        goal_subscription_ =
            create_subscription<geometry_msgs::msg::PoseStamped>(
                goal_topic_,
                10,
                std::bind(
                    &GlobalPlannerNode::goalCallback,
                    this,
                    std::placeholders::_1
                )
            );

        path_publisher_ =
            create_publisher<nav_msgs::msg::Path>(
                plan_topic_, 10
            );

        RCLCPP_INFO(
            get_logger(),
            "Global planner started. Algorithm: %s",
            algorithm_.c_str()
        );
    }

private:
    void mapCallback(
        const nav_msgs::msg::OccupancyGrid::SharedPtr msg
    ) {
        const int rows =
            static_cast<int>(msg->info.height);

        const int cols =
            static_cast<int>(msg->info.width);

        if (rows <= 0 || cols <= 0 ||
            msg->info.resolution <= 0.0f ||
            msg->data.size() !=
                static_cast<size_t>(rows) *
                static_cast<size_t>(cols)) {

            RCLCPP_ERROR(
                get_logger(),
                "Received invalid occupancy grid."
            );
            return;
        }

        resolution_ = msg->info.resolution;
        origin_x_ = msg->info.origin.position.x;
        origin_y_ = msg->info.origin.position.y;

        map_frame_ = msg->header.frame_id.empty()
            ? "map"
            : msg->header.frame_id;

        // 第一版使用轴对齐地图，不处理地图原点旋转
        const auto& orientation =
            msg->info.origin.orientation;

        if (std::abs(orientation.x) > 1e-6 ||
            std::abs(orientation.y) > 1e-6 ||
            std::abs(orientation.z) > 1e-6 ||
            std::abs(orientation.w - 1.0) > 1e-6) {

            RCLCPP_ERROR(
                get_logger(),
                "Rotated map origin is not supported in this version."
            );
            return;
        }

        grid_map_ =
            std::make_unique<robot_navigation::GridMap>(
                rows, cols
            );

        for (int row = 0; row < rows; ++row) {
            for (int col = 0; col < cols; ++col) {

                const size_t index =
                    static_cast<size_t>(row) *
                    static_cast<size_t>(cols) +
                    static_cast<size_t>(col);

                const int8_t value = msg->data[index];

                // 未知区域也按障碍物处理，保持规划安全
                if (value < 0 || value >= 50) {
                    grid_map_->setObstacle(row, col);
                }
            }
        }

        RCLCPP_INFO(
            get_logger(),
            "Map received: %d x %d, resolution %.2f m",
            rows, cols, resolution_
        );

        if (pending_goal_.has_value()) {
            planToGoal(pending_goal_.value());
        }
    }

    void goalCallback(
        const geometry_msgs::msg::PoseStamped::SharedPtr msg
    ) {
        pending_goal_ = *msg;

        if (!grid_map_) {
            RCLCPP_WARN(
                get_logger(),
                "Map not received yet. Goal cached."
            );
            return;
        }

        planToGoal(*msg);
    }

    void planToGoal(
        const geometry_msgs::msg::PoseStamped& goal
    ) {
        if (!grid_map_) {
            return;
        }

        if (!goal.header.frame_id.empty() &&
            goal.header.frame_id != map_frame_) {

            RCLCPP_ERROR(
                get_logger(),
                "Goal frame '%s' does not match map frame '%s'.",
                goal.header.frame_id.c_str(),
                map_frame_.c_str()
            );
            return;
        }

        // 世界坐标转换为栅格坐标
        const int goal_col = static_cast<int>(
            std::floor(
                (goal.pose.position.x - origin_x_) /
                resolution_
            )
        );

        const int goal_row = static_cast<int>(
            std::floor(
                (goal.pose.position.y - origin_y_) /
                resolution_
            )
        );

        const robot_navigation::GridPoint start{
            start_row_, start_col_
        };

        const robot_navigation::GridPoint target{
            goal_row, goal_col
        };

        if (!grid_map_->isValid(start.row, start.col) ||
            !grid_map_->isValid(target.row, target.col)) {

            RCLCPP_ERROR(
                get_logger(),
                "Start or goal is outside the map."
            );
            return;
        }

        if (grid_map_->isObstacle(start.row, start.col) ||
            grid_map_->isObstacle(target.row, target.col)) {

            RCLCPP_ERROR(
                get_logger(),
                "Start or goal is occupied."
            );
            return;
        }

        robot_navigation::SearchResult result;

        if (algorithm_ == "astar") {
            robot_navigation::AStarPlanner planner;
            result = planner.plan(*grid_map_, start, target);
        } else if (algorithm_ == "dijkstra") {
            robot_navigation::DijkstraPlanner planner;
            result = planner.plan(*grid_map_, start, target);
        } else {
            RCLCPP_ERROR(
                get_logger(),
                "Unsupported algorithm: %s",
                algorithm_.c_str()
            );
            return;
        }

        if (result.path.empty()) {
            RCLCPP_WARN(
                get_logger(),
                "No path found."
            );
            return;
        }

        publishPath(result);

        RCLCPP_INFO(
            get_logger(),
            "Planning success. Algorithm: %s, path length: %zu, expanded nodes: %zu, planning time: %.3f ms",
            algorithm_.c_str(),
            result.path.size(),
            result.expandedNodes.size(),
            result.planningTimeMs
        );
    }

    void publishPath(
        const robot_navigation::SearchResult& result
    ) {
        nav_msgs::msg::Path path_message;

        path_message.header.stamp = now();
        path_message.header.frame_id = map_frame_;

        for (size_t i = 0; i < result.path.size(); ++i) {

            const auto& point = result.path[i];

            geometry_msgs::msg::PoseStamped pose;

            pose.header = path_message.header;

            // 栅格中心点转换为世界坐标
            pose.pose.position.x =
                origin_x_ +
                (point.col + 0.5) * resolution_;

            pose.pose.position.y =
                origin_y_ +
                (point.row + 0.5) * resolution_;

            pose.pose.position.z = 0.0;

            // 根据路径方向设置朝向
            int delta_row = 0;
            int delta_col = 0;

            if (i + 1 < result.path.size()) {
                delta_row =
                    result.path[i + 1].row - point.row;

                delta_col =
                    result.path[i + 1].col - point.col;
            } else if (i > 0) {
                delta_row =
                    point.row - result.path[i - 1].row;

                delta_col =
                    point.col - result.path[i - 1].col;
            }

            const double yaw = std::atan2(
                delta_row * resolution_,
                delta_col * resolution_
            );

            pose.pose.orientation.z =
                std::sin(yaw / 2.0);

            pose.pose.orientation.w =
                std::cos(yaw / 2.0);

            path_message.poses.push_back(pose);
        }

        path_publisher_->publish(path_message);
    }

    int start_row_;
    int start_col_;

    double resolution_ = 0.1;
    double origin_x_ = 0.0;
    double origin_y_ = 0.0;

    std::string algorithm_;
    std::string map_topic_;
    std::string goal_topic_;
    std::string plan_topic_;
    std::string map_frame_ = "map";

    std::unique_ptr<robot_navigation::GridMap> grid_map_;

    std::optional<geometry_msgs::msg::PoseStamped>
        pending_goal_;

    rclcpp::Subscription<
        nav_msgs::msg::OccupancyGrid
    >::SharedPtr map_subscription_;

    rclcpp::Subscription<
        geometry_msgs::msg::PoseStamped
    >::SharedPtr goal_subscription_;

    rclcpp::Publisher<
        nav_msgs::msg::Path
    >::SharedPtr path_publisher_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);

    rclcpp::spin(
        std::make_shared<GlobalPlannerNode>()
    );

    rclcpp::shutdown();
    return 0;
}