#include "robot_navigation/WarehouseMapFactory.hpp"
#include "robot_navigation/ObstacleInflator.hpp"

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <functional>
#include <chrono>
#include <cstdint>
#include <stdexcept>
#include <string>

using namespace std::chrono_literals;

class WarehouseMapNode : public rclcpp::Node {
public:
    WarehouseMapNode()
        : Node("warehouse_map_node") {

        resolution_ = declare_parameter<double>(
            "resolution", 0.1
        );

        inflation_radius_ = declare_parameter<int>(
            "inflation_radius_cells", 6
        );

        map_topic_ = declare_parameter<std::string>(
            "map_topic", "/map"
        );

        if (resolution_ <= 0.0) {
            throw std::invalid_argument(
                "Map resolution must be positive."
            );
        }

        // 生成原始仓库地图
        const auto raw_map =
            robot_navigation::WarehouseMapFactory::createWarehouseMap();

        // 障碍物膨胀
        if (inflation_radius_ == 0) {

            // 发布未膨胀的原始地图
            planning_map_ = raw_map;

        } else {

            planning_map_ =
                robot_navigation::ObstacleInflator::inflate(
                    raw_map,
                    inflation_radius_
                );
        }

        // 使用 transient_local，保证后启动的订阅者
        // 也能收到最近一次地图
        auto qos = rclcpp::QoS(rclcpp::KeepLast(1))
                       .reliable()
                       .transient_local();

        map_publisher_ =
            create_publisher<nav_msgs::msg::OccupancyGrid>(
                map_topic_, qos
            );

        createMapMessage();

        // 定期重新发布，便于调试和观察
        publish_timer_ = create_wall_timer(
            1s,
            std::bind(&WarehouseMapNode::publishMap, this)
        );

        publishMap();

        RCLCPP_INFO(
            get_logger(),
            "Warehouse map initialized: %d x %d, resolution %.2f m, inflation %d cells",
            planning_map_.getRows(),
            planning_map_.getCols(),
            resolution_,
            inflation_radius_
        );
    }

private:
    void createMapMessage() {
        const int rows = planning_map_.getRows();
        const int cols = planning_map_.getCols();

        map_message_.header.frame_id = "map";

        map_message_.info.resolution =
            static_cast<float>(resolution_);

        map_message_.info.width =
            static_cast<uint32_t>(cols);

        map_message_.info.height =
            static_cast<uint32_t>(rows);

        // 地图原点
        map_message_.info.origin.position.x = 0.0;
        map_message_.info.origin.position.y = 0.0;
        map_message_.info.origin.position.z = 0.0;

        map_message_.info.origin.orientation.w = 1.0;

        map_message_.data.resize(
            static_cast<size_t>(rows) *
            static_cast<size_t>(cols)
        );

        // ROS OccupancyGrid 使用 row-major 存储
        for (int row = 0; row < rows; ++row) {
            for (int col = 0; col < cols; ++col) {

                const size_t index =
                    static_cast<size_t>(row) *
                    static_cast<size_t>(cols) +
                    static_cast<size_t>(col);

                map_message_.data[index] =
                    planning_map_.isObstacle(row, col)
                    ? static_cast<int8_t>(100)
                    : static_cast<int8_t>(0);
            }
        }
    }

    void publishMap() {
        map_message_.header.stamp = now();

        map_publisher_->publish(map_message_);
    }

    double resolution_;
    int inflation_radius_;
    std::string map_topic_;

    robot_navigation::GridMap planning_map_ =
        robot_navigation::WarehouseMapFactory::createWarehouseMap();

    nav_msgs::msg::OccupancyGrid map_message_;

    rclcpp::Publisher<
        nav_msgs::msg::OccupancyGrid
    >::SharedPtr map_publisher_;

    rclcpp::TimerBase::SharedPtr publish_timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);

    try {
        rclcpp::spin(
            std::make_shared<WarehouseMapNode>()
        );
    } catch (const std::exception& e) {
        RCLCPP_ERROR(
            rclcpp::get_logger("warehouse_map_node"),
            "Node failed: %s",
            e.what()
        );
    }

    rclcpp::shutdown();
    return 0;
}