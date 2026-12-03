
#include "robot_navigation/HybridAStarPlanner.hpp"

#include "nav2_core/global_planner.hpp"
#include "nav2_core/planner_exceptions.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "nav2_ros_common/tf2_factories.hpp"
#include "pluginlib/class_list_macros.hpp"

#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace robot_navigation_nav2 {

using namespace robot_navigation;

class HybridGlobalPlanner : public nav2_core::GlobalPlanner {

public:

    void configure(
        const nav2::LifecycleNode::WeakPtr& parent,
        std::string name,
        nav2::TransformBuffer::SharedPtr,
        std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros
    ) override {

        node_ = parent;
        name_ = name;
        costmap_ros_ = costmap_ros;

        auto node = node_.lock();

        if (!node || !costmap_ros_) {
            throw nav2_core::PlannerException(
                "Invalid Hybrid planner configuration"
            );
        }

        // 读取 YAML 配置参数
        auto param = [&](const std::string& key, auto value) {
            return node->declare_or_get_parameter(
                name_ + "." + key, value
            );
        };

        // 车辆参数
        model_.wheelbase = param("wheelbase", 0.60);
        model_.max_steer = param("max_steer", 0.5235987755982988);
        model_.front = param("front", 0.75);
        model_.rear = param("rear", 0.18);
        model_.width = param("width", 0.44);

        // 算法参数
        options_.yaw_bins = param("yaw_bins", 72);
        options_.primitive_length = param("primitive_length", 0.35);
        options_.sample_step = param("sample_step", 0.05);

        options_.obstacle_weight = param("obstacle_weight", 2.0);
        options_.reverse_penalty = param("reverse_penalty", 0.35);
        options_.steering_penalty = param("steering_penalty", 0.10);
        options_.switch_penalty = param("switch_penalty", 0.35);

        options_.goal_position_tolerance =
            param("goal_position_tolerance", 0.20);

        options_.goal_yaw_tolerance =
            param("goal_yaw_tolerance", 0.17453292519943295);

        options_.allow_reverse = param("allow_reverse", true);

        const int max_expansions =
            param("max_expansions", 300000);

        max_planning_time_ =
            param("max_planning_time", 15.0);

        if (max_expansions <= 0 ||
            !std::isfinite(max_planning_time_) ||
            max_planning_time_ <= 0.0) {

            throw nav2_core::PlannerException(
                "Invalid planning resource limits"
            );
        }

        options_.max_expansions =
            static_cast<std::size_t>(max_expansions);

        planner_ = std::make_unique<HybridAStarPlanner>(
            model_, options_
        );

        RCLCPP_INFO(
            node->get_logger(),
            "HybridGlobalPlanner configured: %s",
            name_.c_str()
        );
    }


    void cleanup() override {
        planner_.reset();
        costmap_ros_.reset();
        node_.reset();
    }


    void activate() override {
        if (auto node = node_.lock()) {
            RCLCPP_INFO(
                node->get_logger(),
                "HybridGlobalPlanner activated"
            );
        }
    }


    void deactivate() override {
        if (auto node = node_.lock()) {
            RCLCPP_INFO(
                node->get_logger(),
                "HybridGlobalPlanner deactivated"
            );
        }
    }


    nav_msgs::msg::Path createPlan(
        const geometry_msgs::msg::PoseStamped& start,
        const geometry_msgs::msg::PoseStamped& goal,
        const std::vector<geometry_msgs::msg::PoseStamped>& viapoints,
        std::function<bool()> cancel_checker
    ) override {

        auto node = node_.lock();

        if (!node || !planner_ || !costmap_ros_) {
            throw nav2_core::PlannerException(
                "Hybrid planner is not configured"
            );
        }

        const auto begin =
            std::chrono::steady_clock::now();

        const std::string frame =
            costmap_ros_->getGlobalFrameID();

        // 检查坐标系
        auto checkFrame = [&](const auto& pose) {
            if (pose.header.frame_id != frame) {
                throw nav2_core::PlannerTFError(
                    "Pose is not in the global frame"
                );
            }
        };

        checkFrame(start);
        checkFrame(goal);

        for (const auto& via : viapoints) {
            checkFrame(via);
        }

        auto* costmap = costmap_ros_->getCostmap();

        if (!costmap) {
            throw nav2_core::PlannerException(
                "Null costmap"
            );
        }

        // =====================================
        // 1. Costmap 快照
        // =====================================

        auto snapshot = [&]() {

            std::lock_guard<
                nav2_costmap_2d::Costmap2D::mutex_t
            > lock(*costmap->getMutex());

            HybridCostMap map(
                static_cast<int>(costmap->getSizeInCellsX()),
                static_cast<int>(costmap->getSizeInCellsY()),
                costmap->getResolution(),
                costmap->getOriginX(),
                costmap->getOriginY()
            );

            const auto* raw = costmap->getCharMap();

            map.costs.assign(
                raw,
                raw + map.costs.size()
            );

            return map;

        }();

        // 离开上面的 lambda 后，互斥锁自动释放。
        // 后续搜索不再阻塞 Costmap 更新。


        // =====================================
        // 2. ROS Pose 转换为车辆状态
        // =====================================

        auto toState = [](const auto& pose) {

            const auto& q = pose.pose.orientation;

            const double norm = std::hypot(
                std::hypot(q.x, q.y),
                std::hypot(q.z, q.w)
            );

            if (!std::isfinite(norm) || norm < 1e-12) {
                throw nav2_core::PlannerException(
                    "Invalid quaternion"
                );
            }

            const double x = q.x / norm;
            const double y = q.y / norm;
            const double z = q.z / norm;
            const double w = q.w / norm;

            const double yaw = std::atan2(
                2.0 * (w * z + x * y),
                1.0 - 2.0 * (y * y + z * z)
            );

            return VehicleState{
                pose.pose.position.x,
                pose.pose.position.y,
                yaw
            };
        };

        VehicleState current = toState(start);

        std::vector<VehicleState> targets;

        for (const auto& via : viapoints) {
            targets.push_back(toState(via));
        }

        targets.push_back(toState(goal));


        // =====================================
        // 3. 取消与超时机制
        // =====================================

        bool timed_out = false;

        auto shouldStop = [&]() {

            if (cancel_checker && cancel_checker()) {
                return true;
            }

            const double elapsed =
                std::chrono::duration<double>(
                    std::chrono::steady_clock::now()
                    - begin
                ).count();

            timed_out = elapsed >= max_planning_time_;

            return timed_out;
        };


        // =====================================
        // 4. 调用自研 Hybrid A*
        // =====================================

        nav_msgs::msg::Path path;

        path.header.frame_id = frame;
        path.header.stamp = node->now();

        double total_length = 0.0;
        std::size_t total_expanded = 0;

        for (const auto& target : targets) {

            int col, row;

            if (!snapshot.worldToCell(
                current.x, current.y, col, row
            )) {
                throw nav2_core::StartOutsideMapBounds(
                    "Hybrid start outside costmap"
                );
            }

            if (!snapshot.worldToCell(
                target.x, target.y, col, row
            )) {
                throw nav2_core::GoalOutsideMapBounds(
                    "Hybrid goal outside costmap"
                );
            }

            const auto result = planner_->plan(
                snapshot,
                current,
                target,
                shouldStop
            );

            switch (result.status) {

                case HybridStatus::Success:
                    break;

                case HybridStatus::InvalidStart:
                    throw nav2_core::StartOccupied(
                        "Hybrid start footprint collision"
                    );

                case HybridStatus::InvalidGoal:
                    throw nav2_core::GoalOccupied(
                        "Hybrid goal footprint collision"
                    );

                case HybridStatus::Cancelled:

                    if (timed_out) {
                        throw nav2_core::PlannerTimedOut(
                            "Hybrid planning timed out"
                        );
                    }

                    throw nav2_core::PlannerCancelled(
                        "Hybrid planning cancelled"
                    );

                case HybridStatus::ExpansionLimit:
                    throw nav2_core::NoValidPathCouldBeFound(
                        "Hybrid expansion limit reached"
                    );

                case HybridStatus::NoPath:
                    throw nav2_core::NoValidPathCouldBeFound(
                        "Hybrid A* found no valid path"
                    );
            }

            if (result.path.empty()) {
                throw nav2_core::NoValidPathCouldBeFound(
                    "Hybrid returned empty path"
                );
            }


            // =====================================
            // 5. 转换为 ROS Path
            // =====================================

            const std::size_t first =
                path.poses.empty() ? 0 : 1;

            for (std::size_t i = first;
                 i < result.path.size(); ++i) {

                const auto& state =
                    result.path[i].state;

                geometry_msgs::msg::PoseStamped pose;

                pose.header = path.header;

                pose.pose.position.x = state.x;
                pose.pose.position.y = state.y;

                pose.pose.orientation.z =
                    std::sin(state.yaw / 2.0);

                pose.pose.orientation.w =
                    std::cos(state.yaw / 2.0);

                path.poses.push_back(pose);
            }

            // 下一段从实际到达位姿开始，
            // 不强行跳到目标坐标。
            current = result.path.back().state;

            total_length += result.length;
            total_expanded += result.expanded;
        }

        const double elapsed_ms =
            std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - begin
            ).count();

        RCLCPP_INFO(
            node->get_logger(),
            "Hybrid A*: poses=%zu, length=%.3f m, "
            "expanded=%zu, time=%.3f ms",
            path.poses.size(),
            total_length,
            total_expanded,
            elapsed_ms
        );

        return path;
    }

private:

    nav2::LifecycleNode::WeakPtr node_;

    std::shared_ptr<
        nav2_costmap_2d::Costmap2DROS
    > costmap_ros_;

    std::unique_ptr<HybridAStarPlanner> planner_;

    VehicleModel model_;
    HybridOptions options_;

    std::string name_;

    double max_planning_time_ = 15.0;
};

} // namespace robot_navigation_nav2


PLUGINLIB_EXPORT_CLASS(
    robot_navigation_nav2::HybridGlobalPlanner,
    nav2_core::GlobalPlanner
)
