
#include "robot_navigation_nav2/astar_global_planner.hpp"

#include <cmath>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
#include <mutex>

#include "pluginlib/class_list_macros.hpp"

#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/cost_values.hpp"

#include "robot_navigation/AStarPlanner.hpp"
#include "robot_navigation/GridMap.hpp"
#include "robot_navigation/GridPoint.hpp"

namespace robot_navigation_nav2
{

void AStarGlobalPlanner::configure(
  const nav2::LifecycleNode::WeakPtr & parent,
  std::string name,
  nav2::TransformBuffer::SharedPtr tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;
  tf_ = tf;
  costmap_ros_ = costmap_ros;
  plugin_name_ = std::move(name);

  auto node = node_.lock();
  if (!node || !costmap_ros_) {
    throw std::runtime_error("AStarGlobalPlanner: invalid configuration.");
  }

  node->declare_parameter<int>(
    plugin_name_ + ".blocked_cost_threshold", 1);

  node->get_parameter(
    plugin_name_ + ".blocked_cost_threshold",
    blocked_cost_threshold_);

  if (blocked_cost_threshold_ < 1 || blocked_cost_threshold_ > 255) {
    throw std::invalid_argument("blocked_cost_threshold must be in [1, 255].");
  }

  configured_ = true;

  RCLCPP_INFO(
    node->get_logger(),
    "AStarGlobalPlanner configured. blocked_cost_threshold=%d",
    blocked_cost_threshold_);
}

void AStarGlobalPlanner::cleanup()
{
  configured_ = false;
  costmap_ros_.reset();
  tf_.reset();
  node_.reset();
}

void AStarGlobalPlanner::activate()
{
  auto node = node_.lock();
  if (node) {
    RCLCPP_INFO(node->get_logger(), "AStarGlobalPlanner activated.");
  }
}

void AStarGlobalPlanner::deactivate()
{
  auto node = node_.lock();
  if (node) {
    RCLCPP_INFO(node->get_logger(), "AStarGlobalPlanner deactivated.");
  }
}

nav_msgs::msg::Path AStarGlobalPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  const std::vector<geometry_msgs::msg::PoseStamped> & viapoints,
  std::function<bool()> cancel_checker)
{
  if (!configured_ || !costmap_ros_) {
    throw std::runtime_error("AStarGlobalPlanner is not configured.");
  }

  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("AStarGlobalPlanner lifecycle node expired.");
  }

  auto * costmap = costmap_ros_->getCostmap();
  if (!costmap) {
    throw std::runtime_error("AStarGlobalPlanner received a null costmap.");
  }

  const std::string global_frame = costmap_ros_->getGlobalFrameID();

  auto check_frame = [&global_frame](const geometry_msgs::msg::PoseStamped & pose) {
      if (!pose.header.frame_id.empty() && pose.header.frame_id != global_frame) {
        throw std::runtime_error(
          "Start, goal and via points must use the costmap global frame.");
      }
    };

  check_frame(start);
  check_frame(goal);
  for (const auto & via : viapoints) {
    check_frame(via);
  }

  nav_msgs::msg::Path path;
  path.header.frame_id = global_frame;
  path.header.stamp = node->now();

  // Costmap may be updated by another thread. Lock it while taking the snapshot
  // and planning against that consistent snapshot.
  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(
    *(costmap->getMutex()));

  const unsigned int width = costmap->getSizeInCellsX();
  const unsigned int height = costmap->getSizeInCellsY();

  if (width == 0 || height == 0) {
    throw std::runtime_error("AStarGlobalPlanner received an empty costmap.");
  }

  robot_navigation::GridMap grid_map(
    static_cast<int>(height),
    static_cast<int>(width));

  // Costmap index: mx = column, my = row.
  for (unsigned int my = 0; my < height; ++my) {
    for (unsigned int mx = 0; mx < width; ++mx) {
      const unsigned char cost = costmap->getCost(mx, my);

      if (cost >= static_cast<unsigned char>(blocked_cost_threshold_)) {
        grid_map.setObstacle(
          static_cast<int>(my),
          static_cast<int>(mx));
      }
    }
  }

  std::vector<geometry_msgs::msg::PoseStamped> checkpoints;
  checkpoints.reserve(viapoints.size() + 2);
  checkpoints.push_back(start);

  for (const auto & via : viapoints) {
    checkpoints.push_back(via);
  }

  checkpoints.push_back(goal);

  robot_navigation::AStarPlanner planner;

  for (std::size_t segment = 0; segment + 1 < checkpoints.size(); ++segment) {
    if (cancel_checker && cancel_checker()) {
      throw std::runtime_error("AStarGlobalPlanner planning was cancelled.");
    }

    unsigned int start_mx = 0;
    unsigned int start_my = 0;
    unsigned int goal_mx = 0;
    unsigned int goal_my = 0;

    const auto & segment_start = checkpoints[segment];
    const auto & segment_goal = checkpoints[segment + 1];

    if (!costmap->worldToMap(
        segment_start.pose.position.x,
        segment_start.pose.position.y,
        start_mx, start_my))
    {
      throw std::runtime_error("AStarGlobalPlanner: start is outside the costmap.");
    }

    if (!costmap->worldToMap(
        segment_goal.pose.position.x,
        segment_goal.pose.position.y,
        goal_mx, goal_my))
    {
      throw std::runtime_error("AStarGlobalPlanner: goal is outside the costmap.");
    }

    const robot_navigation::GridPoint grid_start{
      static_cast<int>(start_my),
      static_cast<int>(start_mx)
    };

    const robot_navigation::GridPoint grid_goal{
      static_cast<int>(goal_my),
      static_cast<int>(goal_mx)
    };

    const auto result = planner.plan(grid_map, grid_start, grid_goal);

    if (result.path.empty()) {
      throw std::runtime_error("AStarGlobalPlanner: no valid path found.");
    }

    // Do not duplicate the shared endpoint between adjacent segments.
    const std::size_t first_index = segment == 0 ? 0 : 1;

    for (std::size_t i = first_index; i < result.path.size(); ++i) {
      const auto & point = result.path[i];

      double world_x = 0.0;
      double world_y = 0.0;

      costmap->mapToWorld(
        static_cast<unsigned int>(point.col),
        static_cast<unsigned int>(point.row),
        world_x,
        world_y);

      geometry_msgs::msg::PoseStamped pose;
      pose.header = path.header;
      pose.pose.position.x = world_x;
      pose.pose.position.y = world_y;
      pose.pose.position.z = 0.0;
      pose.pose.orientation.w = 1.0;

      path.poses.push_back(pose);
    }
  }

  // Orient each path pose along the direction of travel.
  for (std::size_t i = 0; i + 1 < path.poses.size(); ++i) {
    const double dx =
      path.poses[i + 1].pose.position.x -
      path.poses[i].pose.position.x;

    const double dy =
      path.poses[i + 1].pose.position.y -
      path.poses[i].pose.position.y;

    const double yaw = std::atan2(dy, dx);

    path.poses[i].pose.orientation.z = std::sin(yaw / 2.0);
    path.poses[i].pose.orientation.w = std::cos(yaw / 2.0);
  }

  if (!path.poses.empty()) {
    // Keep the requested goal orientation at the final pose.
    path.poses.back().pose.orientation = goal.pose.orientation;
  }

  RCLCPP_INFO(
    node->get_logger(),
    "A* planned %zu poses through %zu checkpoints.",
    path.poses.size(),
    checkpoints.size());

  return path;
}

}  // namespace robot_navigation_nav2

PLUGINLIB_EXPORT_CLASS(
  robot_navigation_nav2::AStarGlobalPlanner,
  nav2_core::GlobalPlanner)
