
#ifndef ROBOT_NAVIGATION_NAV2__ASTAR_GLOBAL_PLANNER_HPP_
#define ROBOT_NAVIGATION_NAV2__ASTAR_GLOBAL_PLANNER_HPP_

#include <memory>
#include <string>

#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "nav2_ros_common/tf2_factories.hpp"

namespace robot_navigation_nav2
{

class AStarGlobalPlanner : public nav2_core::GlobalPlanner
{
public:
  void configure(
    const nav2::LifecycleNode::WeakPtr & parent,
    std::string name,
    nav2::TransformBuffer::SharedPtr tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    const std::vector<geometry_msgs::msg::PoseStamped> & viapoints,
    std::function<bool()> cancel_checker) override;

private:
  nav2::LifecycleNode::WeakPtr node_;
  nav2::TransformBuffer::SharedPtr tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;

  std::string plugin_name_;
  int blocked_cost_threshold_{1};
  bool configured_{false};
};

}  // namespace robot_navigation_nav2

#endif
