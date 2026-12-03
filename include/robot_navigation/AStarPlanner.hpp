#ifndef ROBOT_NAVIGATION_ASTAR_PLANNER_HPP
#define ROBOT_NAVIGATION_ASTAR_PLANNER_HPP

#include "robot_navigation/GridMap.hpp"
#include "robot_navigation/SearchResult.hpp"

namespace robot_navigation {

class AStarPlanner {
public:
    SearchResult plan(
        const GridMap& map,
        GridPoint start,
        GridPoint goal
    ) const;

private:
    int heuristic(GridPoint current, GridPoint goal) const;
};

} // namespace robot_navigation

#endif