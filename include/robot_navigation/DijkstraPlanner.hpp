#ifndef ROBOT_NAVIGATION_DIJKSTRA_PLANNER_HPP
#define ROBOT_NAVIGATION_DIJKSTRA_PLANNER_HPP

#include "robot_navigation/GridMap.hpp"
#include "robot_navigation/SearchResult.hpp"

namespace robot_navigation {

class DijkstraPlanner {
public:
    SearchResult plan(
        const GridMap& map,
        GridPoint start,
        GridPoint goal
    ) const;
};

} // namespace robot_navigation

#endif