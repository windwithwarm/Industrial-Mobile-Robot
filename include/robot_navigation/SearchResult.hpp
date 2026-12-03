#ifndef ROBOT_NAVIGATION_SEARCH_RESULT_HPP
#define ROBOT_NAVIGATION_SEARCH_RESULT_HPP

#include "robot_navigation/GridPoint.hpp"

#include <vector>

namespace robot_navigation {

struct SearchResult {
    std::vector<GridPoint> path;
    std::vector<GridPoint> expandedNodes;
    double planningTimeMs = 0.0;
};

}

#endif