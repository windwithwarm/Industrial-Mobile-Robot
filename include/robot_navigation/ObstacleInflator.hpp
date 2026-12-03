#ifndef ROBOT_NAVIGATION_OBSTACLE_INFLATOR_HPP
#define ROBOT_NAVIGATION_OBSTACLE_INFLATOR_HPP

#include "robot_navigation/GridMap.hpp"

namespace robot_navigation {

class ObstacleInflator {
public:
    static GridMap inflate(
        const GridMap& rawMap,
        int radiusCells
    );
};

} // namespace robot_navigation

#endif