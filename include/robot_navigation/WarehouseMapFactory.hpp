#ifndef ROBOT_NAVIGATION_WAREHOUSE_MAP_FACTORY_HPP
#define ROBOT_NAVIGATION_WAREHOUSE_MAP_FACTORY_HPP

#include "robot_navigation/GridMap.hpp"

namespace robot_navigation {

class WarehouseMapFactory {
public:
    static GridMap createWarehouseMap();
};

} // namespace robot_navigation

#endif