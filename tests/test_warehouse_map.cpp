#include "robot_navigation/WarehouseMapFactory.hpp"
#include "robot_navigation/ObstacleInflator.hpp"

#include <cassert>
#include <iostream>

using namespace robot_navigation;

int main() {
    GridMap rawMap =
        WarehouseMapFactory::createWarehouseMap();

    // 检查地图尺寸
    assert(rawMap.getRows() == 120);
    assert(rawMap.getCols() == 200);

    // 检查外围墙体
    assert(rawMap.isObstacle(0, 50));
    assert(rawMap.isObstacle(119, 50));
    assert(rawMap.isObstacle(50, 0));
    assert(rawMap.isObstacle(50, 199));

    // 检查货架障碍物
    assert(rawMap.isObstacle(26, 20));
    assert(rawMap.isObstacle(26, 100));

    // 检查货架通道
    assert(!rawMap.isObstacle(26, 40));
    assert(rawMap.isObstacle(26, 100));

    // 膨胀障碍物
    GridMap planningMap =
        ObstacleInflator::inflate(rawMap, 6);

    // 起点和终点必须仍然可通行
    assert(!planningMap.isObstacle(60, 8));
    assert(!planningMap.isObstacle(60, 190));

    std::cout << "[PASS] Warehouse map tests passed!\n";

    return 0;
}