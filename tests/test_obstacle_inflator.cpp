#include "robot_navigation/ObstacleInflator.hpp"

#include <cassert>
#include <iostream>
#include <stdexcept>

using namespace robot_navigation;

int main() {
    GridMap rawMap(15, 15);

    // 在地图中心放置一个障碍物
    rawMap.setObstacle(7, 7);

    // 膨胀半径为 2 格
    GridMap inflatedMap =
        ObstacleInflator::inflate(rawMap, 2);

    // 原障碍物必须保留
    assert(inflatedMap.isObstacle(7, 7));

    // 距离 1 格，必须被膨胀
    assert(inflatedMap.isObstacle(7, 8));

    // 距离 2 格，必须被膨胀
    assert(inflatedMap.isObstacle(7, 9));

    // 对角线距离 sqrt(2^2 + 2^2) > 2
    // 不应因为圆形膨胀而被封锁
    assert(!inflatedMap.isObstacle(9, 9));

    // 地图边界安全距离测试
    assert(inflatedMap.isObstacle(0, 5));
    assert(inflatedMap.isObstacle(1, 5));

    // 远离障碍物和边界的位置应当可通行
    assert(!inflatedMap.isObstacle(4, 4));

    // 原始地图不应被修改
    assert(!rawMap.isObstacle(7, 8));

    // 非法膨胀半径
    bool exceptionThrown = false;

    try {
        ObstacleInflator::inflate(rawMap, -1);
    } catch (const std::invalid_argument&) {
        exceptionThrown = true;
    }

    assert(exceptionThrown);

    std::cout
        << "[PASS] Obstacle inflation tests passed!\n";

    return 0;
}