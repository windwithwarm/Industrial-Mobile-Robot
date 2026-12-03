
#include "robot_navigation/GridMap.hpp"

#include <cassert>
#include <iostream>
#include <stdexcept>

using robot_navigation::GridMap;

// 测试地图初始化
void testInitialization()
{
    GridMap map(8, 8);

    assert(map.getRows() == 8);
    assert(map.getCols() == 8);

    // 初始地图应该全部可通行
    assert(!map.isObstacle(0, 0));
    assert(!map.isObstacle(7, 7));

    std::cout << "[PASS] Initialization\n";
}

// 测试障碍物设置
void testSetObstacle()
{
    GridMap map(8, 8);

    map.setObstacle(2, 3);

    assert(map.isObstacle(2, 3));

    std::cout << "[PASS] Set obstacle\n";
}

// 测试障碍物移除
void testRemoveObstacle()
{
    GridMap map(8, 8);

    map.setObstacle(2, 3);
    map.removeObstacle(2, 3);

    assert(!map.isObstacle(2, 3));

    std::cout << "[PASS] Remove obstacle\n";
}

// 测试坐标合法性
void testCoordinateValidation()
{
    GridMap map(8, 8);

    assert(map.isValid(0, 0));
    assert(map.isValid(7, 7));

    assert(!map.isValid(-1, 0));
    assert(!map.isValid(8, 0));
    assert(!map.isValid(0, 8));

    std::cout << "[PASS] Coordinate validation\n";
}

// 测试越界异常
void testOutOfRange()
{
    GridMap map(8, 8);

    bool exceptionCaught = false;

    try {
        map.setObstacle(8, 3);
    }
    catch (const std::out_of_range&) {
        exceptionCaught = true;
    }

    assert(exceptionCaught);

    std::cout << "[PASS] Out of range exception\n";
}

// 测试非法地图尺寸
void testInvalidDimensions()
{
    bool exceptionCaught = false;

    try {
        GridMap map(0, 8);
    }
    catch (const std::invalid_argument&) {
        exceptionCaught = true;
    }

    assert(exceptionCaught);

    std::cout << "[PASS] Invalid dimensions\n";
}

int main()
{
    testInitialization();
    testSetObstacle();
    testRemoveObstacle();
    testCoordinateValidation();
    testOutOfRange();
    testInvalidDimensions();

    std::cout << "\nAll GridMap tests passed!\n";

    return 0;
}
