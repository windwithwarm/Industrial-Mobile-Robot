
#include "robot_navigation/HybridAStarPlanner.hpp"

#include <cassert>
#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace robot_navigation;

constexpr double EPS = 1e-9;

bool near(double a, double b) {
    return std::abs(a - b) < EPS;
}


int main() {

    const VehicleModel model;

    const VehicleState start{
        0.0, 0.0, 0.0
    };

    std::cout
        << "===== Vehicle Model Tests =====\n";


    // Test 1: 直线前进
    auto straight = model.propagate(
        start, 1.0, 0.0
    );

    assert(near(straight.x, 1.0));
    assert(near(straight.y, 0.0));
    assert(near(straight.yaw, 0.0));

    std::cout
        << "[PASS] Straight motion\n";


    // Test 2: 最大转向角左转
    auto left = model.propagate(
        start, 1.0, model.max_steer
    );

    assert(left.x > 0);
    assert(left.y > 0);
    assert(left.yaw > 0);

    std::cout
        << "[PASS] Left turn\n"
        << "x = " << left.x
        << ", y = " << left.y
        << ", yaw = " << left.yaw
        << "\n";


    // Test 3: 左右转对称性
    auto right = model.propagate(
        start, 1.0, -model.max_steer
    );

    assert(near(left.x, right.x));
    assert(near(left.y, -right.y));
    assert(near(left.yaw, -right.yaw));

    std::cout
        << "[PASS] Turning symmetry\n";


    // Test 4: 直线倒车
    auto reverse = model.propagate(
        start, -1.0, 0.0
    );

    assert(near(reverse.x, -1.0));
    assert(near(reverse.y, 0.0));
    assert(near(reverse.yaw, 0.0));

    std::cout
        << "[PASS] Reverse motion\n";


    // Test 5: 沿原圆弧倒车返回
    auto restored = model.propagate(
        left, -1.0, model.max_steer
    );

    assert(near(restored.x, start.x));
    assert(near(restored.y, start.y));
    assert(near(restored.yaw, start.yaw));

    std::cout
        << "[PASS] Motion reversibility\n";


    std::cout
        << "\n===== Hybrid Costmap Tests =====\n";


    HybridCostMap map(200, 120, 0.1);

    int col = 0;
    int row = 0;


    // Test 6: 世界坐标转换
    assert(map.worldToCell(
        0.85, 6.05, col, row
    ));

    assert(col == 8);
    assert(row == 60);

    std::cout
        << "[PASS] World to cell: "
        << "col=" << col
        << ", row=" << row << "\n";


    // Test 7: 地图初始化和读写
    assert(map.at(col, row) == 0);

    map.set(col, row, 100);
    assert(map.at(col, row) == 100);

    map.set(col, row, 254);
    assert(map.at(col, row) == 254);

    std::cout
        << "[PASS] Costmap read/write\n";


    // Test 8: 地图边界
    assert(!map.worldToCell(
        -0.01, 6.05, col, row
    ));

    assert(!map.worldToCell(
        20.01, 6.05, col, row
    ));

    assert(map.at(-1, 0) == 255);

    std::cout
        << "[PASS] Boundary handling\n";


    // Test 9: 非法写入
    bool caught = false;

    try {
        map.set(-1, 0, 254);
    } catch (const std::out_of_range&) {
        caught = true;
    }

    assert(caught);

    std::cout
        << "[PASS] Invalid write handling\n";


    std::cout
        << "\nALL TESTS PASSED\n";

    return 0;
}
