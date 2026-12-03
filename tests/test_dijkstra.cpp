
#include "robot_navigation/DijkstraPlanner.hpp"

#include <cassert>
#include <iostream>
#include <stdexcept>

using namespace robot_navigation;

void testValidPath() {
    GridMap map(5, 5);

    map.setObstacle(1, 1);
    map.setObstacle(1, 2);
    map.setObstacle(2, 2);

    DijkstraPlanner planner;

    const GridPoint start{0, 0};
    const GridPoint goal{4, 4};

    SearchResult result = planner.plan(map, start, goal);

    assert(!result.path.empty());
    assert(result.path.front().row == start.row);
    assert(result.path.front().col == start.col);
    assert(result.path.back().row == goal.row);
    assert(result.path.back().col == goal.col);

    // 验证每一步都相邻，且没有经过障碍物
    for (std::size_t i = 0; i < result.path.size(); ++i) {
        const auto& point = result.path[i];

        assert(map.isValid(point.row, point.col));
        assert(!map.isObstacle(point.row, point.col));

        if (i > 0) {
            const auto& previous = result.path[i - 1];

            const int distance =
                std::abs(point.row - previous.row) +
                std::abs(point.col - previous.col);

            assert(distance == 1);
        }
    }

    assert(!result.expandedNodes.empty());
    assert(result.planningTimeMs >= 0.0);

    std::cout << "[PASS] Dijkstra valid path\n";
}

void testSameStartAndGoal() {
    GridMap map(5, 5);

    DijkstraPlanner planner;

    SearchResult result = planner.plan(
        map,
        {2, 2},
        {2, 2}
    );

    assert(result.path.size() == 1);
    assert(result.path[0].row == 2);
    assert(result.path[0].col == 2);

    std::cout << "[PASS] Same start and goal\n";
}

void testUnreachableGoal() {
    GridMap map(3, 3);

    // 用一整列障碍物隔开起点和终点
    map.setObstacle(0, 1);
    map.setObstacle(1, 1);
    map.setObstacle(2, 1);

    DijkstraPlanner planner;

    SearchResult result = planner.plan(
        map,
        {1, 0},
        {1, 2}
    );

    assert(result.path.empty());

    std::cout << "[PASS] Unreachable goal\n";
}

void testInvalidCoordinate() {
    GridMap map(5, 5);

    DijkstraPlanner planner;

    bool exceptionThrown = false;

    try {
        planner.plan(map, {-1, 0}, {4, 4});
    } catch (const std::out_of_range&) {
        exceptionThrown = true;
    }

    assert(exceptionThrown);

    std::cout << "[PASS] Invalid coordinate\n";
}

int main() {
    testValidPath();
    testSameStartAndGoal();
    testUnreachableGoal();
    testInvalidCoordinate();

    std::cout << "\nAll Dijkstra tests passed!\n";

    return 0;
}
