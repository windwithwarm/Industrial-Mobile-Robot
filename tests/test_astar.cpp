
#include "robot_navigation/AStarPlanner.hpp"
#include "robot_navigation/DijkstraPlanner.hpp"

#include <cassert>
#include <cstdlib>
#include <iostream>
#include <stdexcept>

using namespace robot_navigation;

void checkPath(
    const GridMap& map,
    const SearchResult& result,
    GridPoint start,
    GridPoint goal
) {
    assert(!result.path.empty());

    assert(result.path.front().row == start.row);
    assert(result.path.front().col == start.col);

    assert(result.path.back().row == goal.row);
    assert(result.path.back().col == goal.col);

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
}

void testAStarPath() {
    GridMap map(5, 5);

    map.setObstacle(1, 1);
    map.setObstacle(1, 2);
    map.setObstacle(2, 2);

    AStarPlanner planner;

    const GridPoint start{0, 0};
    const GridPoint goal{4, 4};

    SearchResult result = planner.plan(map, start, goal);

    checkPath(map, result, start, goal);

    assert(!result.expandedNodes.empty());
    assert(result.planningTimeMs >= 0.0);

    std::cout << "[PASS] A* valid path\n";
}

void testCompareWithDijkstra() {
    GridMap map(10, 10);

    // 设置一些障碍物
    for (int row = 1; row < 8; ++row) {
        if (row != 4) {
            map.setObstacle(row, 3);
        }
    }

    for (int col = 4; col < 9; ++col) {
        if (col != 6) {
            map.setObstacle(6, col);
        }
    }

    const GridPoint start{0, 0};
    const GridPoint goal{9, 9};

    AStarPlanner astar;
    DijkstraPlanner dijkstra;

    SearchResult astarResult = astar.plan(
        map,
        start,
        goal
    );

    SearchResult dijkstraResult = dijkstra.plan(
        map,
        start,
        goal
    );

    checkPath(map, astarResult, start, goal);
    checkPath(map, dijkstraResult, start, goal);

    // 两种算法必须得到相同的最短路径长度
    assert(
        astarResult.path.size() ==
        dijkstraResult.path.size()
    );

    std::cout << "[PASS] A* and Dijkstra path comparison\n";

    std::cout << "A* path length: "
              << astarResult.path.size() - 1
              << '\n';

    std::cout << "Dijkstra path length: "
              << dijkstraResult.path.size() - 1
              << '\n';

    std::cout << "A* expanded nodes: "
              << astarResult.expandedNodes.size()
              << '\n';

    std::cout << "Dijkstra expanded nodes: "
              << dijkstraResult.expandedNodes.size()
              << '\n';
}

void testUnreachableGoal() {
    GridMap map(3, 3);

    map.setObstacle(0, 1);
    map.setObstacle(1, 1);
    map.setObstacle(2, 1);

    AStarPlanner planner;

    SearchResult result = planner.plan(
        map,
        {1, 0},
        {1, 2}
    );

    assert(result.path.empty());

    std::cout << "[PASS] A* unreachable goal\n";
}

void testInvalidCoordinate() {
    GridMap map(5, 5);

    AStarPlanner planner;

    bool exceptionThrown = false;

    try {
        planner.plan(map, {-1, 0}, {4, 4});
    } catch (const std::out_of_range&) {
        exceptionThrown = true;
    }

    assert(exceptionThrown);

    std::cout << "[PASS] A* invalid coordinate\n";
}

void testSameStartAndGoal() {
    GridMap map(5, 5);

    AStarPlanner planner;

    SearchResult result = planner.plan(
        map,
        {2, 2},
        {2, 2}
    );

    assert(result.path.size() == 1);

    std::cout << "[PASS] A* same start and goal\n";
}

int main() {
    testAStarPath();
    testCompareWithDijkstra();
    testUnreachableGoal();
    testInvalidCoordinate();
    testSameStartAndGoal();

    std::cout << "\nAll A* tests passed!\n";

    return 0;
}
