
#include "robot_navigation/AStarPlanner.hpp"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <functional>
#include <limits>
#include <queue>
#include <stdexcept>
#include <tuple>
#include <vector>

namespace robot_navigation {

int AStarPlanner::heuristic(
    GridPoint current,
    GridPoint goal
) const {
    return std::abs(current.row - goal.row) +
           std::abs(current.col - goal.col);
}

SearchResult AStarPlanner::plan(
    const GridMap& map,
    GridPoint start,
    GridPoint goal
) const {
    SearchResult result;

    const auto startTime = std::chrono::steady_clock::now();

    auto finish = [&]() -> SearchResult {
        const auto endTime = std::chrono::steady_clock::now();

        result.planningTimeMs =
            std::chrono::duration<double, std::milli>(
                endTime - startTime
            ).count();

        return result;
    };

    // 1. 检查起点和终点
    if (!map.isValid(start.row, start.col) ||
        !map.isValid(goal.row, goal.col)) {
        throw std::out_of_range(
            "Start or goal is outside the map."
        );
    }

    // 2. 起点或终点是障碍物
    if (map.isObstacle(start.row, start.col) ||
        map.isObstacle(goal.row, goal.col)) {
        return finish();
    }

    const int rows = map.getRows();
    const int cols = map.getCols();
    const int total = rows * cols;

    auto toIndex = [cols](int row, int col) {
        return row * cols + col;
    };

    auto toPoint = [cols](int index) {
        return GridPoint{
            index / cols,
            index % cols
        };
    };

    // 3. 初始化 gScore 和 parent
    const int INF = std::numeric_limits<int>::max();

    std::vector<int> gScore(total, INF);
    std::vector<int> parent(total, -1);

    // 队列元素：(fScore, gScore, index)
    using QueueNode = std::tuple<int, int, int>;

    std::priority_queue<
        QueueNode,
        std::vector<QueueNode>,
        std::greater<QueueNode>
    > openSet;

    const int startIndex = toIndex(start.row, start.col);
    const int goalIndex = toIndex(goal.row, goal.col);

    gScore[startIndex] = 0;

    openSet.push({
        heuristic(start, goal),
        0,  // -gscore
        startIndex
    });

    // 四邻域
    const int directions[4][2] = {
        {-1, 0},
        {1, 0},
        {0, -1},
        {0, 1}
    };

    // 4. A* 搜索
    while (!openSet.empty()) {
        const auto node = openSet.top();
        openSet.pop();

        const int currentG = -std::get<1>(node);
        const int currentIndex = std::get<2>(node);

        // 跳过过期队列元素
        if (currentG != gScore[currentIndex]) {
            continue;
        }

        // 记录正式扩展的节点
        result.expandedNodes.push_back(
            toPoint(currentIndex)
        );

        // 到达终点
        if (currentIndex == goalIndex) {
            break;
        }

        const int currentRow = currentIndex / cols;
        const int currentCol = currentIndex % cols;

        // 遍历四个邻居
        for (const auto& direction : directions) {
            const int nextRow = currentRow + direction[0];
            const int nextCol = currentCol + direction[1];

            if (!map.isValid(nextRow, nextCol)) {
                continue;
            }

            if (map.isObstacle(nextRow, nextCol)) {
                continue;
            }

            const int nextIndex = toIndex(nextRow, nextCol);

            const int tentativeG = currentG + 1;

            // 发现更优路径
            if (tentativeG < gScore[nextIndex]) {
                gScore[nextIndex] = tentativeG;
                parent[nextIndex] = currentIndex;

                const int h = heuristic(
                    {nextRow, nextCol},
                    goal
                );

                const int f = tentativeG + h;

                openSet.push({
                    f,
                    -tentativeG,
                    nextIndex
                });
            }
        }
    }

    // 5. 判断是否可达
    if (gScore[goalIndex] == INF) {
        return finish();
    }

    // 6. 恢复路径
    int current = goalIndex;

    while (current != -1) {
        result.path.push_back(toPoint(current));

        if (current == startIndex) {
            break;
        }

        current = parent[current];
    }

    std::reverse(
        result.path.begin(),
        result.path.end()
    );

    return finish();
}

} // namespace robot_navigation
