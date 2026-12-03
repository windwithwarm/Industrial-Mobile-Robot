
#include "robot_navigation/DijkstraPlanner.hpp"

#include <algorithm>
#include <chrono>
#include <functional>
#include <limits>
#include <queue>
#include <stdexcept>
#include <utility>
#include <vector>

namespace robot_navigation {

SearchResult DijkstraPlanner::plan(
    const GridMap& map,
    GridPoint start,
    GridPoint goal
) const {
    SearchResult result;

    const auto startTime = std::chrono::steady_clock::now();

    // 统一结束处理：记录规划耗时并返回结果
    auto finish = [&]() -> SearchResult {
        const auto endTime = std::chrono::steady_clock::now();

        result.planningTimeMs =
            std::chrono::duration<double, std::milli>(
                endTime - startTime
            ).count();

        return result;
    };

    // 1. 检查起点和终点是否合法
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

    // 二维坐标转换为一维索引
    auto toIndex = [cols](int row, int col) {
        return row * cols + col;
    };

    // 一维索引转换为二维坐标
    auto toPoint = [cols](int index) {
        return GridPoint{
            index / cols,
            index % cols
        };
    };

    // 3. 初始化距离和前驱节点
    const int INF = std::numeric_limits<int>::max();

    std::vector<int> dist(total, INF);
    std::vector<int> parent(total, -1);

    // 优先队列：距离小的节点优先
    using QueueNode = std::pair<int, int>;

    std::priority_queue<
        QueueNode,
        std::vector<QueueNode>,
        std::greater<QueueNode>
    > pq;

    const int startIndex = toIndex(start.row, start.col);
    const int goalIndex = toIndex(goal.row, goal.col);

    dist[startIndex] = 0;
    pq.push({0, startIndex});

    // 四邻域：上、下、左、右
    const int directions[4][2] = {
        {-1, 0},
        {1, 0},
        {0, -1},
        {0, 1}
    };

    // 4. Dijkstra 搜索
    while (!pq.empty()) {
        auto [currentDist, currentIndex] = pq.top();
        pq.pop();

        // 跳过过期队列元素
        if (currentDist != dist[currentIndex]) {
            continue;
        }

        // 记录正式扩展的节点
        result.expandedNodes.push_back(
            toPoint(currentIndex)
        );

        // 到达目标
        if (currentIndex == goalIndex) {
            break;
        }

        const int currentRow = currentIndex / cols;
        const int currentCol = currentIndex % cols;

        // 遍历四个邻居
        for (const auto& direction : directions) {
            const int nextRow = currentRow + direction[0];
            const int nextCol = currentCol + direction[1];

            // 越界检查
            if (!map.isValid(nextRow, nextCol)) {
                continue;
            }

            // 障碍物检查
            if (map.isObstacle(nextRow, nextCol)) {
                continue;
            }

            const int nextIndex = toIndex(nextRow, nextCol);
            const int newDist = currentDist + 1;

            // 松弛操作
            if (newDist < dist[nextIndex]) {
                dist[nextIndex] = newDist;
                parent[nextIndex] = currentIndex;

                pq.push({newDist, nextIndex});
            }
        }
    }

    // 5. 判断是否能够到达终点
    if (dist[goalIndex] == INF) {
        return finish();
    }

    // 6. 根据 parent 反向恢复路径
    int current = goalIndex;

    while (current != -1) {
        result.path.push_back(toPoint(current));

        if (current == startIndex) {
            break;
        }

        current = parent[current];
    }

    // 从起点指向终点
    std::reverse(
        result.path.begin(),
        result.path.end()
    );

    return finish();
}

} // namespace robot_navigation
