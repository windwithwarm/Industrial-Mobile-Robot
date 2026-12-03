#include "robot_navigation/WarehouseMapFactory.hpp"

namespace robot_navigation {
namespace {

void addRectangle(
    GridMap& map,
    int minRow,
    int maxRow,
    int minCol,
    int maxCol
) {
    for (int row = minRow; row <= maxRow; ++row) {
        for (int col = minCol; col <= maxCol; ++col) {
            map.setObstacle(row, col);
        }
    }
}

// 纵向货架，在指定行区间留出通道
void addShelfColumn(
    GridMap& map,
    int minCol,
    int maxCol,
    int gapStart,
    int gapEnd
) {
    for (int col = minCol; col <= maxCol; ++col) {
        for (int row = 1; row < map.getRows() - 1; ++row) {
            if (row >= gapStart && row <= gapEnd) {
                continue;
            }

            map.setObstacle(row, col);
        }
    }
}

} // namespace

GridMap WarehouseMapFactory::createWarehouseMap() {
    constexpr int rows = 120;
    constexpr int cols = 200;

    GridMap map(rows, cols);

    // 仓库外围墙体
    addRectangle(map, 0, 0, 0, cols - 1);
    addRectangle(map, rows - 1, rows - 1, 0, cols - 1);
    addRectangle(map, 0, rows - 1, 0, 0);
    addRectangle(map, 0, rows - 1, cols - 1, cols - 1);

    // 交错式纵向货架，形成连续绕行路线
    addShelfColumn(map, 40, 43, 20, 45);
    addShelfColumn(map, 80, 83, 70, 95);
    addShelfColumn(map, 120, 123, 20, 45);
    addShelfColumn(map, 160, 163, 70, 95);

    return map;
}

} // namespace robot_navigation