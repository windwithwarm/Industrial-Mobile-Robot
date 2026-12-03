#include "robot_navigation/ObstacleInflator.hpp"

#include <stdexcept>

namespace robot_navigation {

GridMap ObstacleInflator::inflate(
    const GridMap& rawMap,
    int radiusCells
) {
    if (radiusCells < 0) {
        throw std::invalid_argument(
            "Inflation radius cannot be negative."
        );
    }

    const int rows = rawMap.getRows();
    const int cols = rawMap.getCols();

    GridMap inflatedMap(rows, cols);

    const int radiusSquared =
        radiusCells * radiusCells;

    for (int row = 0; row < rows; ++row) {
        for (int col = 0; col < cols; ++col) {

            bool blocked = false;

            // 1. 考虑地图边界安全距离
            if (row < radiusCells ||
                col < radiusCells ||
                row >= rows - radiusCells ||
                col >= cols - radiusCells) {
                blocked = true;
            }

            // 2. 检查周围障碍物
            for (int dr = -radiusCells;
                 dr <= radiusCells && !blocked;
                 ++dr) {

                for (int dc = -radiusCells;
                     dc <= radiusCells;
                     ++dc) {

                    // 圆形膨胀区域
                    if (dr * dr + dc * dc >
                        radiusSquared) {
                        continue;
                    }

                    const int nr = row + dr;
                    const int nc = col + dc;

                    if (rawMap.isValid(nr, nc) &&
                        rawMap.isObstacle(nr, nc)) {
                        blocked = true;
                        break;
                    }
                }
            }

            if (blocked) {
                inflatedMap.setObstacle(row, col);
            }
        }
    }

    return inflatedMap;
}

} // namespace robot_navigation