
#include "robot_navigation/GridMap.hpp"

#include <iostream>
#include <stdexcept>
#include <vector>

namespace robot_navigation {

// 检查地图尺寸是否合法
namespace {

int validateDimension(int dimension)
{
    if (dimension <= 0) {
        throw std::invalid_argument(
            "GridMap dimensions must be greater than zero."
        );
    }

    return dimension;
}

} // anonymous namespace


// 构造函数
GridMap::GridMap(int rows, int cols)
    : rows_(validateDimension(rows)),
      cols_(validateDimension(cols)),
      grid_(rows_, std::vector<int>(cols_, 0))
{
}


// 判断坐标是否合法
bool GridMap::isValid(int row, int col) const
{
    return row >= 0 &&
           row < rows_ &&
           col >= 0 &&
           col < cols_;
}


// 设置障碍物
void GridMap::setObstacle(int row, int col)
{
    if (!isValid(row, col)) {
        throw std::out_of_range(
            "Obstacle coordinate is out of map bounds."
        );
    }

    grid_[row][col] = 1;
}


// 移除障碍物
void GridMap::removeObstacle(int row, int col)
{
    if (!isValid(row, col)) {
        throw std::out_of_range(
            "Obstacle coordinate is out of map bounds."
        );
    }

    grid_[row][col] = 0;
}


// 判断是否为障碍物
bool GridMap::isObstacle(int row, int col) const
{
    if (!isValid(row, col)) {
        throw std::out_of_range(
            "Query coordinate is out of map bounds."
        );
    }

    return grid_[row][col] == 1;
}


// 获取行数
int GridMap::getRows() const
{
    return rows_;
}


// 获取列数
int GridMap::getCols() const
{
    return cols_;
}


// 打印地图
void GridMap::print() const
{
    for (const auto& row : grid_) {

        for (const auto& cell : row) {
            std::cout << cell << " ";
        }

        std::cout << '\n';
    }
}

} // namespace robot_navigation
