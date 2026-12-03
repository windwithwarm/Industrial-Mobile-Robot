#ifndef ROBOT_NAVIGATION_GRID_MAP_HPP
#define ROBOT_NAVIGATION_GRID_MAP_HPP

#include <vector>

namespace robot_navigation {
   
class GridMap {
public:
    //构造函数
    GridMap(int rows,int cols);

    //设置障碍物
    void setObstacle(int row, int col);

    // 移除障碍物
    void removeObstacle(int row, int col);

    // 判断是否为障碍物
    bool isObstacle(int row, int col) const;

    // 判断坐标是否合法
    bool isValid(int row, int col) const;

    // 获取地图尺寸
    int getRows() const;
    int getCols() const;

    // 打印地图
    void print() const;

private:
    int rows_;
    int cols_;

    // 0：可通行，1：障碍物
    std::vector<std::vector<int>> grid_;
    };

} //namespace robot_navigation

#endif