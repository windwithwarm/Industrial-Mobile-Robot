
#include "robot_navigation/GridMap.hpp"
#include "robot_navigation/DijkstraPlanner.hpp"
#include "robot_navigation/AStarPlanner.hpp"

#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

using namespace robot_navigation;
namespace fs = std::filesystem;

// 输出地图数据
void exportMap(
    const GridMap& map,
    const std::string& filename
) {
    std::ofstream file(filename);

    if (!file.is_open()) {
        throw std::runtime_error("Cannot open map CSV.");
    }

    file << "row,col,is_obstacle\n";

    for (int row = 0; row < map.getRows(); ++row) {
        for (int col = 0; col < map.getCols(); ++col) {
            file << row << ","
                 << col << ","
                 << (map.isObstacle(row, col) ? 1 : 0)
                 << "\n";
        }
    }
}

// 输出搜索扩展节点和最终路径
void exportSearchResult(
    const SearchResult& result,
    const std::string& algorithm,
    const std::string& filename
) {
    std::ofstream file(filename);

    if (!file.is_open()) {
        throw std::runtime_error("Cannot open search CSV.");
    }

    file << "algorithm,type,row,col,order\n";

    for (std::size_t i = 0;
         i < result.expandedNodes.size(); ++i) {
        const auto& point = result.expandedNodes[i];

        file << algorithm << ",expanded,"
             << point.row << ","
             << point.col << ","
             << i << "\n";
    }

    for (std::size_t i = 0;
         i < result.path.size(); ++i) {
        const auto& point = result.path[i];

        file << algorithm << ",path,"
             << point.row << ","
             << point.col << ","
             << i << "\n";
    }
}

// 输出算法性能指标
void exportMetrics(
    const SearchResult& dijkstraResult,
    const SearchResult& astarResult,
    const std::string& filename
) {
    std::ofstream file(filename);

    if (!file.is_open()) {
        throw std::runtime_error("Cannot open metrics CSV.");
    }

    file << "algorithm,path_length,expanded_nodes,"
         << "planning_time_ms,path_found\n";

    auto writeResult = [&file](
        const std::string& name,
        const SearchResult& result
    ) {
        const int pathLength = result.path.empty()
            ? -1
            : static_cast<int>(result.path.size()) - 1;

        file << name << ","
             << pathLength << ","
             << result.expandedNodes.size() << ","
             << result.planningTimeMs << ","
             << (result.path.empty() ? 0 : 1)
             << "\n";
    };

    writeResult("Dijkstra", dijkstraResult);
    writeResult("AStar", astarResult);
}

int main() {
    try {
        const std::string outputDir =
            "visualization/results";

        fs::create_directories(outputDir);

        // 1. 创建测试地图
        GridMap map(20, 30);

        // 第一组障碍物：竖直墙，留一个通道
        for (int row = 0; row < 16; ++row) {
            if (row != 8) {
                map.setObstacle(row, 7);
            }
        }

        // 第二组障碍物：竖直墙，留一个通道
        for (int row = 4; row < 20; ++row) {
            if (row != 12) {
                map.setObstacle(row, 15);
            }
        }

        // 第三组障碍物：横向墙，留一个通道
        for (int col = 16; col < 27; ++col) {
            if (col != 21) {
                map.setObstacle(14, col);
            }
        }

        const GridPoint start{1, 1};
        const GridPoint goal{18, 28};

        // 2. 分别运行两个算法
        DijkstraPlanner dijkstra;
        AStarPlanner astar;

        const SearchResult dijkstraResult =
            dijkstra.plan(map, start, goal);

        const SearchResult astarResult =
            astar.plan(map, start, goal);

        if (dijkstraResult.path.empty() ||
            astarResult.path.empty()) {
            throw std::runtime_error(
                "Path planning failed. Check the test map."
            );
        }

        // 3. 导出 CSV
        exportMap(
            map,
            outputDir + "/map.csv"
        );

        exportSearchResult(
            dijkstraResult,
            "Dijkstra",
            outputDir + "/search_results.csv"
        );

        // A* 搜索结果追加到同一个 CSV
        {
            std::ofstream file(
                outputDir + "/search_results.csv",
                std::ios::app
            );

            if (!file.is_open()) {
                throw std::runtime_error(
                    "Cannot append search CSV."
                );
            }

            for (std::size_t i = 0;
                 i < astarResult.expandedNodes.size(); ++i) {
                const auto& point =
                    astarResult.expandedNodes[i];

                file << "AStar,expanded,"
                     << point.row << ","
                     << point.col << ","
                     << i << "\n";
            }

            for (std::size_t i = 0;
                 i < astarResult.path.size(); ++i) {
                const auto& point = astarResult.path[i];

                file << "AStar,path,"
                     << point.row << ","
                     << point.col << ","
                     << i << "\n";
            }
        }

        exportMetrics(
            dijkstraResult,
            astarResult,
            outputDir + "/metrics.csv"
        );

        // 4. 输出统计信息
        std::cout << "\n===== Planning Results =====\n";

        std::cout << "Dijkstra path length: "
                  << dijkstraResult.path.size() - 1
                  << "\n";

        std::cout << "Dijkstra expanded nodes: "
                  << dijkstraResult.expandedNodes.size()
                  << "\n";

        std::cout << "Dijkstra time: "
                  << dijkstraResult.planningTimeMs
                  << " ms\n";

        std::cout << "\nA* path length: "
                  << astarResult.path.size() - 1
                  << "\n";

        std::cout << "A* expanded nodes: "
                  << astarResult.expandedNodes.size()
                  << "\n";

        std::cout << "A* time: "
                  << astarResult.planningTimeMs
                  << " ms\n";

        std::cout << "\nCSV files exported to: "
                  << outputDir << "\n";

    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 1;
    }

    return 0;
}
