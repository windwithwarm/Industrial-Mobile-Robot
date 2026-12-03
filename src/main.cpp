#include <cstdlib>
#include "robot_navigation/GridMap.hpp"
#include "robot_navigation/DijkstraPlanner.hpp"
#include "robot_navigation/AStarPlanner.hpp"
#include "robot_navigation/ObstacleInflator.hpp"
#include "robot_navigation/WarehouseMapFactory.hpp"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

using namespace robot_navigation;

namespace {

constexpr int kInflationRadius = 6;
constexpr double kResolution = 0.1;

const GridPoint kStart{60, 8};
const GridPoint kGoal{60, 190};

int manhattanDistance(GridPoint a, GridPoint b) {
    return std::abs(a.row - b.row) +
           std::abs(a.col - b.col);
}

bool validatePath(
    const GridMap& map,
    const std::vector<GridPoint>& path
) {
    if (path.empty()) {
        return false;
    }

    for (std::size_t i = 0; i < path.size(); ++i) {
        const auto& point = path[i];

        if (!map.isValid(point.row, point.col) ||
            map.isObstacle(point.row, point.col)) {
            return false;
        }

        if (i > 0) {
            const auto& previous = path[i - 1];

            const int distance =
                std::abs(point.row - previous.row) +
                std::abs(point.col - previous.col);

            if (distance != 1) {
                return false;
            }
        }
    }

    return true;
}

double pathLengthMeters(const std::vector<GridPoint>& path) {
    if (path.empty()) {
        return 0.0;
    }

    return static_cast<double>(path.size() - 1) * kResolution;
}

void exportMap(
    const GridMap& map,
    const std::string& filename
) {
    std::ofstream file(filename);

    if (!file.is_open()) {
        throw std::runtime_error("Cannot open file: " + filename);
    }

    file << "row,col,obstacle\n";

    for (int row = 0; row < map.getRows(); ++row) {
        for (int col = 0; col < map.getCols(); ++col) {
            file << row << ','
                 << col << ','
                 << map.isObstacle(row, col)
                 << '\n';
        }
    }
}

void exportPath(
    const std::vector<GridPoint>& path,
    const std::string& filename
) {
    std::ofstream file(filename);

    if (!file.is_open()) {
        throw std::runtime_error("Cannot open file: " + filename);
    }

    file << "sequence,row,col,x_m,y_m\n";

    for (std::size_t i = 0; i < path.size(); ++i) {
        const auto& point = path[i];

        file << i << ','
             << point.row << ','
             << point.col << ','
             << std::fixed << std::setprecision(2)
             << point.col * kResolution << ','
             << point.row * kResolution
             << '\n';
    }
}

void exportMetrics(
    const SearchResult& dijkstra,
    const SearchResult& astar,
    const std::string& filename
) {
    std::ofstream file(filename);

    if (!file.is_open()) {
        throw std::runtime_error("Cannot open file: " + filename);
    }

    file << "algorithm,success,path_length_cells,"
         << "path_length_m,planning_time_ms,expanded_nodes\n";

    auto write = [&](const std::string& name,
                     const SearchResult& result) {
        const bool success = !result.path.empty();

        const std::size_t length =
            success ? result.path.size() - 1 : 0;

        file << name << ','
             << success << ','
             << length << ','
             << pathLengthMeters(result.path) << ','
             << result.planningTimeMs << ','
             << result.expandedNodes.size()
             << '\n';
    };

    write("Dijkstra", dijkstra);
    write("AStar", astar);
}

void printResult(
    const std::string& name,
    const SearchResult& result
) {
    std::cout << "\n[" << name << "]\n";

    if (result.path.empty()) {
        std::cout << "No path found!\n";
        return;
    }

    std::cout << "Path length: "
              << result.path.size() - 1
              << " cells\n";

    std::cout << "Path distance: "
              << pathLengthMeters(result.path)
              << " m\n";

    std::cout << "Planning time: "
              << result.planningTimeMs
              << " ms\n";

    std::cout << "Expanded nodes: "
              << result.expandedNodes.size()
              << '\n';
}

} // namespace

int main() {
    try {
        std::cout << "====================================\n";
        std::cout << " Industrial Mobile Robot Navigation\n";
        std::cout << " Warehouse Global Path Planning\n";
        std::cout << "====================================\n";

        // 1. 创建原始仓库地图
        GridMap rawMap =
            WarehouseMapFactory::createWarehouseMap();

        std::cout << "\n[1] Warehouse map created\n";
        std::cout << "Map size: "
                  << rawMap.getRows() << " x "
                  << rawMap.getCols() << '\n';

        // 2. 障碍物膨胀
        GridMap planningMap =
            ObstacleInflator::inflate(
                rawMap,
                kInflationRadius
            );

        std::cout << "\n[2] Obstacle inflation completed\n";
        std::cout << "Inflation radius: "
                  << kInflationRadius << " cells ("
                  << kInflationRadius * kResolution
                  << " m)\n";

        // 3. 起点、终点检查
        if (!planningMap.isValid(kStart.row, kStart.col) ||
            !planningMap.isValid(kGoal.row, kGoal.col) ||
            planningMap.isObstacle(kStart.row, kStart.col) ||
            planningMap.isObstacle(kGoal.row, kGoal.col)) {
            throw std::runtime_error(
                "Start or goal is blocked in planning map."
            );
        }

        std::cout << "\n[3] Start and goal\n";
        std::cout << "Start: ("
                  << kStart.row << ", " << kStart.col << ")\n";
        std::cout << "Goal: ("
                  << kGoal.row << ", " << kGoal.col << ")\n";

        // 4. 执行 Dijkstra
        DijkstraPlanner dijkstraPlanner;

        SearchResult dijkstraResult =
            dijkstraPlanner.plan(
                planningMap,
                kStart,
                kGoal
            );

        // 5. 执行 A*
        AStarPlanner astarPlanner;

        SearchResult astarResult =
            astarPlanner.plan(
                planningMap,
                kStart,
                kGoal
            );

        std::cout << "\n[4] Planning completed\n";

        printResult("Dijkstra", dijkstraResult);
        printResult("AStar", astarResult);

        // 6. 路径合法性验证
        const bool dijkstraValid =
            validatePath(planningMap, dijkstraResult.path);

        const bool astarValid =
            validatePath(planningMap, astarResult.path);

        std::cout << "\n[5] Path validation\n";
        std::cout << "Dijkstra valid: "
                  << std::boolalpha << dijkstraValid << '\n';
        std::cout << "AStar valid: "
                  << astarValid << '\n';

        if (!dijkstraValid || !astarValid) {
            throw std::runtime_error(
                "Path validation failed."
            );
        }

        // 7. 比较路径最优性
        const int directDistance =
            manhattanDistance(kStart, kGoal);

        const std::size_t dijkstraLength =
            dijkstraResult.path.size() - 1;

        const std::size_t astarLength =
            astarResult.path.size() - 1;

        std::cout << "\n[6] Algorithm comparison\n";
        std::cout << "Manhattan distance: "
                  << directDistance << " cells\n";

        std::cout << "Dijkstra / A* path length equal: "
                  << (dijkstraLength == astarLength)
                  << '\n';

        std::cout << "Actual path requires detour: "
                  << (astarLength > directDistance)
                  << '\n';

        if (dijkstraLength != astarLength) {
            throw std::runtime_error(
                "Dijkstra and A* returned different path lengths."
            );
        }

        if (astarLength <=
            static_cast<std::size_t>(directDistance)) {
            throw std::runtime_error(
                "Warehouse scenario did not force a detour."
            );
        }

        // 8. 导出实验数据
        const std::filesystem::path outputDir =
            "visualization/results";

        std::filesystem::create_directories(outputDir);

        exportMap(
            rawMap,
            (outputDir / "warehouse_raw_map.csv").string()
        );

        exportMap(
            planningMap,
            (outputDir / "warehouse_planning_map.csv").string()
        );

        exportPath(
            dijkstraResult.path,
            (outputDir / "dijkstra_path.csv").string()
        );

        exportPath(
            astarResult.path,
            (outputDir / "astar_path.csv").string()
        );

        exportMetrics(
            dijkstraResult,
            astarResult,
            (outputDir / "planning_metrics.csv").string()
        );

        std::cout << "\n[7] CSV export completed\n";
        std::cout << "Output directory: "
                  << outputDir.string() << '\n';

        std::cout << "\n====================================\n";
        std::cout << " Warehouse planning experiment passed\n";
        std::cout << "====================================\n";
    }
    catch (const std::exception& e) {
        std::cerr << "\n[ERROR] " << e.what() << '\n';
        return 1;
    }

    return 0;
}
