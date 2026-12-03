
#include "robot_navigation/AStarPlanner.hpp"
#include "robot_navigation/DijkstraPlanner.hpp"
#include "robot_navigation/ObstacleInflator.hpp"
#include "robot_navigation/WarehouseMapFactory.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <stdexcept>
#include <string>
#include <vector>

using namespace robot_navigation;

namespace {

constexpr int kRows = 120;
constexpr int kCols = 200;
constexpr int kRepeatCount = 50;
constexpr int kWarmupCount = 3;
constexpr double kResolution = 0.1;

const GridPoint kStart{60, 8};
const GridPoint kGoal{60, 190};

struct BenchmarkStats {
    double successRate = 0.0;
    double meanTimeMs = 0.0;
    double medianTimeMs = 0.0;
    double p95TimeMs = 0.0;
    double meanExpandedNodes = 0.0;
    double meanPathLength = 0.0;
};

double percentile(
    std::vector<double> values,
    double p
) {
    if (values.empty()) {
        return 0.0;
    }

    std::sort(values.begin(), values.end());

    const std::size_t index =
        static_cast<std::size_t>(
            std::ceil(p * values.size())
        ) - 1;

    return values[std::min(index, values.size() - 1)];
}

BenchmarkStats calculateStats(
    const std::vector<SearchResult>& results
) {
    BenchmarkStats stats;

    if (results.empty()) {
        return stats;
    }

    std::vector<double> times;
    std::vector<double> expandedNodes;
    std::vector<double> pathLengths;

    int successCount = 0;

    for (const auto& result : results) {
        times.push_back(result.planningTimeMs);

        expandedNodes.push_back(
            static_cast<double>(result.expandedNodes.size())
        );

        if (!result.path.empty()) {
            ++successCount;

            pathLengths.push_back(
                static_cast<double>(result.path.size() - 1)
            );
        }
    }

    stats.successRate =
        100.0 * successCount / results.size();

    stats.meanTimeMs =
        std::accumulate(times.begin(), times.end(), 0.0)
        / times.size();

    stats.medianTimeMs = percentile(times, 0.50);
    stats.p95TimeMs = percentile(times, 0.95);

    stats.meanExpandedNodes =
        std::accumulate(
            expandedNodes.begin(),
            expandedNodes.end(),
            0.0
        ) / expandedNodes.size();

    if (!pathLengths.empty()) {
        stats.meanPathLength =
            std::accumulate(
                pathLengths.begin(),
                pathLengths.end(),
                0.0
            ) / pathLengths.size();
    }

    return stats;
}

template <typename Planner>
std::vector<SearchResult> runBenchmark(
    Planner& planner,
    const GridMap& map
) {
    // 预热，尽量降低首次执行的额外开销
    for (int i = 0; i < kWarmupCount; ++i) {
        planner.plan(map, kStart, kGoal);
    }

    std::vector<SearchResult> results;
    results.reserve(kRepeatCount);

    for (int i = 0; i < kRepeatCount; ++i) {
        results.push_back(
            planner.plan(map, kStart, kGoal)
        );
    }

    return results;
}

void writeRow(
    std::ofstream& file,
    int radius,
    const std::string& algorithm,
    const BenchmarkStats& stats
) {
    file << radius << ','
         << radius * kResolution << ','
         << algorithm << ','
         << stats.successRate << ','
         << stats.meanTimeMs << ','
         << stats.medianTimeMs << ','
         << stats.p95TimeMs << ','
         << stats.meanExpandedNodes << ','
         << stats.meanPathLength << ','
         << stats.meanPathLength * kResolution
         << '\n';
}

} // namespace

int main() {
    try {
        const std::vector<int> inflationRadii = {
            3, 6, 9, 12, 13, 14
        };

        const GridMap rawMap =
            WarehouseMapFactory::createWarehouseMap();

        const std::filesystem::path outputDir =
            "visualization/results";

        std::filesystem::create_directories(outputDir);

        std::ofstream csv(
            outputDir / "inflation_benchmark.csv"
        );

        if (!csv.is_open()) {
            throw std::runtime_error(
                "Cannot create benchmark CSV."
            );
        }

        csv << std::fixed << std::setprecision(6);

        csv << "inflation_radius_cells,"
            << "inflation_radius_m,"
            << "algorithm,"
            << "success_rate_percent,"
            << "mean_time_ms,"
            << "median_time_ms,"
            << "p95_time_ms,"
            << "mean_expanded_nodes,"
            << "mean_path_length_cells,"
            << "mean_path_length_m\n";

        std::cout
            << "========================================\n"
            << " Warehouse Inflation Benchmark\n"
            << "========================================\n";

        std::cout << "Map: "
                  << kRows << " x " << kCols << '\n';

        std::cout << "Start: ("
                  << kStart.row << ", "
                  << kStart.col << ")\n";

        std::cout << "Goal: ("
                  << kGoal.row << ", "
                  << kGoal.col << ")\n";

        std::cout << "Repeats per algorithm: "
                  << kRepeatCount << "\n\n";

        for (const int radius : inflationRadii) {
            std::cout
                << "----------------------------------------\n"
                << "Inflation radius: "
                << radius << " cells ("
                << radius * kResolution << " m)\n";

            const GridMap planningMap =
                ObstacleInflator::inflate(rawMap, radius);

            DijkstraPlanner dijkstra;
            AStarPlanner astar;

            const auto dijkstraResults =
                runBenchmark(dijkstra, planningMap);

            const auto astarResults =
                runBenchmark(astar, planningMap);

            const auto dijkstraStats =
                calculateStats(dijkstraResults);

            const auto astarStats =
                calculateStats(astarResults);

            writeRow(
                csv,
                radius,
                "Dijkstra",
                dijkstraStats
            );

            writeRow(
                csv,
                radius,
                "AStar",
                astarStats
            );

            std::cout << std::fixed
                      << std::setprecision(3);

            std::cout
                << "Dijkstra: success="
                << dijkstraStats.successRate
                << "%, mean="
                << dijkstraStats.meanTimeMs
                << " ms, expanded="
                << dijkstraStats.meanExpandedNodes
                << '\n';

            std::cout
                << "A*:       success="
                << astarStats.successRate
                << "%, mean="
                << astarStats.meanTimeMs
                << " ms, expanded="
                << astarStats.meanExpandedNodes
                << '\n';
        }

        csv.close();

        std::cout
            << "\nBenchmark completed.\n"
            << "CSV: visualization/results/"
            << "inflation_benchmark.csv\n";
    }
    catch (const std::exception& e) {
        std::cerr << "[ERROR] "
                  << e.what() << '\n';

        return 1;
    }

    return 0;
}
