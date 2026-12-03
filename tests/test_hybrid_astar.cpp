
#include "robot_navigation/HybridAStarPlanner.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>

using namespace robot_navigation;

namespace fs = std::filesystem;


// 生成矩形障碍物
void fillRect(
    HybridCostMap& map,
    int x0,
    int y0,
    int x1,
    int y1
) {

    for (int y = y0; y < y1; ++y) {

        for (int x = x0; x < x1; ++x) {

            map.set(x, y, 254);
        }
    }
}


// 构造实验用障碍物风险梯度
void addSoftCosts(HybridCostMap& map) {

    const auto raw = map.costs;

    for (int y = 0; y < map.height; ++y) {

        for (int x = 0; x < map.width; ++x) {

            if (map.at(x, y) >= 253) {
                continue;
            }

            double nearest = 11.0;

            for (int dy = -10; dy <= 10; ++dy) {

                for (int dx = -10; dx <= 10; ++dx) {

                    const int xx = x + dx;
                    const int yy = y + dy;

                    if (
                        xx < 0 ||
                        yy < 0 ||
                        xx >= map.width ||
                        yy >= map.height
                    ) {

                        continue;
                    }

                    const auto cost =
                        raw[
                            static_cast<std::size_t>(yy)
                            * map.width + xx
                        ];

                    if (cost >= 254) {

                        nearest = std::min(

                            nearest,

                            std::hypot(dx, dy)
                        );
                    }
                }
            }

            if (nearest <= 10.0) {

                const auto cost =
                    static_cast<std::uint8_t>(

                        std::round(

                            252.0 *

                            std::exp(-0.42 * nearest)
                        )
                    );

                map.set(x, y, cost);
            }
        }
    }
}


// 导出地图
void exportMap(
    const fs::path& filename,
    const HybridCostMap& map
) {

    std::ofstream file(filename);

    assert(file.is_open());

    file << "x,y,cost\n";

    for (int y = 0; y < map.height; ++y) {

        for (int x = 0; x < map.width; ++x) {

            file
                << map.origin_x
                    + (x + 0.5) * map.resolution
                << ","

                << map.origin_y
                    + (y + 0.5) * map.resolution
                << ","

                << static_cast<int>(map.at(x, y))
                << "\n";
        }
    }
}


// 导出完整路径
void exportPath(
    const fs::path& filename,
    const HybridResult& result
) {

    std::ofstream file(filename);

    assert(file.is_open());

    file << "x,y,yaw,direction,steer\n";

    file << std::setprecision(12);

    for (const auto& p : result.path) {

        file
            << p.state.x << ","
            << p.state.y << ","
            << p.state.yaw << ","
            << p.direction << ","
            << p.steer << "\n";
    }
}


int main() {

    const VehicleModel model;

    HybridOptions options;

    const fs::path output =
        "results/hybrid_astar";

    fs::create_directories(output);


    // Benchmark 文件
    std::ofstream csv(
        output / "benchmark.csv"
    );

    assert(csv.is_open());

    csv <<
        "scenario,lambda,status,"
        "length_m,time_ms,expanded,"
        "position_error_m,yaw_error_rad,"
        "reverse_m,gear_changes,"
        "mean_reference_cost,"
        "max_reference_cost,objective\n";


    // 通用实验函数
    auto run = [&](

        const std::string& name,

        const HybridCostMap& map,

        VehicleState start,

        VehicleState goal,

        HybridOptions opt,

        HybridStatus expected,

        bool must_reverse = false

    ) {

        const HybridAStarPlanner planner(
            model, opt
        );

        const CollisionChecker checker(
            map, model
        );

        const auto result =
            planner.plan(map, start, goal);


        std::cout
            << "\n========== "
            << name
            << " ==========\n"

            << "Status: "
            << hybridStatusName(result.status)
            << "\n"

            << "Planning time: "
            << result.time_ms
            << " ms\n"

            << "Expanded: "
            << result.expanded
            << "\n"

            << "Path length: "
            << result.length
            << " m\n"

            << "Path points: "
            << result.path.size()
            << "\n";


        assert(result.status == expected);


        double reverse = 0.0;
        double sum_cost = 0.0;

        int max_cost = 0;
        int gear_changes = 0;
        int previous_direction = 0;


        if (result.status == HybridStatus::Success) {

            assert(!result.path.empty());

            assert(
                result.position_error
                    <= opt.goal_position_tolerance
            );

            assert(
                result.yaw_error
                    <= opt.goal_yaw_tolerance
            );


            for (
                std::size_t i = 0;
                i < result.path.size();
                ++i
            ) {

                const auto& p = result.path[i];


                // 验证整条输出路径的采样位姿
                assert(
                    !checker.inCollision(p.state)
                );

                assert(
                    std::abs(p.steer)
                        <= model.max_steer + 1e-9
                );


                int col;
                int row;

                assert(
                    map.worldToCell(

                        p.state.x,

                        p.state.y,

                        col,

                        row
                    )
                );


                const int cost =
                    map.at(col, row);

                sum_cost += cost;

                max_cost =
                    std::max(max_cost, cost);


                if (i > 0) {

                    const auto& prev =
                        result.path[i - 1].state;

                    const double d =
                        std::hypot(

                            p.state.x - prev.x,

                            p.state.y - prev.y
                        );


                    if (p.direction < 0) {

                        reverse += d;
                    }


                    if (
                        previous_direction != 0 &&
                        previous_direction != p.direction
                    ) {

                        ++gear_changes;
                    }

                    previous_direction =
                        p.direction;
                }
            }


            if (must_reverse) {

                assert(reverse > 0.1);
            }
        }


        const double mean_cost =
            result.path.empty()

            ? 0.0

            : sum_cost / result.path.size();


        std::cout

            << "Position error: "
            << result.position_error
            << " m\n"

            << "Yaw error: "
            << result.yaw_error * 180.0
                / 3.14159265358979323846
            << " deg\n"

            << "Reverse distance: "
            << reverse
            << " m\n"

            << "Gear changes: "
            << gear_changes
            << "\n"

            << "Mean reference cost: "
            << mean_cost
            << "\n"

            << "Max reference cost: "
            << max_cost
            << "\n"

            << "Objective: "
            << result.objective
            << "\n"

            << "[PASS]\n";


        csv

            << name << ","

            << opt.obstacle_weight << ","

            << hybridStatusName(result.status)
            << ","

            << result.length << ","

            << result.time_ms << ","

            << result.expanded << ","

            << result.position_error << ","

            << result.yaw_error << ","

            << reverse << ","

            << gear_changes << ","

            << mean_cost << ","

            << max_cost << ","

            << result.objective << "\n";

        csv.flush();


        exportMap(
            output / (name + "_map.csv"),
            map
        );

        exportPath(
            output / (name + "_path.csv"),
            result
        );
    };


    // ==================================
    // 实验1、2：障碍物绕行与安全代价
    // ==================================

    HybridCostMap detour(
        140, 100, 0.1
    );

    fillRect(
        detour,
        50, 30,
        80, 60
    );

    addSoftCosts(detour);


    auto low_risk = options;
    low_risk.obstacle_weight = 0.0;

    run(

        "detour_lambda0",

        detour,

        {2.0, 4.5, 0.0},

        {11.0, 4.5, 0.0},

        low_risk,

        HybridStatus::Success
    );


    auto high_risk = options;
    high_risk.obstacle_weight = 8.0;

    run(

        "detour_lambda8",

        detour,

        {2.0, 4.5, 0.0},

        {11.0, 4.5, 0.0},

        high_risk,

        HybridStatus::Success
    );


    // ==================================
    // 实验3：狭窄通道倒车
    // ==================================

    HybridCostMap parking(
        80, 40, 0.1
    );

    fillRect(
        parking,
        0, 0,
        80, 15
    );

    fillRect(
        parking,
        0, 25,
        80, 40
    );


    run(

        "reverse_parking",

        parking,

        {6.0, 2.0, 0.0},

        {3.0, 2.0, 0.0},

        options,

        HybridStatus::Success,

        true
    );


    // ==================================
    // 实验4：目标发生碰撞
    // ==================================

    run(

        "blocked_goal",

        detour,

        {2.0, 4.5, 0.0},

        {6.0, 4.5, 0.0},

        options,

        HybridStatus::InvalidGoal
    );


    // ==================================
    // 实验5：完全隔断的狭窄通道
    // ==================================

    HybridCostMap wall(
        60, 40, 0.1
    );

    fillRect(wall, 0, 0, 60, 15);

    fillRect(wall, 0, 25, 60, 40);

    fillRect(wall, 29, 15, 31, 25);


    run(

        "no_path",

        wall,

        {1.0, 2.0, 0.0},

        {4.5, 2.0, 0.0},

        options,

        HybridStatus::NoPath
    );


    // ==================================
    // 实验6：限制搜索资源
    // ==================================

    auto limited = options;

    limited.max_expansions = 1;

    run(

        "expansion_limit",

        detour,

        {2.0, 4.5, 0.0},

        {11.0, 4.5, 0.0},

        limited,

        HybridStatus::ExpansionLimit
    );


    // ==================================
    // 实验7：规划取消
    // ==================================

    HybridAStarPlanner planner(model, options);

    const auto cancelled = planner.plan(

        detour,

        {2.0, 4.5, 0.0},

        {11.0, 4.5, 0.0},

        []() {
            return true;
        }
    );

    assert(
        cancelled.status
            == HybridStatus::Cancelled
    );

    std::cout
        << "\n[PASS] Planning cancellation\n";


    std::cout
        << "\nALL TESTS PASSED\n";

    return 0;
}
