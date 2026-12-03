
#include "robot_navigation/AckermannTracking.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>

using namespace robot_navigation;

namespace fs = std::filesystem;


// =====================================
// 1. 读取之前 Hybrid A* 导出的路径
// =====================================

std::vector<HybridPathPoint> loadPath(
    const fs::path& file
) {

    std::ifstream in(file);

    if (!in) {

        throw std::runtime_error(
            "Cannot open " + file.string()
        );
    }

    std::string line;

    std::getline(in, line);

    std::vector<HybridPathPoint> path;

    while (std::getline(in, line)) {

        std::replace(
            line.begin(),
            line.end(),
            ',',
            ' '
        );

        std::istringstream s(line);

        HybridPathPoint p;

        if (!(s >> p.state.x
                >> p.state.y
                >> p.state.yaw
                >> p.direction
                >> p.steer)) {

            throw std::runtime_error(
                "Invalid path CSV"
            );
        }

        path.push_back(p);
    }

    if (path.size() < 2) {

        throw std::runtime_error(
            "Path is empty or too short"
        );
    }

    return path;
}


// =====================================
// 2. 导出实际运动轨迹
// =====================================

void exportTracking(
    const fs::path& file,
    const TrackingResult& result
) {

    std::ofstream out(file);

    if (!out) {
        throw std::runtime_error("Cannot write CSV");
    }

    out << std::setprecision(12);

    out << "time,x,y,yaw,velocity,"
           "steer,error,gear\n";

    for (const auto& s : result.samples) {

        out << s.time << ","
            << s.state.x << ","
            << s.state.y << ","
            << s.state.yaw << ","
            << s.velocity << ","
            << s.steer << ","
            << s.error << ","
            << s.gear << "\n";
    }
}


void exportReference(
    const fs::path& file,
    const std::vector<HybridPathPoint>& path
) {

    std::ofstream out(file);

    if (!out) {
        throw std::runtime_error("Cannot write CSV");
    }

    out << std::setprecision(12);

    out << "x,y,yaw,direction,steer\n";

    for (const auto& p : path) {

        out << p.state.x << ","
            << p.state.y << ","
            << p.state.yaw << ","
            << p.direction << ","
            << p.steer << "\n";
    }
}


// =====================================
// 3. 完整实验
// =====================================

int main() {

    const VehicleModel model;

    const TrackingOptions options;

    const AckermannTracker tracker(model, options);

    const fs::path output =
        "results/ackermann_tracking";

    fs::create_directories(output);

    std::ofstream summary(
        output / "benchmark.csv"
    );

    assert(summary.is_open());

    summary << "scenario,status,time_s,"
               "rmse_m,max_error_m,"
               "position_error_m,yaw_error_rad,"
               "gear_changes\n";


    // 通用测试接口
    auto run = [&](

        const std::string& name,

        const HybridCostMap& map,

        const std::vector<HybridPathPoint>& path,

        VehicleState initial

    ) {

        const auto result =
            tracker.run(map, path, initial);

        const double time =

            result.samples.empty()

            ? 0.0

            : result.samples.back().time;


        std::cout

            << "\n========== " << name
            << " ==========\n"

            << "Status: "
            << result.status << "\n"

            << "Tracking time: "
            << time << " s\n"

            << "RMSE: "
            << result.rmse << " m\n"

            << "Max tracking error: "
            << result.max_error << " m\n"

            << "Final position error: "
            << result.position_error << " m\n"

            << "Final yaw error: "
            << result.yaw_error * 180.0
                / 3.14159265358979323846
            << " deg\n"

            << "Gear changes: "
            << result.gear_changes << "\n";


        // 检查已执行运动的状态与控制约束
        const CollisionChecker checker(map, model);

        for (std::size_t i = 0;
             i < result.samples.size(); ++i) {

            const auto& s = result.samples[i];

            assert(!checker.inCollision(s.state));

            assert(
                std::abs(s.steer)
                    <= model.max_steer + 1e-9
            );

            const double speed_cap =

                s.gear > 0

                ? options.forward_speed

                : options.reverse_speed;

            assert(
                std::abs(s.velocity)
                    <= speed_cap + 1e-9
            );

            if (i > 0) {

                const auto& prev =
                    result.samples[i - 1];

                const double dt =
                    s.time - prev.time;

                assert(

                    std::abs(s.steer - prev.steer)

                    <= options.steering_rate * dt
                        + 1e-8
                );

                assert(

                    std::abs(s.velocity - prev.velocity)

                    <= std::max(
                        options.acceleration,
                        options.deceleration
                    ) * dt + 1e-8
                );

                // 换向必须发生在停车状态
                if (s.gear != prev.gear) {

                    assert(std::abs(s.velocity) < 1e-8);

                    assert(std::abs(prev.velocity) < 1e-8);
                }
            }
        }


        exportTracking(
            output / (name + "_tracking.csv"),
            result
        );

        exportReference(
            output / (name + "_reference.csv"),
            path
        );


        summary

            << name << ","

            << result.status << ","

            << time << ","

            << result.rmse << ","

            << result.max_error << ","

            << result.position_error << ","

            << result.yaw_error << ","

            << result.gear_changes << "\n";

        summary.flush();

        return result;
    };


    // =====================================
    // 4. 复用之前的绕障与倒车场景
    // =====================================

    HybridCostMap detour(140, 100, 0.1);

    for (int y = 30; y < 60; ++y) {

        for (int x = 50; x < 80; ++x) {

            detour.set(x, y, 254);
        }
    }


    HybridCostMap parking(80, 40, 0.1);

    for (int y = 0; y < 40; ++y) {

        for (int x = 0; x < 80; ++x) {

            if (y < 15 || y >= 25) {

                parking.set(x, y, 254);
            }
        }
    }


    for (const std::string name : {

        "detour_lambda0",

        "detour_lambda8",

        "reverse_parking"

    }) {

        const auto path = loadPath(

            fs::path("results/hybrid_astar") /

            (name + "_path.csv")
        );

        run(

            name,

            name == "reverse_parking"
                ? parking : detour,

            path,

            path.front().state
        );
    }


    // =====================================
    // 5. 构造前进 + 倒车的换向场景
    // =====================================

    HybridCostMap empty(100, 80, 0.1);

    std::vector<HybridPathPoint> path{

        {{3.0, 3.0, 0.0}, 0, 0.0}
    };


    auto append = [&](

        int gear,

        double steer,

        int count

    ) {

        for (int i = 0; i < count; ++i) {

            const auto next = model.propagate(

                path.back().state,

                gear * 0.05,

                steer
            );

            path.push_back({

                next,

                gear,

                steer
            });
        }
    };


    // 前进2米
    append(1, 0.0, 40);

    // 倒车1.5米，同时保持一定转向
    append(-1, 0.25, 30);


    const auto cusp = run(

        "cusp",

        empty,

        path,

        path.front().state
    );


    assert(
        std::string(cusp.status) == "SUCCESS"
    );

    assert(cusp.gear_changes == 1);


    // =====================================
    // 6. 初始位姿误差实验
    // =====================================

    const auto offset = run(

        "offset",

        empty,

        path,

        {3.0, 3.1, 0.1}
    );


    assert(
        std::string(offset.status) == "SUCCESS"
    );

    assert(offset.gear_changes == 1);


    // =====================================
    // 7. 路径上出现障碍物
    // =====================================

    empty.set(44, 30, 254);


    const auto blocked = run(

        "blocked",

        empty,

        path,

        path.front().state
    );


    assert(

        std::string(blocked.status)

        == "COLLISION_PREDICTED"
    );


    std::cout

        << "\nALL TRACKING REGRESSION TESTS PASSED\n";


    return 0;
}
