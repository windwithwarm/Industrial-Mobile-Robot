
#include "robot_navigation/AckermannTracking.hpp"

#include <cassert>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

using namespace robot_navigation;

namespace fs = std::filesystem;


// =====================================
// 1. 导航实验统计结果
// =====================================

struct OnlineResult {

    std::string status = "FAILED";

    int attempts = 0;
    int stops = 0;
    int waits = 0;

    double sim_time = 0;
    double planning_ms = 0;

    double brake_time = 0;
    double brake_distance = 0;

    double goal_error = 0;
    double yaw_error = 0;
};


void fillRect(
    HybridCostMap& map,
    int x0, int y0,
    int x1, int y1,
    std::uint8_t cost
) {

    for (int y = y0; y < y1; ++y) {

        for (int x = x0; x < x1; ++x) {

            map.set(x, y, cost);
        }
    }
}


// =====================================
// 2. 在线导航实验
// =====================================

OnlineResult runScenario(
    const std::string& name,
    bool corridor,
    bool live,
    const fs::path& output
) {

    fs::create_directories(output);

    OnlineResult stats;

    const VehicleModel model;

    // 规划轮廓额外增加15厘米安全裕量
    VehicleModel planning_model = model;

    planning_model.front += 0.15;
    planning_model.rear += 0.15;
    planning_model.width += 0.30;


    HybridOptions options;

    options.obstacle_weight = 0.0;
    options.max_expansions = 100000;

    const HybridAStarPlanner planner(
        planning_model,
        options
    );


    // 3. 构建实验地图
    HybridCostMap map(

        corridor ? 80 : 140,

        corridor ? 40 : 100,

        0.1
    );

    if (corridor) {

        fillRect(map, 0, 0, 80, 15, 254);

        fillRect(map, 0, 25, 80, 40, 254);
    }


    VehicleState current{

        2.0,

        corridor ? 2.0 : 4.5,

        0.0
    };

    const VehicleState goal{

        corridor ? 6.5 : 11.0,

        current.y,

        0.0
    };


    double current_steer = 0;
    double now = 0;

    bool inserted = false;
    bool cleared = false;

    std::ofstream trajectory(
        output / "trajectory.csv"
    );

    std::ofstream events(
        output / "events.csv"
    );

    std::ofstream paths(
        output / "paths.csv"
    );

    if (!trajectory || !events || !paths) {

        throw std::runtime_error(
            "Cannot create experiment CSV"
        );
    }

    trajectory << std::setprecision(12);
    events << std::setprecision(12);
    paths << std::setprecision(12);

    trajectory << "time,x,y,yaw,velocity,"
                  "steer,state\n";

    events << "time,event,detail\n";

    paths << "version,x,y,yaw,direction\n";


    // 4. 日志与实时数据输出
    auto event = [&](

        const std::string& type,

        const std::string& detail

    ) {

        events << now << ","
               << type << ","
               << detail << "\n";

        events.flush();

        std::cout

            << "EVENT " << now << " "

            << type << " "

            << detail << std::endl;
    };


    auto publishMap = [&]() {

        if (!live) {
            return;
        }

        std::cout << "GRID "
                  << map.width << " "
                  << map.height << " "
                  << map.resolution;

        for (auto c : map.costs) {

            std::cout << " "

                << (c >= 254 ? 100 : 0);
        }

        std::cout << std::endl;
    };


    auto record = [&](

        VehicleState s,

        double velocity,

        double steer,

        const std::string& mode

    ) {

        trajectory

            << now << ","

            << s.x << ","

            << s.y << ","

            << s.yaw << ","

            << velocity << ","

            << steer << ","

            << mode << "\n";


        if (live) {

            std::cout

                << "STATE " << now << " "

                << s.x << " "

                << s.y << " "

                << s.yaw << " "

                << velocity << " "

                << steer << " "

                << mode << std::endl;
        }
    };


    // 5. 实体轮廓与安全规划轮廓检测
    const CollisionChecker physical(
        map,
        model
    );

    const CollisionChecker safety(
        map,
        planning_model
    );


    auto finish = [&](const std::string& status) {

        stats.status = status;
        stats.sim_time = now;

        stats.goal_error = std::hypot(
            current.x - goal.x,
            current.y - goal.y
        );

        stats.yaw_error = std::abs(

            std::remainder(
                current.yaw - goal.yaw,
                6.283185307179586
            )
        );

        event(status, name);

        return stats;
    };


    publishMap();

    record(current, 0, current_steer, "IDLE");


    // =====================================
    // 6. 导航状态机主循环
    // =====================================

    for (int cycle = 0; cycle < 6; ++cycle) {

        // ---------------------------------
        // 6.1 初始规划或重新规划
        // ---------------------------------

        event(

            stats.attempts == 0

            ? "PLANNING"

            : "REPLANNING",

            name
        );

        ++stats.attempts;

        const auto plan =
            planner.plan(map, current, goal);

        stats.planning_ms += plan.time_ms;

        event(
            "PLAN_RESULT",
            hybridStatusName(plan.status)
        );


        // ---------------------------------
        // 6.2 无可行路径时安全等待
        // ---------------------------------

        if (plan.status != HybridStatus::Success) {

            if (

                corridor && inserted && !cleared &&

                (plan.status == HybridStatus::NoPath ||

                 plan.status == HybridStatus::ExpansionLimit)

            ) {

                ++stats.waits;

                event("WAITING", "corridor_blocked");


                // 等待2秒，车辆始终保持静止
                for (int i = 0; i < 20; ++i) {

                    now += 0.1;

                    assert(
                        !physical.inCollision(current)
                    );

                    record(

                        current,

                        0.0,

                        current_steer,

                        "WAITING"
                    );

                    if (live) {

                        std::this_thread::sleep_for(

                            std::chrono::milliseconds(100)
                        );
                    }
                }


                // 模拟障碍物被移除
                fillRect(
                    map, 48, 15, 51, 25, 0
                );

                cleared = true;

                event(

                    "OBSTACLE_REMOVED",

                    "corridor_reopened"
                );

                publishMap();

                continue;
            }

            return finish("PLANNING_FAILED");
        }


        // ---------------------------------
        // 6.3 保存并发布新规划路径
        // ---------------------------------

        if (plan.path.size() < 2) {

            return finish("PATH_TOO_SHORT");
        }


        if (live) {

            std::cout << "PATH";
        }

        for (const auto& p : plan.path) {

            paths

                << stats.attempts << ","

                << p.state.x << ","

                << p.state.y << ","

                << p.state.yaw << ","

                << p.direction << "\n";


            if (live) {

                std::cout

                    << " " << p.state.x

                    << " " << p.state.y

                    << " " << p.state.yaw;
            }
        }

        if (live) {
            std::cout << std::endl;
        }

        paths.flush();

        event("TRACKING", "new_path");

        const double start_time = now;

        bool stop_latched = false;

        VehicleState brake_start{};

        double brake_start_time = 0;


        // ---------------------------------
        // 6.4 运行 Pure Pursuit
        // ---------------------------------

        TrackingOptions tracking_options;

        tracking_options.initial_steer =
            current_steer;

        const AckermannTracker tracker(
            model,
            tracking_options
        );


        const auto tracking = tracker.run(

            map,

            plan.path,

            current,

            [&](

                const TrackingSample& sample,

                std::size_t first

            ) {

                now = start_time + sample.time;

                current = sample.state;

                current_steer = sample.steer;


                // 车辆运动3秒后注入动态障碍
                if (!inserted && now >= 3.0) {

                    inserted = true;

                    if (corridor) {

                        // 完全堵塞通道
                        fillRect(

                            map,

                            48, 15,

                            51, 25,

                            254
                        );

                    } else {

                        // 前方出现可绕行的障碍
                        fillRect(

                            map,

                            60, 36,

                            75, 54,

                            254
                        );
                    }

                    event(

                        "OBSTACLE_ADDED",

                        name
                    );

                    publishMap();


                    // 检查剩余路径是否失效
                    for (

                        std::size_t i = first;

                        i < plan.path.size();

                        ++i

                    ) {

                        if (

                            safety.inCollision(
                                plan.path[i].state
                            )

                        ) {

                            stop_latched = true;

                            brake_start = current;

                            brake_start_time = now;

                            event(

                                "STOPPING",

                                "path_invalidated"
                            );

                            break;
                        }
                    }
                }


                record(

                    current,

                    sample.velocity,

                    current_steer,

                    stop_latched

                    ? "STOPPING"

                    : "TRACKING"
                );


                if (live) {

                    std::this_thread::sleep_for(

                        std::chrono::milliseconds(20)
                    );
                }


                return stop_latched;
            }
        );


        // ---------------------------------
        // 6.5 处理控制执行结果
        // ---------------------------------

        const std::string status =
            tracking.status;

        if (status == "STOPPED") {

            assert(!tracking.samples.empty());

            const auto& last =
                tracking.samples.back();

            // 必须停车后才能重新规划
            assert(
                std::abs(last.velocity) < 1e-8
            );

            assert(
                !physical.inCollision(current)
            );

            ++stats.stops;

            stats.brake_time +=
                now - brake_start_time;

            stats.brake_distance += std::hypot(

                current.x - brake_start.x,

                current.y - brake_start.y
            );

            event(

                "STOPPED",

                "vehicle_stationary"
            );

            // 从当前车辆真实位姿重新规划
            continue;
        }


        if (status == "SUCCESS") {

            return finish("GOAL_REACHED");
        }


        // 预测碰撞或控制失败：
        // 不允许继续执行下一段运动
        return finish(status);
    }

    return finish("RETRY_LIMIT");
}


// =====================================
// 7. 执行场景并保存实验汇总
// =====================================

int main(int argc, char** argv) {

    std::cout << std::setprecision(12);

    const bool live =
        argc >= 2 &&
        std::string(argv[1]) == "--live";

    const fs::path root = live

        ? "results/online_navigation_live"

        : "results/online_navigation";

    fs::create_directories(root);

    std::ofstream csv(
        root / "benchmark.csv"
    );

    if (!csv) {

        throw std::runtime_error(
            "Cannot open benchmark.csv"
        );
    }

    csv << "scenario,status,attempts,replans,"
           "stops,waits,sim_time_s,"
           "planning_ms,brake_time_s,"
           "brake_displacement_m,"
           "goal_error_m,yaw_error_rad\n";


    auto run = [&](

        const std::string& name,

        bool corridor

    ) {

        const auto result = runScenario(

            name,

            corridor,

            live,

            root / name
        );


        csv

            << name << ","

            << result.status << ","

            << result.attempts << ","

            << result.attempts - 1 << ","

            << result.stops << ","

            << result.waits << ","

            << result.sim_time << ","

            << result.planning_ms << ","

            << result.brake_time << ","

            << result.brake_distance << ","

            << result.goal_error << ","

            << result.yaw_error << "\n";

        csv.flush();


        assert(
            result.status == "GOAL_REACHED"
        );

        assert(result.stops == 1);

        assert(
            result.waits == (corridor ? 1 : 0)
        );

        assert(
            result.attempts == (corridor ? 3 : 2)
        );

        assert(
            result.goal_error <= 0.30 + 1e-8
        );

        assert(
            result.yaw_error
                <= 0.1745329252 + 0.25 + 1e-8
        );

        std::cout << "[PASS] "
                  << name << std::endl;
    };


    if (!live) {

        run("dynamic_detour", false);

        run("blocked_corridor", true);

    } else {

        const std::string scenario =

            argc >= 3

            ? argv[2]

            : "dynamic_detour";

        if (scenario == "dynamic_detour") {

            run(scenario, false);

        } else if (scenario == "blocked_corridor") {

            run(scenario, true);

        } else {

            throw std::invalid_argument(
                "Unknown scenario"
            );
        }
    }

    std::cout

        << "ALL ONLINE NAVIGATION TESTS PASSED"

        << std::endl;

    return 0;
}
