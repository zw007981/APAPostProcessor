#include <iostream>
#include <nlohmann/json.hpp>

#include "../src/core/MINCO_XY/spatial/spatial_timing.h"
#include "../src/util/data_loader.hpp"
#include "minco_xy_fixture.h"

namespace {
using namespace apa_post_processor;
using Json = nlohmann::json;

// 真实输入沿用仓库Path入口，合成输入和几何复验共享同一夹具。
SpatialProblem Input(const Json& task, double base, double limit, Path& flat) {
    if (!task.contains("file")) {
        return MakeSpatialFixture(task, base, limit, flat);
    }
    ::apa::post_processor::OptimizeRequest request;
    if (DataLoader::LoadProtoFromJsonFile(task.at("file").get<std::string>(),
                                          request) != LoadResult::SUCCESS) {
        throw std::runtime_error("真实请求加载失败");
    }
    flat = Path::FromProto(request.initial_path());
    return RecoverSpatial(flat, request.vehicle().wheelbase(),
                          request.vehicle().max_steer_angle());
}

// 每段记录连续上界的最坏区间以及对应切换节点。
Json Motion(const TimedMotion& motion, const TimingLimits& limits) {
    std::vector<std::array<double, 5>> knots;
    knots.reserve(motion.knots.size());
    double lateral = -1, rate = -1;
    Json worst;
    for (const auto& knot : motion.knots) {
        if (!knots.empty()) {
            const double speed = std::max(knot.speed, knots.back()[2]);
            const double acceleration = speed * speed * knots.back()[3];
            const double angular = speed * knots.back()[4];
            if (acceleration > lateral) {
                lateral = acceleration;
                worst["lateral"] = {knots.back()[0], knot.time, lateral,
                                    limits.lateral};
            }
            if (angular > rate) {
                rate = angular;
                worst["rate"] = {knots.back()[0], knot.time, rate, limits.rate};
            }
        }
        knots.push_back({knot.time, knot.distance, knot.speed, knot.curvature,
                         knot.gradient});
    }
    return {{"begin", motion.begin},
            {"end", motion.end},
            {"seconds", motion.end - motion.begin},
            {"gear", motion.geometry.gear},
            {"length", motion.geometry.length},
            {"worst", worst},
            {"knots", knots}};
}

// 按实际首个失败阶段返回，禁止空解进入时间规划。
Json Run(const Json& task, const Json& config) {
    const auto& vehicle = config.at("vehicle");
    const auto& limits = config.at("limits");
    TimingLimits options;
    options.forward_speed = options.reverse_speed = limits.at("speed");
    options.lateral = limits.at("lateral_accel");
    options.shift = limits.at("shift_seconds");
    options.max_dt = limits.at("max_dt");
    options.max_ds = limits.at("max_ds");
    options.rate = vehicle.at("max_steer_rate");
    options.steer = vehicle.at("max_steer_angle");
    options.accel = task.value("accel", vehicle.at("max_accel").get<double>());
    options.decel = task.value("decel", vehicle.at("max_decel").get<double>());
    options.allow_resteer = task.value("allow_resteer", false);
    options.parallel = task.value("parallel", false);
    Json result = {{"success", false}, {"stage", "input"}};
    try {
        Path flat;
        const auto problem =
            Input(task, vehicle.at("wheelbase"), options.steer, flat);
        std::string directions;
        directions.reserve(problem.legs.size());
        for (const auto& leg : problem.legs) {
            directions += leg.gear == 1 ? 'F' : 'R';
        }
        result["input"] = directions;
        std::string flat_directions;
        flat_directions.reserve(flat.numManeuvers());
        for (const auto& maneuver : flat.getManeuvers()) {
            flat_directions += maneuver.direction == Direction::FORWARD ? 'F'
                               : maneuver.direction == Direction::BACKWARD
                                   ? 'R'
                                   : '?';
        }
        result["flat"] = flat_directions;
        result["stage"] = "geometry";
        const auto geometry = SpatialOptimizer(problem).solve();
        constexpr std::array CHOICE = {"failed", "original", "optimized"};
        constexpr std::array STOP = {"gradient", "stagnation", "line_search",
                                     "budget",   "invalid",    "preserved",
                                     "fixed",    "repaired"};
        result["choice"] = CHOICE.at(static_cast<size_t>(geometry.choice));
        result["stop"] = STOP.at(static_cast<size_t>(geometry.stop));
        result["accepted"] = geometry.accepted;
        if (geometry.choice == SpatialChoice::FAILED) {
            const auto& failed = geometry.last.segments.empty()
                                     ? geometry.original
                                     : geometry.last;
            result["message"] = failed.failure;
            for (size_t i = 0; i < failed.segments.size(); ++i) {
                const auto& leg = failed.segments[i];
                const auto& check = leg.check;
                if (check.status != SpatialStatus::FEASIBLE) {
                    result["violations"].push_back(
                        {{"leg", i},
                         {"gear", leg.gear},
                         {"interval", {check.piece, check.begin, check.end}},
                         {"peak", check.peak_steer},
                         {"limit", options.steer},
                         {"min_h", check.min_h}});
                }
            }
            return result;
        }
        result["stage"] = "timing";
        const SpatialTimeline timeline(geometry, options);
        result["seconds"] = timeline.duration();
        result["stops"] = Json::array();
        for (const auto& motion : timeline.motions()) {
            result["motions"].push_back(Motion(motion, options));
        }
        for (const auto& stop : timeline.stops()) {
            result["stops"].push_back({{"begin", stop.begin},
                                       {"end", stop.end},
                                       {"seconds", stop.end - stop.begin},
                                       {"steer_begin", stop.steer_begin},
                                       {"steer_duration", stop.steer_duration},
                                       {"incoming", stop.incoming},
                                       {"outgoing", stop.outgoing}});
        }
        result["stage"] = "sampling";
        result["samples"] = timeline.samples();
        result["success"] = true;
        result["stage"] = "exported";
    } catch (const std::exception& error) {
        result["message"] = error.what();
    }
    return result;
}
}

// 每个任务单独记录失败，不因一个真实输入不可行而停止整个实验。
int main() {
    try {
        apa_post_processor::Logger::SetConsoleOutputEnabled(false);
        const auto request = Json::parse(std::cin);
        Json output;
        for (const auto& [key, task] : request.at("jobs").items()) {
            output[key] = Run(task, request);
        }
        std::cout << output.dump() << '\n';
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
