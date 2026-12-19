#include <chrono>
#include <iostream>
#include <nlohmann/json.hpp>

#include "../src/core/MINCO_XY/spatial/spatial_topology.h"
#include "../src/util/data_loader.hpp"
#include "minco_xy_fixture.h"

namespace {
using namespace apa_post_processor;
using Json = nlohmann::json;

// 只向算法传入地图、几何与约束；名称留给外部报告。
Json Run(const Json& task, const Json& limits) {
    ::apa::post_processor::OptimizeRequest request;
    if (DataLoader::LoadProtoFromJsonFile(task.at("file").get<std::string>(),
                                          request) != LoadResult::SUCCESS) {
        throw std::runtime_error("请求加载失败");
    }
    const auto car = VehicleParams::FromProto(request.vehicle());
    const auto grid = GridMap::FromProto(request.environment());
    Path flat;
    auto input =
        task.contains("legs")
            ? MakeSpatialFixture(task, car.wheelbase, car.max_steer_angle, flat)
            : RecoverSpatial(Path::FromProto(request.initial_path()),
                             car.wheelbase, car.max_steer_angle);
    TopologyOptions options;
    options.prune = task.at("prune");
    options.budget = limits.at("budget");
    options.protected_shifts = task.at("protected").get<std::vector<size_t>>();
    options.minimum_lengths = task.at("minimum").get<std::vector<double>>();
    options.timing.allow_resteer = task.at("resteer");
    options.timing.parallel = limits.at("parallel");
    options.timing.forward_speed = options.timing.reverse_speed =
        limits.at("speed");
    options.timing.steer = car.max_steer_angle;
    options.timing.rate = car.max_steer_rate;
    options.timing.accel = car.max_accel;
    options.timing.decel = car.max_decel;
    options.timing.lateral = limits.at("lateral_accel");
    options.timing.shift = limits.at("shift_seconds");
    options.timing.max_dt = limits.at("max_dt");
    options.timing.max_ds = limits.at("max_ds");
    std::string gears;
    gears.reserve(input.legs.size());
    for (auto& leg : input.legs) {
        gears += leg.gear == 1 ? 'F' : 'R';
        leg.resteer = options.timing.allow_resteer;
    }
    const auto start = std::chrono::steady_clock::now();
    const auto result = SpatialPlanner(grid, car).plan(input, options);
    const double elapsed = std::chrono::duration<double, std::milli>(
                               std::chrono::steady_clock::now() - start)
                               .count();
    Json output = {{"input", gears},
                   {"initial_length", result.initial_length},
                   {"input_lengths",
                    {{"observations", result.input_lengths.observations},
                     {"polynomials", result.input_lengths.polynomials},
                     {"milliseconds", result.input_lengths.milliseconds}}},
                   {"milliseconds", elapsed},
                   {"success", result.timeline.has_value()},
                   {"selected", result.selected},
                   {"samples", result.samples}};
    constexpr std::array STATUS = {"clear", "contact", "outside", "unresolved"};
    for (const auto& row : result.candidates) {
        const auto& sweep = row.sweep;
        output["candidates"].push_back(
            {{"sources", row.sources},
             {"removed", row.removed},
             {"gears", row.gears},
             {"reason", row.rejection},
             {"loses_to", row.loses_to ? Json(*row.loses_to) : Json(nullptr)},
             {"fallback", row.fallback},
             {"cost", row.cost},
             {"length", row.length},
             {"motion", row.motion},
             {"dwell", row.dwell},
             {"milliseconds", row.milliseconds},
             {"margin", sweep.margin},
             {"sweep", STATUS.at(static_cast<size_t>(sweep.status))},
             {"worst", {sweep.leg, sweep.begin, sweep.end}}});
    }
    if (result.timeline) {
        for (const auto& motion : result.timeline->motions()) {
            output["legs"].push_back(
                {{"length", motion.geometry.length},
                 {"gear", motion.geometry.gear},
                 {"begin", motion.begin},
                 {"end", motion.end},
                 {"peak", motion.geometry.check.peak_steer}});
        }
    }
    return output;
}
}

// 逐例隔离输入错误，外部验证器要求全部任务都有输出。
int main() {
    Logger::SetConsoleOutputEnabled(false);
    const auto input = Json::parse(std::cin);
    Json output;
    for (const auto& [name, task] : input.at("jobs").items()) {
        try {
            output[name] = Run(task, input.at("limits"));
        } catch (const std::exception& error) {
            output[name] = {{"success", false}, {"message", error.what()}};
        }
    }
    std::cout << output.dump() << '\n';
}
