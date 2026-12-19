#include <array>
#include <iostream>
#include <nlohmann/json.hpp>

#include "../src/core/MINCO_XY/spatial/spatial_optimizer.h"
#include "../src/util/data_loader.hpp"
#include "../src/util/path.h"
#include "minco_xy_fixture.h"

namespace {
using namespace apa_post_processor;
using Json = nlohmann::json;

// 原始角和观测单独导出，保留优化前的缺测和超限。
Json Observations(const SpatialProblem& problem) {
    Json output = Json::array();
    for (const auto& leg : problem.legs) {
        std::vector<std::array<double, 3>> samples;
        samples.reserve(leg.observations.size());
        for (const auto& p : leg.observations) {
            samples.push_back({p.x(), p.y(), p.z()});
        }
        output.push_back(
            {{"gear", leg.gear},
             {"resteer", leg.resteer},
             {"in", leg.start.steer ? Json(*leg.start.steer) : Json(nullptr)},
             {"out",
              leg.finish.steer ? Json(*leg.finish.steer) : Json(nullptr)},
             {"samples", samples}});
    }
    return output;
}

// 输出实际系数、区间和弧长反演值，失败点不生成交付采样。
Json Candidate(const SpatialCandidate& candidate, bool sample) {
    Json legs = Json::array();
    for (const auto& segment : candidate.segments) {
        const auto& check = segment.check;
        constexpr std::array STATUS = {"feasible", "singular", "excess",
                                       "unresolved"};
        Json item = {{"gear", segment.gear},
                     {"length", segment.length},
                     {"status", STATUS.at(static_cast<size_t>(check.status))},
                     {"min_h", check.min_h},
                     {"peak", check.peak_curvature},
                     {"excess", check.excess},
                     {"interval", {check.piece, check.begin, check.end}},
                     {"peak_at", {check.peak_piece, check.peak_z}},
                     {"start",
                      {segment.start.position.x(), segment.start.position.y(),
                       segment.start.heading, segment.start.curvature}},
                     {"finish",
                      {segment.finish.position.x(), segment.finish.position.y(),
                       segment.finish.heading, segment.finish.curvature}}};
        if (segment.polynomial) {
            for (const auto& piece : segment.polynomial->pieces()) {
                std::array<std::array<double, 2>, 6> rows{};
                for (int j = 0; j < 6; ++j) {
                    rows[j] = {piece.coefficients(j, 0),
                               piece.coefficients(j, 1)};
                }
                item["pieces"].push_back(
                    {{"coefficients", rows}, {"width", piece.width}});
            }
        } else {
            item["arc"] = segment.start.curvature;
        }
        if (sample) {
            std::vector<std::array<double, 7>> samples;
            samples.reserve(101);
            for (int i = 0; i <= 100; ++i) {
                const auto state =
                    segment.atLength(segment.length * (i / 100.));
                samples.push_back({state.length, state.position.x(),
                                   state.position.y(), state.heading,
                                   state.curvature, state.steer,
                                   state.steer_gradient});
            }
            item["samples"] = std::move(samples);
        }
        legs.push_back(std::move(item));
    }
    return {{"cost", candidate.cost},
            {"feasible", candidate.feasible},
            {"failure", candidate.failure},
            {"legs", legs}};
}

// 两种输入分别验证观测恢复和已知边界的受扰问题。
Json Solve(const Json& request, double base, double limit) {
    Json output;
    Path flat;
    const auto problem = MakeSpatialFixture(request, base, limit, flat);
    if (request.contains("traces")) {
        output["flat"] = Observations(RecoverSpatial(flat, base, limit));
    }
    output["observed"] = Observations(problem);
    SpatialOptions options;
    options.move_junctions = request.value("move", true);
    options.iterations = request.value("iterations", options.iterations);
    options.trials = request.value("trials", options.trials);
    options.armijo = request.value("armijo", options.armijo);
    const auto result = SpatialOptimizer(problem, options).solve();
    constexpr std::array CHOICES = {"failed", "original", "optimized"};
    constexpr std::array STOPS = {"gradient", "stagnation", "line_search",
                                  "budget",   "invalid",    "preserved",
                                  "fixed",    "repaired"};
    output["choice"] = CHOICES.at(static_cast<size_t>(result.choice));
    output["stop"] = STOPS.at(static_cast<size_t>(result.stop));
    output["accepted"] = result.accepted;
    output["rejected_cost"] = result.rejected_cost;
    output["original"] = Candidate(result.original, false);
    output["last"] = Candidate(result.last, false);
    output["selected"] = Candidate(result.selected, true);
    return output;
}
}

// 从标准输入读取实验问题，真实数据只导出单侧几何观测。
int main() {
    try {
        using namespace apa_post_processor;
        Logger::SetConsoleOutputEnabled(false);
        const auto input = Json::parse(std::cin);
        Json output;
        for (const auto& [key, request] : input.at("jobs").items()) {
            output["jobs"][key] =
                Solve(request, input.at("base"), input.at("limit"));
        }
        for (const auto& [key, file] : input.at("datasets").items()) {
            ::apa::post_processor::OptimizeRequest request;
            if (DataLoader::LoadProtoFromJsonFile(
                    file.get<std::string>(), request) != LoadResult::SUCCESS) {
                throw std::runtime_error("数据加载失败 " + key);
            }
            const auto& vehicle = request.vehicle();
            const auto path = Path::FromProto(request.initial_path());
            output["datasets"][key] = Observations(RecoverSpatial(
                path, vehicle.wheelbase(), vehicle.max_steer_angle()));
        }
        std::cout << output.dump() << '\n';
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
