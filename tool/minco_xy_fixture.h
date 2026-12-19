#pragma once
#include <array>
#include <nlohmann/json.hpp>

#include "../src/core/MINCO_XY/spatial/spatial_optimizer.h"
#include "../src/util/path.h"

namespace apa_post_processor {
// 两条实验链共享显式观测与已知边界的装配，另存扁平输入用于对照。
inline SpatialProblem MakeSpatialFixture(const nlohmann::json& request,
                                         double base, double limit,
                                         Path& flat) {
    using Json = nlohmann::json;
    SpatialProblem problem{base, limit, {}};
    const auto& legs = request.at("legs");
    if (request.contains("traces")) {
        std::vector<SpatialTrace> traces;
        traces.reserve(legs.size());
        for (const auto& entry : request.at("traces")) {
            SpatialTrace trace{entry.at("gear"), {}};
            trace.samples.reserve(entry.at("samples").size());
            for (const auto& point : entry.at("samples")) {
                const auto p = point.get<std::array<double, 3>>();
                trace.samples.emplace_back(p[0], p[1], p[2]);
                flat.addPoint(Pose(p[0], p[1], p[2]));
            }
            traces.push_back(std::move(trace));
        }
        flat.finalize();
        problem = RecoverSpatial(traces, base, limit);
        if (problem.legs.size() != legs.size()) {
            throw std::invalid_argument("显式拓扑不匹配");
        }
        for (size_t i = 0; i < legs.size(); ++i) {
            auto& leg = problem.legs[i];
            leg.resteer = legs[i].value("resteer", false);
            if (legs[i].contains("arc")) {
                leg.arc_curvature = legs[i].at("arc");
            }
        }
    } else {
        problem.legs.reserve(legs.size());
        for (const auto& entry : legs) {
            const auto end = [](const Json& data) {
                const auto p = data.get<std::array<double, 4>>();
                return SpatialEnd{{p[0], p[1]}, p[2], p[3], true};
            };
            SpatialLeg leg;
            leg.gear = entry.at("gear");
            leg.start = end(entry.at("start"));
            leg.finish = end(entry.at("finish"));
            leg.widths = entry.at("widths").get<std::vector<double>>();
            leg.max_length = entry.value("max_length", leg.max_length);
            leg.points.reserve(leg.widths.size());
            for (const auto& point : entry.at("points")) {
                leg.points.emplace_back(point.at(0).get<double>(),
                                        point.at(1).get<double>());
            }
            problem.legs.push_back(std::move(leg));
        }
    }
    return problem;
}
}
