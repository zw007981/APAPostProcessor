#pragma once

#include <fstream>
#include <numeric>

#include "../src/core/MINCO_THETA_S/minco_theta_s_trace.h"

namespace apa_post_processor::theta_trace {
using Json = nlohmann::json;
// 已知的样本数用于预留数组空间，避免逐点扩容。
inline Json Array(std::size_t capacity) {
    auto array = Json::array();
    array.get_ref<Json::array_t&>().reserve(capacity);
    return array;
}
// 按正式八列约定导出每个快照，缺测保留为空。
inline Json Stage(const std::vector<Maneuver>& maneuvers) {
    const auto count = std::accumulate(
        maneuvers.begin(), maneuvers.end(), std::size_t{0},
        [](std::size_t total, const auto& m) { return total + m.size(); });
    auto samples = Array(count);
    auto owners = Array(count);
    auto directions = Array(maneuvers.size());
    for (const auto& maneuver : maneuvers) {
        for (const auto& point : maneuver.points) {
            owners.push_back(directions.size());
            samples.push_back(
                {point.hasT() ? Json(point.getT()) : nullptr, point.x, point.y,
                 point.theta, point.hasV() ? Json(point.getV()) : nullptr,
                 point.hasA() ? Json(point.getA()) : nullptr,
                 point.hasDelta() ? Json(point.getDelta()) : nullptr,
                 point.hasDeltaDot() ? Json(point.getDeltaDot()) : nullptr});
        }
        directions.push_back(maneuver.direction);
    }
    Json stage;
    stage["directions"] = std::move(directions);
    stage["samples"] = std::move(samples);
    stage["owners"] = std::move(owners);
    return stage;
}
// 融合前后均导出锚点，保留同向合并及弧长重锚的证据。
inline Json Estimates(
    const std::vector<MincoThetaSManeuverEstimate>& estimates) {
    auto groups = Array(estimates.size());
    for (const auto& estimate : estimates) {
        auto pieces = Array(estimate.segments.size());
        for (const auto& segment : estimate.segments) {
            pieces.push_back({segment.desired_position.x(),
                              segment.desired_position.y(), segment.theta,
                              segment.arc_length, segment.duration});
        }
        groups.push_back({{"direction", estimate.direction},
                          {"start_theta", estimate.start_theta},
                          {"start_s", estimate.start_arc_length},
                          {"anchors", pieces}});
    }
    return groups;
}
// 系数按归一化局部时间的升幂排列，原段号来自实际融合标记。
inline Json Polynomials(const Capture& trace,
                        const MincoThetaSTrajectory& curve) {
    auto pieces = Array(curve.numSegments());
    if (curve.numSegments() == 0) {
        return pieces;
    }
    double begin = 0.0;
    for (std::size_t source = 0; source < trace.original.size(); ++source) {
        if (std::binary_search(trace.removed.begin(), trace.removed.end(),
                               source)) {
            continue;
        }
        for (std::size_t j = 0; j < trace.original[source].segments.size();
             ++j) {
            const auto index = static_cast<int>(pieces.size());
            const double duration = curve.duration(index);
            std::array<double, 6> theta{};
            std::array<double, 6> arc{};
            for (int i = 0; i < 6; ++i) {
                theta[i] = curve.coeffsTheta()(i, index);
                arc[i] = curve.coeffsS()(i, index);
            }
            pieces.push_back({{"source", source},
                              {"original_piece", j},
                              {"begin", begin},
                              {"end", begin + duration},
                              {"duration", duration},
                              {"theta", theta},
                              {"s", arc}});
            begin += duration;
        }
    }
    if (static_cast<int>(pieces.size()) != curve.numSegments()) {
        throw std::logic_error("融合后分片来源缺失");
    }
    return pieces;
}
// 失败时目标与梯度属于试探点，残差属于实际返回的解。
inline Json RoundInfo(const Round& record) {
    Json info = {{"returned", record.returned},
                 {"steps", record.steps},
                 {"trials", record.trials},
                 {"budget", record.budget},
                 {"gradient", record.gradient},
                 {"threshold", record.threshold},
                 {"cost", record.cost},
                 {"terms", record.terms},
                 {"reason", record.reason},
                 {"error", record.error},
                 {"reused", record.reused},
                 {"inner_ms", record.inner_ms},
                 {"elapsed_ms", record.elapsed_ms}};
    if (record.multipliers) {
        const auto& state = *record.multipliers;
        info["lambda"] = {state.lambda_x, state.lambda_y};
        info["rho"] = state.rho;
    }
    if (record.residual) {
        info["residual"] = *record.residual;
    }
    return info;
}
// 单独写诊断文件，避免扩展正式报告或把序列化计入求解。
inline void WriteTrace(const std::string& file, const Capture& trace,
                       const Path& input) {
    const auto& config = trace.config;
    Json output;
    output["limits"] = {{"speed", config.max_velocity},
                        {"accel", config.max_acceleration},
                        {"steer", config.max_steer_angle},
                        {"rate", config.max_steer_rate},
                        {"wheelbase", config.wheelbase}};
    output["epsilon_g"] = config.epsilon_g;
    output["samples_per_piece"] = config.samples_per_segment;
    // 无时钟的几何输入按原机动段保存，不给缺失的状态补零。
    output["input"] = Array(input.numManeuvers());
    for (const auto& maneuver : input.getManeuvers()) {
        auto points = Array(maneuver.size());
        for (const auto& point : maneuver.points) {
            points.push_back({point.x, point.y, point.theta});
        }
        output["input"].push_back(std::move(points));
    }
    output["original"] = Estimates(trace.original);
    output["removed"] = trace.removed;
    output["fused"] = Estimates(trace.fused);
    output["preliminary"] = Polynomials(trace, trace.preliminary);
    output["solution"] = Polynomials(trace, trace.solution);
    output["interpolation"] = trace.interpolation;
    output["pruning"] = Array(trace.pruning.size());
    for (const auto& item : trace.pruning) {
        output["pruning"].push_back({{"class", item.classification},
                                     {"arc", item.arc_displacement},
                                     {"heading", item.heading_change}});
    }
    output["rounds"] = Array(trace.rounds.size());
    for (const auto& record : trace.rounds) {
        output["rounds"].push_back(RoundInfo(record));
    }
    if (trace.status) {
        output["solver_status"] = *trace.status;
    }
    constexpr std::array NAMES{"pre",   "sample", "melt",
                               "split", "pad",    "resample"};
    for (std::size_t i = 0; i < NAMES.size(); ++i) {
        if (!trace.stages[i].empty()) {
            output["stages"][NAMES[i]] = Stage(trace.stages[i]);
        }
    }
    std::ofstream stream(file);
    stream.exceptions(std::ios::failbit | std::ios::badbit);
    stream << output.dump() << '\n';
    stream.close();
}
}
