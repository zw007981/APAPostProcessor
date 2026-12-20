#include "scene_report.h"

#include <fstream>

#include "../core/MINCO_XY/spatial/spatial_topology.h"

namespace apa_post_processor {
namespace {
using Json = nlohmann::json;

// 原始挡位和输出方向独立记录，避免通过输出猜测是否发生删段。
std::string Directions(const Path& path) {
    std::string directions;
    directions.reserve(path.numManeuvers());
    for (const auto& leg : path.getManeuvers()) {
        directions += leg.direction == Direction::FORWARD    ? 'F'
                      : leg.direction == Direction::BACKWARD ? 'R'
                                                             : '?';
    }
    return directions;
}

// 逐候选导出首个拒绝阶段，停止原因不替代最终交付结论。
void SpatialEvidence(const TopologyResult& plan, Json& output) {
    constexpr std::array SWEEP = {"clear", "contact", "outside", "unresolved"};
    constexpr std::array CHOICE = {"failed", "original", "optimized"};
    constexpr std::array STOP = {"gradient", "stagnation", "line_search",
                                 "budget",   "invalid",    "preserved",
                                 "fixed",    "repaired"};
    // 扁平路径可能已丢失短腿，按实际参与求解的显式输入记录拓扑。
    output["flat"] = output.at("input");
    output["input"] = plan.candidates.front().gears;
    output["initial_length"] = plan.initial_length;
    output["selected"] = plan.selected;
    output["stage"] =
        plan.timeline ? "verified" : plan.candidates.front().stage;
    for (const auto& row : plan.candidates) {
        const auto& sweep = row.sweep;
        output["candidates"].push_back(
            {{"gears", row.gears},
             {"sources", row.sources},
             {"removed", row.removed},
             {"reason", row.rejection},
             {"fallback", row.fallback},
             {"loses_to", row.loses_to ? Json(*row.loses_to) : Json(nullptr)},
             {"cost", row.cost},
             {"length", row.length},
             {"motion", row.motion},
             {"dwell", row.dwell},
             {"sweep", SWEEP.at(static_cast<size_t>(sweep.status))},
             {"margin", sweep.margin},
             {"worst", {sweep.leg, sweep.begin, sweep.end}},
             {"stage", row.stage},
             {"accepted", row.accepted},
             {"choice", CHOICE.at(static_cast<size_t>(row.choice))},
             {"stop", row.stop ? STOP.at(static_cast<size_t>(*row.stop))
                               : "not_started"}});
    }
    if (!plan.timeline) {
        return;
    }
    output["seconds"] = plan.timeline->duration();
    output["stops"] = Json::array();
    for (const auto& stop : plan.timeline->stops()) {
        output["stops"].push_back({{"begin", stop.begin},
                                   {"end", stop.end},
                                   {"seconds", stop.end - stop.begin},
                                   {"incoming", stop.incoming},
                                   {"outgoing", stop.outgoing},
                                   {"steer_begin", stop.steer_begin},
                                   {"steer_duration", stop.steer_duration}});
    }
    for (const auto& motion : plan.timeline->motions()) {
        const auto& segment = motion.geometry;
        const auto& check = segment.check;
        Json leg = {{"gear", segment.gear},
                    {"length", segment.length},
                    {"begin", motion.begin},
                    {"end", motion.end},
                    {"seconds", motion.end - motion.begin},
                    {"min_h", check.min_h},
                    {"peak", check.peak_steer},
                    {"peak_at", {check.peak_piece, check.peak_z}},
                    {"feasible", check.status == SpatialStatus::FEASIBLE},
                    {"representation", segment.polynomial ? "quintic" : "arc"}};
        std::vector<std::array<double, 5>> knots;
        knots.reserve(motion.knots.size());
        for (const auto& node : motion.knots) {
            knots.push_back({node.time, node.distance, node.speed,
                             node.curvature, node.gradient});
        }
        leg["knots"] = std::move(knots);
        output["legs"].push_back(std::move(leg));
    }
}
}

void WriteSceneReport(const std::string& file, const PlanningScene& scene,
                      const PostProcessorResult& result, SceneTime start,
                      SceneTime loaded, SceneTime finished) {
    const auto& diagnostics = result.minco_xy_diagnostics;
    const auto& car = scene.vehicleParams();
    const auto milliseconds = [](auto interval) {
        return std::chrono::duration<double, std::milli>(interval).count();
    };
    Json output = {
        {"algorithm", scene.algorithmName()},
        {"route", result.algorithm},
        {"input", Directions(scene.initPath())},
        {"success", result.success},
        {"message", result.message},
        {"solver", diagnostics.solver_detail},
        {"gate", diagnostics.gate_detail},
        {"level", static_cast<int>(result.output_level)},
        {"length", result.final_length},
        {"maneuvers", result.final_maneuvers},
        {"effective", result.effective_config},
        {"outer_rows", scene.footprintModel().getOuterRowNum()},
        {"solve_ms", milliseconds(finished - loaded)},
        {"end_to_end_ms", milliseconds(finished - start)},
        {"stage", result.success                           ? "native"
                  : result.algorithm == "minco_xy_spatial" ? "input"
                                                           : "solver_or_gate"}};
    if (!result.effective_config.is_object()) {
        output["effective"] = {
            {"algorithm", result.algorithm},
            {"outer_row_num", scene.footprintModel().getOuterRowNum()},
            {"wheelbase", car.wheelbase},
            {"steer", car.max_steer_angle},
            {"rate", car.max_steer_rate},
            {"accel", car.max_accel},
            {"decel", car.max_decel}};
    }
    if (result.nmpc_report.is_object()) {
        output["nmpc_report"] = result.nmpc_report;
        const auto& evidence = result.nmpc_report;
        output["stage"] = evidence.value("source", "none");
        output["gate"] = evidence.value("reason", result.success ? "verified" : "rejected");
        output["solver"] = evidence.contains("sqp") ?
            evidence.at("sqp").value("solver_stop", "unknown") : "not_started";
        output["output"] = Directions(result.optimized_path);
        output["initial_length"] = scene.initPath().length();
    }
    if (result.theta_report.is_object()) {
        output["theta_report"] = result.theta_report;
        output["stage"] = result.theta_report.at("stage");
    }
    if (result.spatial_result) {
        SpatialEvidence(*result.spatial_result, output);
    }
    Json samples = Json::array();
    samples.get_ref<Json::array_t&>().reserve(
        result.optimized_trajectory.size());
    for (const auto& p : result.optimized_trajectory) {
        samples.push_back({p.hasT() ? Json(p.getT()) : nullptr, p.x, p.y,
                           p.theta, p.hasV() ? Json(p.getV()) : nullptr,
                           p.hasA() ? Json(p.getA()) : nullptr,
                           p.hasDelta() ? Json(p.getDelta()) : nullptr,
                           p.hasDeltaDot() ? Json(p.getDeltaDot()) : nullptr});
    }
    output["samples"] = std::move(samples);
    std::ofstream stream(file);
    stream.exceptions(std::ios::badbit | std::ios::failbit);
    stream << output.dump() << '\n';
    stream.close();
}
}
