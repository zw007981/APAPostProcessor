#include "theta_route.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <type_traits>

#include "../../util/reeds_shepp.h"
#include "../post_processor.h"
#include "bicycle_kinematics_extractor.h"

namespace apa_post_processor::theta_route {
namespace {
using Clock = std::chrono::steady_clock;

// 配置读写复用同一字段表，报告与解析器不能静默脱节。
template <class TOptions, class TVisit>
void Fields(TOptions& o, TVisit visit) {
    visit("enabled", o.enabled);
    visit("resteer", o.resteer);
    visit("parallel", o.parallel);
    visit("shift", o.shift);
    visit("step", o.step);
    visit("spacing", o.spacing);
    visit("piece", o.piece);
    visit("minimum", o.minimum);
    visit("intervals", o.intervals);
    visit("iterations", o.iterations);
    visit("smooth", o.smooth);
    visit("seam", o.seam);
    visit("margin", o.margin);
    visit("penalty", o.penalty);
    visit("continuation", o.continuation);
    visit("taper", o.taper);
    visit("fusion", o.fusion);
    visit("fusion_length", o.fusion_length);
    visit("saving", o.saving);
    visit("shortcuts", o.shortcuts);
    visit("shortcut_ratio", o.shortcut_ratio);
    visit("batch", o.batch);
    visit("prune", o.prune);
    visit("prune_length", o.prune_length);
    visit("retries", o.retries);
}

// 防止用非法步长规避原始硬门，限制单次资源消耗。
void Validate(const DeliveryOptions& o) {
    if (!(o.saving >= 0 && o.saving <= 500 && o.fusion_length >= 0 &&
          o.fusion_length <= 20 && o.shift >= 0.001 && o.shift <= 30 &&
          o.step >= 0.005 && o.step <= 0.1 && o.spacing >= 0.005 &&
          o.spacing <= 0.05 && o.piece >= 0.1 && o.piece <= 20 &&
          o.minimum >= 2 && o.minimum <= 32 && o.intervals >= 1 &&
          o.intervals <= 64 && o.iterations > 0 && o.iterations <= 500 &&
          o.smooth >= 0 && o.smooth <= 100 && o.seam >= 0 && o.seam <= 100 &&
          o.margin >= 0 && o.margin <= 1 && o.penalty >= 1 &&
          o.penalty <= 1e8 && o.taper >= 0 && o.taper <= 1 &&
          o.prune_length >= 0 && o.prune_length <= 20 && o.retries >= 0 &&
          o.retries <= 20 && o.shortcut_ratio >= 0.5 &&
          o.shortcut_ratio <= 1)) {
        throw std::invalid_argument("非法时间轨迹配置");
    }
}

// 仅构造初值，不从伪原地旋转或无效方向推导纵向运动。
Topology Original(const Path& input) {
    Topology topology;
    topology.reserve(input.numManeuvers());
    for (const auto& run : input.getManeuvers()) {
        if (run.points.size() < 2 || (run.direction != Direction::FORWARD &&
                                      run.direction != Direction::BACKWARD)) {
            throw std::domain_error("pivot_or_unknown");
        }
        topology.push_back(
            {std::vector<Pose>(run.points.begin(), run.points.end()),
             run.direction == Direction::FORWARD ? 1 : -1,
             {static_cast<int>(topology.size())}});
    }
    return topology;
}

// 只移除明确选择的内部段。不连续的参考仅用于初值，后续全部重新求解。
Topology Remove(const Topology& original, const std::vector<bool>& removed) {
    Topology topology;
    topology.reserve(original.size());
    for (size_t i = 0; i < original.size(); ++i) {
        if (i && i + 1 < original.size() && removed[i]) {
            continue;
        }
        const auto& seed = original[i];
        if (topology.empty() || topology.back().sign != seed.sign) {
            topology.push_back(seed);
            continue;
        }
        auto& last = topology.back();
        last.sources.reserve(last.sources.size() + seed.sources.size());
        last.sources.insert(last.sources.end(), seed.sources.begin(),
                            seed.sources.end());
        last.points.reserve(last.points.size() + seed.points.size());
        last.points.insert(last.points.end(), seed.points.begin(),
                           seed.points.end());
    }
    return topology;
}

// 几何短接只提供初值，不向任何既有路线请求优化结果。
Topology Shortcut(const Context& ctx, const Topology& original) {
    const double radius =
        ctx.config.wheelbase / (std::tan(ctx.config.max_steer_angle) *
                                ctx.config.delivery.shortcut_ratio);
    Topology best;
    double saving = 0, length = 0;
    for (size_t i = 0; i < original.size(); ++i) {
        length += ctx.input.getManeuvers()[i].length();
        const auto rs = ComputeShortestReedsShepp(
            ctx.input.front(), original[i].points.back(), radius,
            original.front().sign > 0);
        if (!rs.valid || length - rs.arcLength(radius) <=
                             saving + ctx.config.delivery.saving) {
            continue;
        }
        const auto points =
            SampleReedsShepp(rs, ctx.input.front(), radius, 0.15);
        if (points.size() < 2 ||
            (i + 1 == original.size() &&
             points.back().forward != (original.back().sign > 0))) {
            continue;
        }
        // 初值允许小量碰撞以便联合求解修复，严重穿障不值得启动。
        const auto blocked = [&](const auto& point) {
            const auto& pose = point.pose;
            const double cosine = std::cos(pose.theta),
                         sine = std::sin(pose.theta);
            for (const auto& offset : ctx.offsets) {
                const double x =
                    pose.x + cosine * offset.x() - sine * offset.y();
                const double y =
                    pose.y + sine * offset.x() + cosine * offset.y();
                if (ctx.field.getDist(x, y) <
                    ctx.model.getOuterRadius() - 0.25) {
                    return true;
                }
            }
            return false;
        };
        if (std::any_of(points.begin(), points.end(), blocked)) {
            continue;
        }
        Topology topology;
        topology.reserve(original.size() + 5);
        for (size_t j = 1; j < points.size(); ++j) {
            const int sign = points[j].forward ? 1 : -1;
            if (topology.empty() || topology.back().sign != sign) {
                topology.emplace_back();
                auto& seed = topology.back();
                seed.sign = sign;
                seed.points.reserve(points.size());
                seed.points.push_back(points[j - 1].pose);
            }
            topology.back().points.push_back(points[j].pose);
        }
        topology.insert(topology.end(), original.begin() + i + 1,
                        original.end());
        saving = length - rs.arcLength(radius);
        best = Remove(topology, std::vector<bool>(topology.size(), false));
    }
    return best;
}

// 拓扑日志保留方向和原段映射，避免把候选标签当成交付换向。
Json Describe(const Topology& topology) {
    Json description = Json::array();
    for (const auto& seed : topology) {
        description.push_back({{"sign", seed.sign}, {"sources", seed.sources}});
    }
    return description;
}

double Elapsed(Clock::time_point start) {
    return std::chrono::duration<double, std::milli>(Clock::now() - start)
        .count();
}
}

void LoadOptions(const Json& fields, DeliveryOptions& options) {
    auto copy = options;
    size_t found = 0;
    Fields(copy, [&](const auto& key, auto& value) {
        if (!fields.contains(key)) {
            return;
        }
        ++found;
        const auto& input = fields.at(key);
        using Value = std::decay_t<decltype(value)>;
        if ((std::is_same_v<Value, bool> && !input.is_boolean()) ||
            (std::is_same_v<Value, int> &&
             (!input.is_number_integer() ||
              std::abs(input.template get<double>()) > 1e6)) ||
            (std::is_same_v<Value, double> && !input.is_number())) {
            throw std::invalid_argument(std::string("非法字段类型 ") + key);
        }
        input.get_to(value);
    });
    if (!fields.is_object() || found != fields.size()) {
        throw std::invalid_argument("未知时间轨迹配置");
    }
    Validate(copy);
    options = copy;
}

PostProcessorResult Plan(const Path& input, const VehicleParams& car,
                         const VehicleFootprintModel& model,
                         const ESDFMap& field,
                         const MincoThetaSConfig& config) {
    const auto begin = Clock::now();
    PostProcessorResult result;
    result.algorithm = "minco_theta_s";
    const auto& o = config.delivery;
    auto& report = result.theta_report;
    report = {{"stage", "input"}, {"attempts", Json::array()}};
    auto& attempts = report["attempts"];
    result.effective_config = {
        {"algorithm", result.algorithm},
        {"outer_row_num", model.getOuterRowNum()},
        {"speed", config.max_velocity},
        {"wheelbase", config.wheelbase},
        {"accel", config.max_acceleration},
        {"steer", config.max_steer_angle},
        {"rate", config.max_steer_rate},
        {"length", car.length},
        {"width", car.width},
        {"rear_overhang", car.rear_overhang},
        {"resolution", field.getResolution()},
        {"fuse_heading", config.fuse_heading_threshold},
        {"terminal_m", std::min(config.terminal_position_tolerance, 0.05)},
        {"terminal_deg", std::min(config.terminal_heading_tolerance_deg, 1.5)},
        {"outer_depth", 0.02}};
    Fields(o, [&](const auto& name, const auto& value) {
        result.effective_config["delivery"][name] = value;
    });
    double solve = 0, post = 0;
    try {
        Validate(o);
        const BicycleKinematicsExtractor validated(config);
        if (input.empty() || input.numManeuvers() > 40 ||
            !(input.length() <= 500) ||
            !(car.length > 0 && car.width > 0 && car.rear_overhang >= 0 &&
              car.rear_overhang < car.length &&
              config.max_steer_angle < PI / 2 - 1e-6 &&
              config.max_velocity <= 2)) {
            throw std::invalid_argument("invalid_input");
        }
        Context ctx{input,
                    car,
                    model,
                    field,
                    config,
                    vehicle_circle_geometry::ExtractLocalCircleCenters(
                        model, CircleType::OUTER),
                    {}};
        const auto origin = field.getOrigin();
        ctx.cells.reserve(field.size());
        for (int row = 1; row + 1 < field.getHeight(); ++row) {
            for (int col = 1; col + 1 < field.getWidth(); ++col) {
                if (field.isOccupiedCell(row, col)) {
                    ctx.cells.emplace_back(
                        origin.x + col * field.getResolution(),
                        origin.y + row * field.getResolution());
                }
            }
        }
        const auto original = Original(input);
        report["original"] = Describe(original);
        report["stage"] = "solver";
        double best = std::numeric_limits<double>::infinity();
        const auto attempt = [&](const Topology& topology,
                                 const std::string& name) {
            Json row = {{"source", name},
                        {"topology", Describe(topology)},
                        {"stage", "solver"}};
            const auto start = Clock::now();
            auto solved = start;
            try {
                auto solution = Optimize(ctx, topology);
                solved = Clock::now();
                row.update(solution.log);
                row["stage"] = "delivery";
                row["terminal_ok"] = nullptr;
                auto candidate = Deliver(ctx, solution, row);
                const double length = candidate.path.length();
                const double time = candidate.trajectory.duration();
                const double score = 3 * topology.size() + length + 0.35 * time;
                row.update(Json{
                    {"stage", "verified"}, {"length", length}, {"time", time}});
                if (score < best) {
                    result.optimized_trajectory =
                        std::move(candidate.trajectory);
                    result.optimized_path = std::move(candidate.path);
                    report["selected"] = attempts.size();
                    report["trajectory"] = std::move(candidate.evidence);
                    best = score;
                }
            } catch (const std::exception& error) {
                row["failure"] = error.what();
                if (solved == start) {
                    solved = Clock::now();
                }
            }
            const double elapsed =
                std::chrono::duration<double, std::milli>(solved - start)
                    .count();
            solve += elapsed;
            post += Elapsed(solved);
            row["solve_ms"] = elapsed;
            row["total_ms"] = Elapsed(start);
            attempts.push_back(std::move(row));
        };
        attempt(original, "original");
        if (o.fusion) {
            std::vector<bool> removed(original.size(), false);
            for (size_t i = 1; i + 1 < original.size(); ++i) {
                const auto& run = input.getManeuvers()[i];
                removed[i] =
                    run.length() < o.fusion_length &&
                    std::abs(std::remainder(
                        run.points.back().theta - run.points.front().theta,
                        2 * PI)) < config.fuse_heading_threshold;
            }
            const auto fused = Remove(original, removed);
            if (fused.size() < original.size()) {
                attempt(fused, "fusion");
            }
        }
        if (o.shortcuts) {
            const auto shortcut = Shortcut(ctx, original);
            if (!shortcut.empty()) {
                attempt(shortcut, "rs");
            }
        }
        if (o.prune && report.contains("selected")) {
            int remaining = o.retries;
            while (remaining > 0) {
                const auto parent = report["selected"];
                const auto current = Original(result.optimized_path);
                const auto& runs =
                    std::as_const(result.optimized_path).getManeuvers();
                std::vector<std::pair<double, size_t>> order;
                order.reserve(runs.size());
                for (size_t i = 1; i + 1 < runs.size(); ++i) {
                    const auto& run = runs[i];
                    const double turn = std::abs(std::remainder(
                        run.points.back().theta - run.points.front().theta,
                        2 * PI));
                    if (run.length() < o.prune_length && turn < 0.35) {
                        order.emplace_back(run.length(), i);
                    }
                }
                std::sort(order.begin(), order.end());
                // 多个接近下界的短行程通常成串出现，联合消除只需重解一次。
                if (o.batch && order.size() > 1) {
                    std::vector<bool> removed(current.size(), false);
                    std::vector<size_t> indices;
                    indices.reserve(order.size());
                    for (const auto& [length, index] : order) {
                        if (length <=
                            std::max(0.12, order.front().first * 1.3)) {
                            removed[index] = true;
                            indices.push_back(index);
                        }
                    }
                    if (indices.size() > 1) {
                        attempt(Remove(current, removed), "batch");
                        attempts.back()["parent"] = parent;
                        attempts.back()["removed"] = indices;
                        if (--remaining == 0 || parent != report["selected"]) {
                            continue;
                        }
                    }
                }
                for (const auto& entry : order) {
                    std::vector<bool> removed(current.size(), false);
                    removed[entry.second] = true;
                    attempt(Remove(current, removed), "reconnect");
                    attempts.back()["parent"] = parent;
                    attempts.back()["removed"] = entry.second;
                    if (--remaining == 0 || parent != report["selected"]) {
                        break;
                    }
                }
                if (parent == report["selected"]) {
                    break;
                }
            }
        }
        result.success = !result.optimized_trajectory.empty();
        if (result.success) {
            result.output_level = OutputLevel::kFullSuccess;
            result.final_maneuvers =
                static_cast<int>(result.optimized_path.numManeuvers());
            result.final_length = result.optimized_path.length();
            result.used_retry = report["selected"] != 0;
            result.message = "verified";
            report["stage"] = "verified";
        } else {
            result.message = attempts.front().at("failure").get<std::string>();
            report["stage"] = attempts.front().at("stage");
        }
    } catch (const std::exception& error) {
        result.optimized_trajectory = {};
        result.optimized_path = {};
        result.success = false;
        result.message = error.what();
    }
    report["optimize_ms"] = solve;
    report["post_ms"] = post;
    result.total_time_ms = Elapsed(begin);
    return result;
}
}
