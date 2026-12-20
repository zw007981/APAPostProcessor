#pragma once

#include <charconv>
#include <string_view>

#include "../src/core/MINCO_THETA_S/theta_quadrature.h"
#include "../src/scene/minco_theta_s_planning_scene.h"
#include "minco_theta_s_export.h"

namespace apa_post_processor::theta_trace {
// 通过只读派生访问基线实际使用的求值点。
class BaselineProbe : public MincoThetaSSolver {
   public:
    // 沿用生产配置校验。
    using MincoThetaSSolver::MincoThetaSSolver;
    // 暴露旧避障网格，禁止以修正后的积分替换其观测值。
    using MincoThetaSSolver::computeSimpsonNodeData;
};

// 只有离线导出入口显式请求时启用。两阶段使用同一密度。
inline void ConfigureModel(PlanningScene& scene, std::string_view mode,
                           std::string_view density) {
    auto& c =
        dynamic_cast<MincoThetaSPlanningScene&>(scene).mincoThetaSConfig();
    if (mode == "shared") {
        c.discretization = ThetaDiscretization::SHARED;
    } else if (mode == "paired") {
        c.discretization = ThetaDiscretization::PAIRED;
    } else if (mode == "exact") {
        c.discretization = ThetaDiscretization::EXACT;
    } else if (mode != "baseline") {
        throw std::invalid_argument("未知离散模型");
    }
    int n = 0;
    const auto parsed =
        std::from_chars(density.data(), density.data() + density.size(), n);
    if (parsed.ec != std::errc{} ||
        parsed.ptr != density.data() + density.size() || n < 4 || n > 1024 ||
        n % 4) {
        throw std::invalid_argument("实验密度须为4至1024之间的4的倍数");
    }
    c.pre_simpson_subintervals = n;
    c.solver_simpson_subintervals = n;
}

// 在原始记录之外单独导出计时及最终解的避障网格。
inline void WriteModelReport(const std::string& file, const Capture& trace,
                             const Path& path, const std::string& mode) {
    Json output;
    const auto& curve = trace.solution;
    const auto& config = trace.config;
    const int n = config.solver_simpson_subintervals;
    const Eigen::Vector2d start(path.front().x, path.front().y);
    output["mode"] = mode;
    output["intervals"] = n;
    output["positions"] = Array(curve.numSegments() * (n + 1));
    if (curve.numSegments() > 0 &&
        config.discretization == ThetaDiscretization::BASELINE) {
        const auto grid =
            BaselineProbe(config).computeSimpsonNodeData(curve, start);
        for (const auto& p : grid.node_positions) {
            output["positions"].push_back({p.x(), p.y()});
        }
    } else if (curve.numSegments() > 0) {
        const theta_model::Grid grid(
            curve, start, n,
            config.discretization == ThetaDiscretization::SHARED);
        for (const auto& node : grid.nodes()) {
            output["positions"].push_back(
                {node.position.x(), node.position.y()});
        }
    }
    const auto micros = [](auto duration) {
        return std::chrono::duration<double, std::micro>(duration).count();
    };
    output["profile_us"] = Array(2);
    for (const auto& data : trace.profiles) {
        output["profile_us"].push_back({{"calls", data.calls},
                                        {"build", micros(data.build)},
                                        {"sample", micros(data.sample)},
                                        {"field", micros(data.field)},
                                        {"reverse", micros(data.reverse)},
                                        {"total", micros(data.total)}});
    }
    std::ofstream stream(file);
    stream.exceptions(std::ios::badbit | std::ios::failbit);
    stream << output.dump() << '\n';
    stream.close();
}
}
