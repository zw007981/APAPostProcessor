#pragma once

#include <nlohmann/json.hpp>

#include "../../util/trajectory.h"
#include "nmpc_solver.h"

namespace apa_post_processor::nmpc_delivery {
// 固定请求与环境，在所有候选之间共享，禁止改写首末目标。
struct Context {
    // 上游原始路径。
    const Path& request;
    // 车辆几何与动力学限值。
    const VehicleParams& vehicle;
    // 当前场景实际使用的圆形分解。
    const VehicleFootprintModel& footprint;
    // 距离场和原始占据格。
    const ESDFMap& map;
    // 求解、停车及执行能力配置。
    const NMPCConfig& config;
};

// 两种视图只由同一次验收通过的状态序列生成。
struct Selection {
    // 有向几何，方向段共享一个端点。
    Path path;
    // 严格递增，换挡点只保留一次。
    Trajectory trajectory;
    // 选中来源、验收结论与失败候选的独立证据。
    nlohmann::json report;
    // 直接交付收敛的求解结果。
    bool full = false;
    // 交付的是预处理参考。
    bool fallback = false;
};

// 用同一时间轴和方向标签复查七维求解结果与原始参考。
Selection Select(const Context& context, const NmpcSolver::Result& solver,
                 const Trajectory& reference,
                 const std::vector<int>& directions);
}
