#pragma once

#include <LBFGS.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "minco_theta_s_maneuver_melter.h"
#include "minco_theta_s_solver.h"

namespace apa_post_processor::theta_trace {
// 每次内层调用独立计数。异常出口保留最后一次成功求值的信息。
struct Round {
    // 初值已最优时库仍返回1，故与实际步数分列。
    int returned = 0;
    // 已接受的搜索步数。
    int steps = 0;
    // 线搜索目标试探数，不含初值及外层复算。
    int trials = 0;
    // 实际迭代预算。
    int budget = 0;
    // 末次目标值与梯度，无法求值时导出null。
    double cost = std::numeric_limits<double>::quiet_NaN();
    // 末梯度二范数。
    double gradient = std::numeric_limits<double>::quiet_NaN();
    // 绝对与相对阈值的较大者。
    double threshold = std::numeric_limits<double>::quiet_NaN();
    // 按跃度、时间、物理、平衡、换向、跟踪、避障、终端排列。
    std::array<double, 8> terms{};
    // 停止条件，目标函数异常优先于线搜索异常。
    std::string reason = "numerical";
    // 记录原始异常，调用方仍按原语义处理。
    std::string error;
    // 本轮是否在失败后沿用上一轮或预处理的解。
    bool reused = false;
    // 本轮使用的乘子与罚权，预处理没有外层。
    std::optional<MincoThetaSMultiplierState> multipliers;
    // 实际输出解相对目标的残差，单位m、m、度。
    std::optional<std::array<double, 3>> residual;
    // 内层计时起点。
    std::chrono::steady_clock::time_point start =
        std::chrono::steady_clock::now();
    // 内层包含线搜索的耗时。
    double inner_ms = 0.0;
    // 加上外层重建与终点复核的耗时。
    double elapsed_ms = 0.0;
    // 记录输出解的平移和航向误差，不能用失败试探值代替。
    void finish(const Eigen::Vector2d& violation, double heading_deg);
};
// 仅实验求值器计时，原始轨迹记录格式保持不变。
struct Profile {
    // 两阶段分别统计真实求值和外层复算。
    int calls = 0;
    // 变量解包、块分解及双右端求解。
    std::chrono::steady_clock::duration build{};
    // 解析采样及位置积分。
    std::chrono::steady_clock::duration sample{};
    // 外圆和地图求值。
    std::chrono::steady_clock::duration field{};
    // 物理罚、转置积分及系数伴随。
    std::chrono::steady_clock::duration reverse{};
    // 从解包至梯度产出。
    std::chrono::steady_clock::duration total{};
};
// 单次同步场景调用拥有全部快照，线程间不共享状态。
class Capture {
   public:
    // 当前线程同一时刻仅允许一个观察者。
    Capture();
    // 离开作用域时恢复无诊断状态。
    ~Capture();
    // 观察者地址稳定，禁止复制。
    Capture(const Capture&) = delete;
    // 禁止赋值覆盖当前记录。
    Capture& operator=(const Capture&) = delete;
    // 融合前每个机动段的锚点。
    std::vector<MincoThetaSManeuverEstimate> original;
    // 被融合移除的原机动段编号。
    std::vector<std::size_t> removed;
    // 实际进入预处理的分片。
    std::vector<MincoThetaSManeuverEstimate> fused;
    // 派生物理限制与采样参数。
    MincoThetaSConfig config;
    // 预处理的解析解。
    MincoThetaSTrajectory preliminary;
    // 主求解的解析解。
    MincoThetaSTrajectory solution;
    // 主求解退出状态，未执行时为空。
    std::optional<MincoThetaSSolverStatus> status;
    // 顺序为预处理、主解、修剪、重切、改写、重采样。
    std::array<std::vector<Maneuver>, 6> stages;
    // 修剪判据与结果。
    std::vector<MincoThetaSManeuverMeltInfo> pruning;
    // 每段每个插值点的左端局部编号和实际插值系数。
    std::vector<std::vector<std::pair<std::size_t, double>>> interpolation;
    // 首项为预处理，后续每项对应一轮主求解。
    std::vector<Round> rounds;
    // 预处理和主求解的离线分项计时。
    std::array<Profile, 2> profiles{};
};
// 按值复制可选引用，关闭时不构造记录器或分配轨迹。
std::optional<std::reference_wrapper<Capture>> Active();
// 通过库的线搜索模板参数计数，仍原样执行原回溯算法。
template <class TScalar>
struct CountingSearch {
    // 传递原求值函数及搜索参数，只有正常返回才算接受一步。
    template <class TObjective, class... TArgs>
    static void LineSearch(TObjective& objective, TArgs&&... args) {
        auto& record = Active()->get().rounds.back();
        record.reason = "line_search";
        LBFGSpp::LineSearchBacktracking<TScalar>::LineSearch(
            objective, std::forward<TArgs>(args)...);
        ++record.steps;
    }
};
// 给定参数、原目标和原位更新的变量与代价，返回库的原始计数。
template <class TObjective>
int Minimize(const LBFGSpp::LBFGSParam<double>& param, TObjective& objective,
             Eigen::VectorXd& x, double& cost,
             const std::optional<MincoThetaSMultiplierState>& multipliers =
                 std::nullopt) {
    const auto capture = Active();
    if (!capture) {
        LBFGSpp::LBFGSSolver<double, LBFGSpp::LineSearchBacktracking> solver(
            param);
        return solver.minimize(objective, x, cost);
    }
    auto& record = capture->get().rounds.emplace_back();
    record.budget = param.max_iterations;
    record.multipliers = multipliers;
    bool initial = true;
    // 异常可能来自搜索本身，也可能来自候选点的数值计算。
    auto observed = [&](const Eigen::VectorXd& vars, Eigen::VectorXd& grad) {
        if (!initial) {
            ++record.trials;
        }
        initial = false;
        record.reason = "numerical";
        record.cost = objective(vars, grad);
        record.gradient = grad.norm();
        record.threshold =
            std::max(param.epsilon, param.epsilon_rel * vars.norm());
        if (std::isfinite(record.cost) && std::isfinite(record.gradient) &&
            std::isfinite(record.threshold)) {
            record.reason = "line_search";
        }
        return record.cost;
    };
    const auto finish = [&]() {
        record.inner_ms = std::chrono::duration<double, std::milli>(
                              std::chrono::steady_clock::now() - record.start)
                              .count();
        record.elapsed_ms = record.inner_ms;
    };
    try {
        LBFGSpp::LBFGSSolver<double, CountingSearch> solver(param);
        record.returned = solver.minimize(observed, x, cost);
        record.gradient = solver.final_grad_norm();
        if (record.reason == "numerical") {
            record.error = "目标、梯度或阈值非有限";
        } else {
            // 当前参数past为零，库先判梯度，再判预算。
            record.reason =
                record.gradient <= record.threshold ? "gradient" : "budget";
        }
        finish();
        return record.returned;
    } catch (const std::exception& error) {
        finish();
        record.error = error.what();
        throw;
    }
}
}
