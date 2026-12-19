#pragma once

#include <Eigen/Core>
#include <optional>
#include <string>
#include <vector>

#include "../../spatial/esdf_map.h"
#include "../../vehicle/vehicle_footprint_model.h"
#include "minco_xy_config.h"
#include "minco_xy_esdf_penalty.h"
#include "minco_xy_feasibility_penalty.h"
#include "minco_xy_maneuver_segmenter.h"
#include "minco_xy_trajectory.h"

namespace apa_post_processor {
// 求解器终止状态：失败路径一律显式上报，且不输出任何轨迹
enum class MincoXySolverStatus {
    // L-BFGS 在迭代预算内满足收敛判据
    CONVERGED,
    // 达到迭代上限仍未收敛（未收敛即失败，不返回末次迭代轨迹）
    MAX_ITERATIONS,
    // 初值被求值守卫拒绝（约束点零速/非有限值导致目标函数无定义）
    INVALID_START_POINT,
    // 优化器抛出异常（线搜索步长退化、回退次数用尽等）
    OPTIMIZER_FAILED,
    // 由最终决策变量重建轨迹失败（K(T) 奇异等极端数值情况）
    TRAJECTORY_BUILD_FAILED,
};
// 目标函数代价分解：总目标与其四个组成项。求解成功时是最终解的分项
// 诊断，失败时是最后一次有效求值的分项诊断（失败归因的输入）
struct MincoXyCostBreakdown {
    // 总目标 W（分项之和）
    double total{0.0};
    // jerk 能量闭式积分之和
    double jerk_energy{0.0};
    // 时间正则 w_T·T_s
    double time_regularization{0.0};
    // 五类可行性约束的 L1 罚梯形积分之和
    double feasibility_penalty{0.0};
    // ESDF 双标准罚梯形积分之和
    double esdf_penalty{0.0};
};
// 候选点被拒绝时的定位信息（守卫或上游异常的定位结果）
struct MincoXyRejectionLocation {
    // 拒绝原因（上游异常文本、零速/非有限判定），空字符串表示未被拒绝
    std::string reason;
    // 命中节点所在 maneuver 下标（无定位信息时为 -1）
    int maneuver_index{-1};
    // 命中节点所在片下标（无定位信息时为 -1）
    int piece_index{-1};
    // 命中节点的片内归一化时刻 τ∈[0,1]
    double tau_norm{0.0};
    // 命中节点的速率 ‖σ̇‖ (m/s)
    double speed{0.0};
};
// 单次目标函数求值记录：L-BFGS 的试探点与被接受点都在其中（以 rejected
// 区分）。因为优化器不暴露逐迭代回调，逐轮代价分解只能按"逐次求值 +
// 接受语义"回溯（回溯线搜索下被接受点的代价严格递减）
struct MincoXyEvaluationRecord {
    // 求值序号（0 基，按调用顺序递增）
    int evaluation_index{0};
    // 该次求值的代价分解（被拒绝时各项为零）
    MincoXyCostBreakdown breakdown;
    // 该次求值是否被守卫拒绝（代价为 NaN，线搜索按步长收缩处理）
    bool rejected{false};
    // 拒绝定位（未拒绝时 reason 为空）
    MincoXyRejectionLocation rejection;
};
// 单类约束或罚项的最大违反定位
struct MincoXyViolationLocation {
    // 全部采样节点上的最大约束值（≤0 表示该类约束全部满足）
    double max_violation{0.0};
    // 取到最大值的 maneuver 下标（无采样节点时为 -1）
    int maneuver_index{-1};
    // 取到最大值的片下标
    int piece_index{-1};
    // 取到最大值的片内归一化时刻 τ∈[0,1]
    double tau_norm{0.0};
};
// 罚违反定位报告：五类可行性约束 + ESDF 双标准（失败归因与调参输入）
struct MincoXyViolationReport {
    // 速度约束 G_v
    MincoXyViolationLocation velocity;
    // 纵向加速度约束 G_a_t
    MincoXyViolationLocation tangential_accel;
    // 侧向加速度约束 G_a_n
    MincoXyViolationLocation normal_accel;
    // 曲率约束 G_κ
    MincoXyViolationLocation curvature;
    // 转向速率约束 G_δ̇
    MincoXyViolationLocation steer_rate;
    // ESDF 硬安全层约束值 C_safe（正值即侵入）
    MincoXyViolationLocation esdf_safe;
    // ESDF 舒适层约束值 C_comf
    MincoXyViolationLocation esdf_comfort;
};
// 时长守卫诊断：逐段时长表与 M_i(T_i) 病态预警。虚拟时间双射只保证
// T>0 且 T→0 仅在 τ→-∞ 渐近发生，不提供任何有限时长保护，故时长健康
// 只能由该诊断（与后续硬修剪）承担
struct MincoXyDurationDiagnostics {
    // 逐 maneuver 段时长 T_i (s)
    std::vector<double> maneuver_durations;
    // 逐 maneuver 片时长 δT_i=T_i/M_i (s)
    std::vector<double> piece_durations;
    // 逐 maneuver 的块条件数估计（片端点 PVA 基函数行代表块）
    std::vector<double> block_condition_estimates;
    // 段时长低于告警阈值的 maneuver 下标
    std::vector<int> short_duration_maneuvers;
    // 块条件数估计超过告警阈值的 maneuver 下标
    std::vector<int> ill_conditioned_maneuvers;
};
// 问题装配数据：消元硬边界（首末蠕行边界）+ 初值（换挡点与逐 maneuver
// 的片结构/时长/内部路径点）。首末位姿与首末速度是消元硬边界，不进
// 目标函数、也不出现在决策变量中
struct MincoXySolverProblem {
    // 首端蠕行边界（位置/航向取路径首点，速度按 η·v̄·u(θ) 合成）
    MincoXyBoundaryCondition start;
    // 末端蠕行边界（同为消元硬边界，终点精度即解算精度）
    MincoXyBoundaryCondition end;
    // 换挡点初值（n-1 个：位置与换挡前速度方向角）
    std::vector<MincoXyGearPoint> gear_points;
    // 逐 maneuver 的片结构与时序初值
    std::vector<MincoXyManeuverInput> maneuvers;
    // maneuver 数量 n
    int numManeuvers() const;
    // 决策变量维数：2·Σ(M_i-1) + n + 2(n-1) + (n-1)
    int variableCount() const;
    // 打包 L-BFGS 初始猜测
    Eigen::VectorXd initialGuess() const;
};
// 求解结果：成功时输出轨迹与全部决策变量，失败时只输出结构化诊断
struct MincoXySolverResult {
    // 整体成功（等价于 status == CONVERGED）
    bool success{false};
    // 终止状态
    MincoXySolverStatus status{MincoXySolverStatus::MAX_ITERATIONS};
    // 求解成功时的轨迹；失败路径为空（不输出未满足收敛判据的轨迹）
    std::optional<MincoXyTrajectory> trajectory;
    // 求解成功时的逐 maneuver 内部路径点
    std::vector<std::vector<Eigen::Vector2d>> waypoints;
    // 求解成功时的逐 maneuver 段时长 (s)
    std::vector<double> durations;
    // 求解成功时的换挡点（位置与换挡前速度方向角）
    std::vector<MincoXyGearPoint> gear_points;
    // 实际执行的 L-BFGS 迭代次数（含重启前的各轮）
    int lbfgs_iterations{0};
    // 实际执行的线搜索停滞重启次数
    int lbfgs_restarts{0};
    // 最终迭代点的梯度范数
    double final_gradient_norm{0.0};
    // 最终（或最后一次有效求值）的总代价
    double final_cost{0.0};
    // 最终（或最后一次有效求值）的代价分解
    MincoXyCostBreakdown cost_breakdown;
    // 终点位置误差 (m)：消元硬边界的复算差值，诊断用
    double terminal_position_error{0.0};
    // 终点航向误差 (deg)：由末端速度方向复算，诊断用
    double terminal_heading_error_deg{0.0};
    // 逐段时长表与 M_i(T_i) 病态预警
    MincoXyDurationDiagnostics duration_diagnostics;
    // 五类可行性约束与 ESDF 双标准的违反定位
    MincoXyViolationReport violations;
    // 逐次目标函数求值记录（含被拒绝的试探点）
    std::vector<MincoXyEvaluationRecord> evaluation_trace;
    // 被守卫拒绝的候选点累计次数
    int rejected_evaluations{0};
    // 首个被拒绝候选点的定位（无拒绝时 reason 为空）
    MincoXyRejectionLocation rejection;
    // 失败说明（异常文本或守卫判定原因），成功时为空
    std::string failure_detail;
};
// MINCO_XY 主求解器：把轨迹表示、动力学可行性罚与 ESDF 双标准罚装配为
// 单一无约束问题后由 L-BFGS 求解全变量 (q, τ, p^g, θ^g)。终点是消元
// 硬边界，本路径没有 PHR-ALM 外环，收敛判据只含 L-BFGS 内层收敛。
// 目标函数对每个采样节点先做有限性与速率守卫：命中守卫（零速/非有限）
// 的候选点按"拒绝"处理——返回 NaN 代价并置零梯度，由 LBFGSpp 回溯线
// 搜索的 fx!=fx 分支收缩步长；上游罚层抛出的异常在本层捕获后同样转为
// 拒绝，不让异常逃逸终止整个求解。初值命中守卫时显式失败（初值无有效
// 求值会污染 L-BFGS 的收敛判据）。全部诊断（代价分解、逐段时长表、
// M_i 病态预警、违反定位）在成功与失败路径上都填充。
class MincoXySolver {
   public:
    // 构造并校验配置（含 L-BFGS 参数与告警阈值）；非法抛
    // std::invalid_argument
    explicit MincoXySolver(const MincoXyConfig& config);
    // 主入口：以分段器输出为初值装配问题并求解。输入结构非法（空估计/
    // 换挡点数与段数不匹配/方向签名不一致/非有限初值）抛
    // std::invalid_argument；未收敛或求值失败显式返回 success=false 与
    // 对应状态，不抛异常、不输出轨迹
    MincoXySolverResult solve(const MincoXySegmentResult& initial_guess,
                              const ESDFMap& esdf_map,
                              const VehicleFootprintModel& footprint_model) const;
    // 当前配置（只读）
    const MincoXyConfig& config() const;
    // 决策变量布局：打包/解包与外部解读的唯一结构定义点。四段依次为
    // 内部路径点块（按 maneuver 顺序、逐点 x/y 相邻）、虚拟时间块、
    // 换挡位置块、换挡方向角块
    struct VariableBlock {
        // 路径点块长度（2·Σ(M_i-1)）
        int waypoint_size{0};
        // 虚拟时间块起点下标
        int time_offset{0};
        // 换挡位置块起点下标
        int gear_position_offset{0};
        // 换挡方向角块起点下标
        int gear_angle_offset{0};
        // 决策变量总维数
        int total_size{0};
    };
    // 由问题结构导出决策变量布局
    static VariableBlock VariableLayout(const MincoXySolverProblem& problem);

   protected:
    // 装配求解问题并逐条校验分段器输出（首末边界签名、换挡点数、逐段
    // 片数/时长/路径点数量与有限性）
    MincoXySolverProblem buildProblem(
        const MincoXySegmentResult& initial_guess) const;
    // 解包结果：逐 maneuver 的片结构/时序（含决策变量里的路径点与时长）
    // 与换挡点
    struct UnpackedVariables {
        // 逐 maneuver 片结构与时序（waypoints/duration 已由 x 覆盖）
        std::vector<MincoXyManeuverInput> maneuvers;
        // 换挡点（位置、方向角与边界加速度已由 x 覆盖）
        std::vector<MincoXyGearPoint> gear_points;
    };
    // 按布局把决策变量拆回结构化数据（维数不符抛 std::invalid_argument）
    UnpackedVariables unpackVariables(const MincoXySolverProblem& problem,
                                      const Eigen::VectorXd& x) const;
    // 由决策变量重建轨迹（K(T) 奇异等极端情况向上抛）
    MincoXyTrajectory buildTrajectory(const MincoXySolverProblem& problem,
                                      const Eigen::VectorXd& x) const;
    // 求值总目标与解析梯度（L-BFGS 函数对象）。候选点被拒绝时返回 NaN、
    // 梯度置零，并在 rejection 非空时写入拒绝定位；breakdown 与 rejection
    // 均可为空指针表示不需要该路输出
    double evaluateCostAndGradient(
        const MincoXySolverProblem& problem,
        const MincoXyFeasibilityPenalty& feasibility_penalty,
        const MincoXyEsdfPenalty& esdf_penalty, const Eigen::VectorXd& x,
        Eigen::VectorXd* gradient, MincoXyCostBreakdown* breakdown,
        MincoXyRejectionLocation* rejection) const;
    // 候选拒绝定位：按罚层同一采样网格找出速率最低的节点（与位置/速度
    // 非有限值的首个命中节点）；速率低于数值零阈值时判定为微分平坦奇异点
    MincoXyRejectionLocation locateRejectedNode(
        const MincoXyTrajectory& trajectory) const;
    // 违反定位报告：在与罚层同一采样网格上求五类约束值与 ESDF 双标准
    // 约束值的最大值及其位置
    MincoXyViolationReport computeViolationReport(
        const MincoXyTrajectory& trajectory,
        const MincoXyFeasibilityPenalty& feasibility_penalty,
        const MincoXyEsdfPenalty& esdf_penalty) const;
    // 时长守卫诊断：逐段时长表 + 短段与块条件数超阈预警
    MincoXyDurationDiagnostics computeDurationDiagnostics(
        const MincoXyTrajectory& trajectory) const;
    // 终点双指标：位置误差 (m) 与航向误差 (deg)，由末端状态复算
    void computeTerminalErrors(const MincoXySolverProblem& problem,
                               const MincoXyTrajectory& trajectory,
                               double* position_error,
                               double* heading_error_deg) const;
    // 终态诊断汇总：重建轨迹 → 逐段时长表/病态预警 → 违反定位 → 终点
    // 误差 → 终态代价分解；failure_status 为 CONVERGED 时再输出轨迹与
    // 决策变量，否则保持该失败状态并保留已写入的失败详情
    // （失败路径只输出诊断，不输出任何轨迹）
    void fillFinalDiagnostics(
        const MincoXySolverProblem& problem,
        const MincoXyFeasibilityPenalty& feasibility_penalty,
        const MincoXyEsdfPenalty& esdf_penalty, const Eigen::VectorXd& x,
        MincoXySolverStatus failure_status, MincoXySolverResult* result) const;
    // 块条件数估计：以片端点 PVA 基函数行构成的 6×6 代表块（与单片
    // maneuver 的对角块同构）的 1-范数倒数条件数取倒数。实时间基行含
    // δT^{-k} 缩放，δT→0 时估计单调恶化，是本路径 M_i(T_i) 病态的主要
    // 来源；该估计只依赖片时长，跨片复用同一数值
    static double BlockConditionEstimate(double piece_duration);
    // 角度归一化到 [-π, π]
    static double NormalizeAngle(double angle);
    // 目标变化判据（past-delta）的近似重演：公式与 LBFGSpp 内部判据同式
    // （最近代价与 past 步之前的代价之差不超过 delta×max(|f|,1) 即认为
    // 目标已停止下降），但传入的代价序列是**近似**的接受序列——由目标回调
    // 观测到的"破纪录点"重建，可能含被拒的插入项、也可能缺失个别被接受点
    // （两类偏差方向相反、均需刀锋条件，见 evaluateCostAndGradient 调用处
    // 的 round_costs 说明）。仅供"恰好打满迭代上限"这一步补充判定使用：
    // 库的三个收敛出口与上限出口共用同一返回值，单凭迭代数无法区分二者。
    // 序列不足、past/delta 非正、数值非有限时一律保守返回 false
    static bool ObjectiveStagnated(const std::vector<double>& round_costs,
                                   int past, double delta,
                                   double current_cost);
    // 写入逐次求值记录（含被拒绝标记），并累计拒绝计数
    static void AppendEvaluationRecord(MincoXySolverResult* result,
                                       const MincoXyCostBreakdown& breakdown,
                                       double cost,
                                       const MincoXyRejectionLocation&
                                           rejection);

   protected:
    // 配置副本（构造期已完成全部校验）
    MincoXyConfig config_;
};
}  // namespace apa_post_processor
