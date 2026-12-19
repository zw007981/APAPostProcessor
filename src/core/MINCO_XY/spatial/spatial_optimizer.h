#pragma once
#include <array>
#include <memory>
#include <optional>
#include <string>

#include "spatial_curve.h"

namespace apa_post_processor {
class Path;
class SpatialObstacles;
// 每侧独立保存原始转角。缺失时允许从零假设开始优化。
struct SpatialEnd {
    // 后轴坐标，m。
    Eigen::Vector2d position = Eigen::Vector2d::Zero();
    // 车身朝向，rad。
    double heading = 0;
    // 有符号前轮角，rad，空表示欠定。
    std::optional<double> steer;
    // 实测硬要求不参与优化。
    bool fixed = false;
};

struct SpatialLeg {
    // 运动方向，前进为正。
    int gear = 1;
    // 起点出侧边界。
    SpatialEnd start;
    // 终点入侧边界。
    SpatialEnd finish;
    // 固定参数片宽。
    std::vector<double> widths;
    // 初始内部插值点。
    std::vector<Eigen::Vector2d> points;
    // 本段终点是否允许停车打轮，默认保持。
    bool resteer = false;
    // 独立实验用实际弧长上限，m。
    double max_length = std::numeric_limits<double>::infinity();
    // 原始带航向观测，用于验证解析圆弧。
    std::vector<Eigen::Vector3d> observations;
    // 可选的原始解析弧曲率，须与所有观测和插值点一致。
    std::optional<double> arc_curvature;
};

struct SpatialProblem {
    // 轴距，m。
    double wheelbase;
    // 转角绝对上限，rad。
    double limit;
    // 按实际遍历顺序给定的固定拓扑。
    std::vector<SpatialLeg> legs;
};

// 显式挡位的原始轨迹，采样列为x、y、车头航向。
struct SpatialTrace {
    // 挡位由输入提供，禁止按短腿长度改写。
    int gear;
    // 后轴位姿，按运动顺序排列。
    std::vector<Eigen::Vector3d> samples;
};

// 按段展开航向，单侧估计边界角。异常包含原始段号。
SpatialProblem RecoverSpatial(const std::vector<SpatialTrace>& traces,
                              double base, double limit);
// 沿用Path已经识别的方向，无法恢复被上游过滤的反向段。
SpatialProblem RecoverSpatial(const Path& path, double base, double limit);

struct SpatialOptions {
    // 开放共享位姿，首末位姿始终固定。
    bool move_junctions = true;
    // 最大接受步数。
    int iterations = 100;
    // 每步试探上限。
    int trials = 24;
    // Armijo充分下降系数。
    double armijo = 1e-4;
};

struct SpatialSegment {
    // 挡位。
    int gear;
    // 弧长，m。
    double length;
    // 轴距用于解析弧的转角恢复。
    double wheelbase;
    // 实际起点边界。
    SpatialBoundary start;
    // 实际末端边界。
    SpatialBoundary finish;
    // 空表示已核验的解析恒曲率段。
    std::optional<SpatialCurve> polynomial;
    // 几何硬限证明或首个待决区间。
    SpatialCheck check;
    // 按段内闭区间弧长查询。多项式的参数导数仍对u定义。
    SpatialSample atLength(double distance) const;
};

struct SpatialCandidate {
    // 同一网格的目标值。
    double cost = std::numeric_limits<double>::infinity();
    // 全部区间和长度检查是否通过。
    bool feasible = false;
    // 首个失败段的原因和段号，几何失败另附区间状态名。
    std::string failure;
    // 段内诊断保留两侧极限。
    std::vector<SpatialSegment> segments;
    // 实际接受的变量。
    Eigen::VectorXd variables;
};

// 选择结果与迭代原因分开。
enum class SpatialChoice {
    // 无可行候选，不交付曲线。
    FAILED,
    // 保留输入或初始装配。
    ORIGINAL,
    // 交付已接受的优化点。
    OPTIMIZED
};
// 退出原因不代表硬限已通过。
enum class SpatialStop {
    // 梯度足够小。
    GRADIENT,
    // 目标变化低于阈值。
    STAGNATION,
    // 所有回溯试探均失败。
    LINE_SEARCH,
    // 接受步数耗尽。
    BUDGET,
    // 初值求积点非正则，或任一初始区间非正则或未判定。
    INVALID,
    // 原始解析弧已逐点核验。
    PRESERVED,
    // 没有开放变量。
    FIXED,
    // 约束修复点通过几何和车身扫掠检查。
    REPAIRED
};

struct SpatialResult {
    // 输入候选。
    SpatialCandidate original;
    // 最后接受的优化候选。
    SpatialCandidate last;
    // 仅成功时有可交付曲线。
    SpatialCandidate selected;
    // 实际交付来源。
    SpatialChoice choice = SpatialChoice::FAILED;
    // 停止原因。
    SpatialStop stop = SpatialStop::BUDGET;
    // 已接受步数。
    int accepted = 0;
    // 拒绝试探的最低目标，供线搜索诊断。
    double rejected_cost = std::numeric_limits<double>::infinity();
};

class SpatialOptimizer {
   public:
    // 复制固定拓扑和选项，拒绝非法输入及保持模式硬冲突。
    explicit SpatialOptimizer(SpatialProblem problem,
                              SpatialOptions options = {});
    // 按段追加开放末位姿、内点、独立起角和末角，映射见indices_。
    const Eigen::VectorXd& initial() const { return initial_; }
    // 固定求积网格计算代价与梯度，退化点无定义。
    double objective(const Eigen::VectorXd& variables,
                     Eigen::VectorXd& gradient) const;
    // 返回实际接受过的最优可行候选和独立停止诊断。
    SpatialResult solve() const;

   protected:
    // 从全局变量恢复各侧边界。
    SpatialProblem decode(const Eigen::VectorXd& variables) const;
    // 给已接受点做独立区间验证。
    SpatialCandidate inspect(const Eigen::VectorXd& variables,
                             double cost) const;
    // 保留原始观测。
    SpatialProblem problem_;
    // 固定预算。
    SpatialOptions options_;
    // 全局初值。
    Eigen::VectorXd initial_;
    // 每段的起点位姿、终点位姿、内点、起角、末角下标。
    std::vector<std::array<int, 5>> indices_;
    // 避障派生类提供的只读上下文，纯几何求解时为空。
    std::shared_ptr<const SpatialObstacles> obstacles_;
};
}
