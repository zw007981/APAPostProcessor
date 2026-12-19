#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <string>
#include <vector>

#include "../../spatial/esdf_map.h"
#include "../../util/path.h"
#include "../../vehicle/vehicle_footprint_model.h"
#include "minco_xy_config.h"

namespace apa_post_processor {
// 换挡邻域重塑的逐邻域记录（诊断与验收口径，设计见 docs/MINCO_XY.md 6.6 节）
struct MincoXyReshapeWindowInfo {
    // 换挡点序号：位于第 gear_index 与 gear_index+1 个 maneuver 之间，1 起
    int gear_index{0};
    // 是否前侧分支：true=换挡点前一段（末段窗口），false=后一段（首段窗口）
    bool front_side{false};
    // 触发判据量：探针窗口内逐边差商峰值与曲率上限之比
    double trigger_peak_ratio{0.0};
    // 最终使用的窗口弧长 (m) 与扩窗档数（0 表示初始窗口即可行）
    double window_arc{0.0};
    int expansion_steps{0};
    // 窗口端点对的弧一致曲率比 2·sin(|Δφ|/2)/d ÷ κ_max：该侧能否被
    // |κ| ≤ cap 曲线连接的判定量（弦长下界，> 构造上限比即不可行）
    double window_kappa_ratio{0.0};
    // 是否重塑成功；成功时给出重塑后窗口差商峰值比与最大偏离 (m)
    bool reshaped{false};
    double achieved_peak_ratio{0.0};
    double max_deviation{0.0};
    // 失败原因（含定位诊断）；成功或未触发时为空
    std::string failure_detail;
};

// 重塑结果：输出路径 + 逐邻域记录 + 失败汇总
struct MincoXyReshapeResult {
    // 是否发生过重塑（无触发邻域时为 false，输出与输入逐位一致）
    bool applied{false};
    // 是否全部触发邻域都重塑成功（无触发邻域按成功处理）
    bool success{true};
    // 输出路径：成功时为重塑后路径；失败时为输入路径副本（不做部分替换）
    Path path;
    // 失败汇总（含定位诊断）；空表示成功
    std::string failure_detail;
    // 触发邻域的逐条记录（未触发的侧不记录）
    std::vector<MincoXyReshapeWindowInfo> windows;
};

// 换挡邻域几何前置重塑器（Path 级，纯几何、不做优化；MINCO_XY.md 6.6 节）。
// 管线位置：Path → [本组件] → MincoXyManeuverSegmenter。逐换挡点 × 逐侧
// 独立处理：探针窗口内折线差商峰值超上限的侧，用"弧-线-弧/双圆弧"族在
// 当前窗口端点之间重建几何（弧曲率不超过 ratio·κ_max），候选经稠密重采样
// 与 ESDF"无新增侵入"校验后取偏离最小者；窗口不可行时按 1.5 倍逐档外扩，
// 穷尽后**显式失败**（返回定位诊断、输出退化为输入副本），绝不静默输出
// 超限几何。钉住项：换挡点位置与共享航向、窗口外全部路径点与方向标签、
// 窗口两端点（C¹ 拼接处）的位姿——替换只发生在窗口内部顶点上，且替换前后
// 顶点数一致（采样密度量级不变）
class MincoXyCuspReshaper {
   public:
    // 构造并校验配置（复用 MincoXyConfig::validate 单一入口），非法抛
    // std::invalid_argument
    explicit MincoXyCuspReshaper(const MincoXyConfig& config);
    // 执行重塑。输入 Path 为空、含 PIVOT/UNKNOWN 方向段、路径点非有限值时
    // 抛 std::invalid_argument（与分段器同一输入契约）；不可行邻域不抛异常，
    // 经 MincoXyReshapeResult 的 success/failure_detail 显式上报
    MincoXyReshapeResult reshape(const Path& path, const ESDFMap& esdf_map,
                                 const VehicleFootprintModel& footprint_model) const;
    // 配置（只读）
    const MincoXyConfig& config() const;
   protected:
    // 单侧窗口测量：从 cusp 向外逐边累计弧长不超过 probe_arc 的边集
    struct SideWindowStats {
        // 窗口实际覆盖弧长 (m)
        double arc{0.0};
        // 窗口内沿行驶方向的累计转角 (rad) 与两端点弦长 (m)
        double turn{0.0};
        double chord{0.0};
        // 逐边差商峰值 (1/m) 与其距 cusp 的弧距 (m)
        double peak{0.0};
        double peak_arc{0.0};
        // 窗口外层端点在点列中的下标
        std::size_t outer_index{0};
    };
    // 分支形状参数（局部坐标系：起点在原点、起点切向角为 0）：
    // 弧₁（κ₁、转角 t₁）→ 直线（长度 ℓ、航向 t₁）→ 弧₂（κ₂、转角 t₂）
    struct BranchShape {
        // 弧₁ 曲率 (1/m) 与转角 (rad)
        double kappa_1{0.0};
        double turn_1{0.0};
        // 直线段长度 (m)
        double straight{0.0};
        // 弧₂ 曲率 (1/m) 与转角 (rad)
        double kappa_2{0.0};
        double turn_2{0.0};
        // 分支总弧长 (m)
        double length{0.0};
    };
    // 构造搜索的补充诊断：族内通过解析门（曲率上限/弧长非负/采样差商）
    // 的候选数及其最小偏离，供调用方区分"无解析可行候选"与"候选全被
    // 偏离或 ESDF 门否决"
    struct BranchSearchDiagnostics {
        // 通过解析门的候选数
        int analytic_pass{0};
        // 这些候选相对参考折线的最小偏离 (m)（无候选时为 0）
        double min_rejected_deviation{0.0};
    };
    // 分支采样点（局部坐标系）
    struct BranchSample {
        // 位置 (m)
        Eigen::Vector2d position{0.0, 0.0};
        // 行驶方向切向角 (rad)
        double travel_heading{0.0};
    };
    // 折线位姿采样点（用于 ESDF 侵入复核）
    struct PoseSample {
        double x{0.0};
        double y{0.0};
        double theta{0.0};
    };
    // 曲率上限 κ_cap = ratio·tan(δ_max)/L (1/m)
    double KappaCap() const;
    // 单侧窗口测量（静态，供白盒单测）
    static SideWindowStats MeasureSide(const std::vector<TrajectoryPoint>& points,
                                       bool front_side, double probe_arc);
    // 在 (t₁, ℓ) 网格上线性求解 (κ₁, κ₂) 搜索可行分支形状，取相对参考
    // 折线偏离最小者；无可行候选返回 false。diagnostics 非空时回传族内
    // 候选的通过/否决统计（供失败定位诊断区分"无解析可行候选"与
    // "候选均超偏离上限"）
    static bool SearchBranchShape(
        const Eigen::Vector2d& displacement, double delta_turn, double kappa_cap,
        const std::vector<Eigen::Vector2d>& local_polyline, BranchShape* best,
        BranchSearchDiagnostics* diagnostics = nullptr);
    // 按等弧长对形状采样 sample_count 个点（含起止端点）
    static std::vector<BranchSample> SampleBranch(const BranchShape& shape,
                                                  int sample_count);
    // 折线差商峰值（相邻点换算：|Δθ|/弦长）
    static double PeakQuotient(const std::vector<BranchSample>& samples);
    // 采样点到参考折线的最大偏距（点到线段距离，单侧 Hausdorff）
    static double MaxDeviation(const std::vector<Eigen::Vector2d>& samples,
                               const std::vector<Eigen::Vector2d>& reference);
    // 折线按弧长等距的位姿采样（位置与航向沿边线性插值，航向处理后缠绕）
    static std::vector<PoseSample> SamplePolylinePoses(
        const std::vector<TrajectoryPoint>& points, double spacing);
    // 采样位姿的外圆安全侵入深度最大值 (m)：max(r_e + margin_safe − D(c_e))，
    // 非正表示无侵入
    double MaxSafeIntrusion(const std::vector<PoseSample>& samples,
                            const ESDFMap& esdf_map,
                            const VehicleFootprintModel& footprint_model) const;
    // 候选可交付性判定（世界系采样）：① 相对参考窗口采样"无新增安全侵入"
    // （按外圆×ESDF 的最大侵入量比较，容差 1e-6）；② 相对参考折线最大偏离
    // 不超过 cusp_reshape_max_deviation。侵入量经 intrusion_record 回传
    bool CandidateAcceptable(const std::vector<BranchSample>& branch,
                             const std::vector<TrajectoryPoint>& window_points,
                             bool front_side, double direction_sign,
                             const ESDFMap& esdf_map,
                             const VehicleFootprintModel& footprint_model,
                             double* intrusion_record) const;
    // 处理单个侧别：points 为该侧 maneuver 的点列，arc_limit 为本侧窗口可用的
    // 弧长上界（maneuver 弧长与"不与已重塑区域重叠"的交集）；成功时把替换后
    // 的点列写回 new_points 并填充 info，失败时填 info.failure_detail 并返回 false
    bool ReshapeSide(int gear_index, bool front_side, double direction_sign,
                     double arc_limit,
                     const std::vector<TrajectoryPoint>& points,
                     const ESDFMap& esdf_map,
                     const VehicleFootprintModel& footprint_model,
                     std::vector<TrajectoryPoint>* new_points,
                     MincoXyReshapeWindowInfo* info) const;
   protected:
    // 配置副本（构造期已完成校验）
    MincoXyConfig config_;
};
}  // namespace apa_post_processor
