#include "minco_xy_maneuver_segmenter.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace apa_post_processor {
namespace {
// 梯形速度剖面（bang-bang）：从 v0 以 a 加速到峰值、巡航、以 a 减速到 vf；
// 距离不足以达到 vm 时退化为三角剖面（峰值速度由距离闭式解出）
struct TrapezoidProfile {
    // 巡航（或三角剖面峰值）速度 (m/s)
    double v_peak{0.0};
    // 加速/巡航/减速三段时长 (s)
    double t_acc{0.0};
    double t_cruise{0.0};
    double t_dec{0.0};
    // 总时长 (s)
    double duration{0.0};
};

TrapezoidProfile PlanTrapezoid(double length, double v0, double vf, double vm,
                               double accel) {
    TrapezoidProfile profile;
    const double rise = (vm * vm - v0 * v0) / (2.0 * accel);
    const double fall = (vm * vm - vf * vf) / (2.0 * accel);
    if (rise + fall <= length) {
        profile.v_peak = vm;
        profile.t_acc = (vm - v0) / accel;
        profile.t_dec = (vm - vf) / accel;
        profile.t_cruise = (length - rise - fall) / vm;
    } else {
        profile.v_peak = std::sqrt(
            std::max(0.0, accel * length + 0.5 * (v0 * v0 + vf * vf)));
        profile.t_acc = (profile.v_peak - v0) / accel;
        profile.t_dec = (profile.v_peak - vf) / accel;
        profile.t_cruise = 0.0;
    }
    profile.duration = profile.t_acc + profile.t_cruise + profile.t_dec;
    return profile;
}

// 剖面在时刻 t 的累计弧长（分段解析）
double TrapezoidArc(const TrapezoidProfile& profile, double v0, double vf,
                    double t) {
    if (t <= 0.0) {
        return 0.0;
    }
    if (t <= profile.t_acc) {
        const double accel = (profile.v_peak - v0) / profile.t_acc;
        return v0 * t + 0.5 * accel * t * t;
    }
    const double after_acc = 0.5 * (profile.v_peak + v0) * profile.t_acc;
    if (t <= profile.t_acc + profile.t_cruise) {
        return after_acc + profile.v_peak * (t - profile.t_acc);
    }
    const double after_cruise = after_acc + profile.v_peak * profile.t_cruise;
    const double local = t - profile.t_acc - profile.t_cruise;
    const double decel =
        (profile.t_dec > 0.0) ? (profile.v_peak - vf) / profile.t_dec : 0.0;
    return after_cruise + profile.v_peak * local - 0.5 * decel * local * local;
}
// 全局折线：把各 maneuver 的点列按共享交界点拼接（后续 maneuver 跳过
// 首点），输出点列、逐点累计弧长与逐 maneuver 的首点下标
void BuildGlobalPolyline(const std::vector<Maneuver>& maneuvers,
                         std::vector<TrajectoryPoint>* points,
                         std::vector<double>* arcs,
                         std::vector<std::size_t>* first_indices) {
    points->clear();
    arcs->clear();
    first_indices->clear();
    double arc = 0.0;
    for (std::size_t m = 0; m < maneuvers.size(); ++m) {
        const auto& maneuver_points = maneuvers[m].points;
        const std::size_t begin = (m == 0) ? 0 : 1;
        first_indices->push_back(points->size());
        for (std::size_t i = begin; i < maneuver_points.size(); ++i) {
            if (!points->empty()) {
                arc += std::hypot(maneuver_points[i].x - points->back().x,
                                  maneuver_points[i].y - points->back().y);
            }
            points->push_back(maneuver_points[i]);
            arcs->push_back(arc);
        }
    }
}
// θ 剖面在指定弧长处的窗口转向率差分（前端几何曲率的实测口径）：
// wrap(θ(a+w)−θ(a−w))/(2w)，窗口受序列首尾收缩；退化弧长返回 0
double MeasureCurvatureAtArc(const std::vector<TrajectoryPoint>& points,
                             const std::vector<double>& arcs, double arc,
                             double window) {
    const double total = arcs.back();
    const double half =
        std::min(window, 0.5 * std::min(arc, total - arc));
    if (!(half > 1e-6)) {
        return 0.0;
    }
    const auto theta_at = [&](double target_arc) {
        const auto it =
            std::lower_bound(arcs.begin(), arcs.end(), target_arc);
        std::size_t index = static_cast<std::size_t>(
            std::distance(arcs.begin(), it));
        if (index >= points.size()) {
            index = points.size() - 1;
        }
        return points[index].theta;
    };
    return std::remainder(theta_at(arc + half) - theta_at(arc - half),
                          2.0 * M_PI) /
           (2.0 * half);
}
}  // namespace
MincoXyManeuverSegmenter::MincoXyManeuverSegmenter(const MincoXyConfig& config)
    : config_(config) {
    // 配置校验的单一入口：非法字段抛出带字段名的 std::invalid_argument
    config_.validate();
}

MincoXySegmentResult MincoXyManeuverSegmenter::segment(
    const Path& path) const {
    if (path.empty()) {
        throw std::invalid_argument("输入 Path 为空，无法解析");
    }
    const std::vector<Maneuver>& maneuvers = path.getManeuvers();
    MincoXySegmentResult result;
    result.maneuvers.reserve(maneuvers.size());
    if (maneuvers.size() > 1) {
        result.gear_points.reserve(maneuvers.size() - 1);
    }
    for (const Maneuver& maneuver : maneuvers) {
        if (maneuver.points.empty()) {
            throw std::invalid_argument("Maneuver 不含任何路径点");
        }
        if (maneuver.direction != Direction::FORWARD &&
            maneuver.direction != Direction::BACKWARD) {
            // 本方法要求每段方向预分配为 ±1；原地掉头/未知方向段不在建模
            // 范围内，调用方应先经拓扑清洗
            throw std::invalid_argument("路径含 PIVOT/UNKNOWN 方向段");
        }
        for (const TrajectoryPoint& point : maneuver.points) {
            if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
                !std::isfinite(point.theta)) {
                throw std::invalid_argument("路径点必须是有限值");
            }
        }
        result.maneuvers.push_back(this->segmentManeuver(maneuver));
    }
    // 全局折线只建一次：cusp 曲率实测与逐 maneuver 参考曲率剖面共用
    std::vector<TrajectoryPoint> global_points;
    std::vector<double> global_arcs;
    std::vector<std::size_t> maneuver_first_index;
    BuildGlobalPolyline(maneuvers, &global_points, &global_arcs,
                        &maneuver_first_index);
    // 换挡点取相邻 maneuver 交界的共享点；θ^g 为换挡前速度方向角——前侧
    // maneuver 的末速度为 v^g=η_A·v̄·u(航向)，故倒车收尾时方向角为航向加 π
    const double kappa_max =
        std::tan(config_.max_steer_angle) / config_.wheelbase;
    for (std::size_t i = 0; i + 1 < maneuvers.size(); ++i) {
        const TrajectoryPoint& cusp = maneuvers[i].points.back();
        MincoXyGearPoint gear;
        gear.position = {cusp.x, cusp.y};
        const double heading =
            (MincoXyManeuverSegmenter::DirectionSign(maneuvers[i].direction) > 0.0)
                ? cusp.theta
                : cusp.theta + M_PI;
        gear.heading = std::remainder(heading, 2.0 * M_PI);
        // cusp 目标曲率：实测前端几何曲率并封顶 ±κ_max（κ(cusp)≡0 钉零
        // 会把转弯需求挤出换挡点并放大峰值；直行 cusp 自动为 0）
        const std::size_t cusp_index = maneuver_first_index[i + 1] - 1;
        gear.cusp_curvature = std::clamp(
            MeasureCurvatureAtArc(global_points, global_arcs,
                                  global_arcs[cusp_index], 0.15),
            -kappa_max, kappa_max);
        result.gear_points.push_back(gear);
    }
    // 首末蠕行边界：位置与航向取 Path 首末点，方向签名取首末 maneuver；
    // 速度一律由轨迹层按 η·v̄·u(θ) 合成，不读取路径点的速度字段
    const TrajectoryPoint& first_point = maneuvers.front().points.front();
    result.start.position = {first_point.x, first_point.y};
    result.start.heading = first_point.theta;
    result.start.direction_sign =
        MincoXyManeuverSegmenter::DirectionSign(maneuvers.front().direction);
    const TrajectoryPoint& last_point = maneuvers.back().points.back();
    result.end.position = {last_point.x, last_point.y};
    result.end.heading = last_point.theta;
    result.end.direction_sign =
        MincoXyManeuverSegmenter::DirectionSign(maneuvers.back().direction);
    return result;
}

const MincoXyConfig& MincoXyManeuverSegmenter::config() const {
    return config_;
}

MincoXyManeuverEstimate MincoXyManeuverSegmenter::segmentManeuver(
    const Maneuver& maneuver) const {
    const std::vector<TrajectoryPoint>& points = maneuver.points;
    MincoXyManeuverEstimate estimate;
    estimate.direction = maneuver.direction;
    estimate.direction_sign =
        MincoXyManeuverSegmenter::DirectionSign(maneuver.direction);
    // 折线累计弧长（首元素恒为 0），段长取末元素
    std::vector<double> cumulative_arc(points.size(), 0.0);
    for (std::size_t i = 1; i < points.size(); ++i) {
        cumulative_arc[i] =
            cumulative_arc[i - 1] +
            std::hypot(points[i].x - points[i - 1].x,
                       points[i].y - points[i - 1].y);
    }
    const double total_arc = cumulative_arc.back();
    // 时长与布点初值按梯形速度剖面构造（两端蠕行、巡航取限速、加减速取
    // 统一幅值上限）：初值与蠕行边界自洽——换挡邻域按蠕行速度赋时，不再
    // 用大幅加速度凑几何；时间均匀分片使低速换挡邻域自动加密
    const TrapezoidProfile profile =
        PlanTrapezoid(total_arc, config_.creep_speed, config_.creep_speed,
                      config_.max_velocity, config_.max_acceleration);
    // 片数：按剖面时长划分（时间均匀 ⇒ 低速换挡邻域自动加密），同时按
    // 单片最小弧长封顶——短腿段过度细分会让融化平衡的压缩压力消失（内部
    // 路径点吸收代价），冗余段不再被压到修剪阈值以下
    const int num_pieces = std::max(
        1, std::min(static_cast<int>(profile.duration /
                                         config_.nominal_piece_duration +
                                     0.5),
                    static_cast<int>(std::ceil(total_arc /
                                               config_.min_piece_arc))));
    // 时长初值取剖面时长与片时长下限的较大者，退化输入下也为正
    estimate.duration =
        std::max(profile.duration,
                 static_cast<double>(num_pieces) * config_.min_piece_duration);
    if (num_pieces <= 1 || total_arc <= 0.0) {
        // 退化（片数为 1 或全部点重合）：无内部路径点
        return estimate;
    }
    estimate.waypoints.reserve(static_cast<std::size_t>(num_pieces - 1));
    for (int piece = 1; piece < num_pieces; ++piece) {
        // 按时间均匀取点：经剖面映射到弧长再在折线上插值（慢速区自动加密）
        const double target_time =
            profile.duration * static_cast<double>(piece) / num_pieces;
        const double target_arc = TrapezoidArc(profile, config_.creep_speed,
                                               config_.creep_speed,
                                               target_time);
        estimate.waypoints.push_back(MincoXyManeuverSegmenter::InterpolateAtArcLength(
            points, cumulative_arc, target_arc));
    }
    return estimate;
}

Eigen::Vector2d MincoXyManeuverSegmenter::InterpolateAtArcLength(
    const std::vector<TrajectoryPoint>& points,
    const std::vector<double>& cumulative_arc, double target_arc) {
    // lower_bound 定位首个累计弧长不小于目标的位置，在该折线段内线性插值；
    // 目标超出总长时截断到终点
    const auto it = std::lower_bound(cumulative_arc.begin(),
                                     cumulative_arc.end(), target_arc);
    const std::size_t index =
        static_cast<std::size_t>(std::distance(cumulative_arc.begin(), it));
    if (index == 0) {
        return {points.front().x, points.front().y};
    }
    if (index >= points.size()) {
        return {points.back().x, points.back().y};
    }
    const double segment_start = cumulative_arc[index - 1];
    const double span = cumulative_arc[index] - segment_start;
    const double ratio =
        (span > 0.0) ? (target_arc - segment_start) / span : 0.0;
    const TrajectoryPoint& start = points[index - 1];
    const TrajectoryPoint& end = points[index];
    return {start.x + ratio * (end.x - start.x),
            start.y + ratio * (end.y - start.y)};
}

double MincoXyManeuverSegmenter::DirectionSign(Direction direction) {
    switch (direction) {
        case Direction::FORWARD:
            return 1.0;
        case Direction::BACKWARD:
            return -1.0;
        default:
            throw std::invalid_argument("方向签名只支持前进/倒车段");
    }
}

}  // namespace apa_post_processor
