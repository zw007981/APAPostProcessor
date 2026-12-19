#include "minco_xy_cusp_reshaper.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace apa_post_processor {
namespace {
// 切分转角扫描步长 (rad)
constexpr double kSplitStep = 0.005;
// 直线长度扫描档数
constexpr int kStraightSteps = 12;
// 曲率上限相对宽容（构造与复核的算术差异）
constexpr double kCapTolerance = 1e-6;
// 采样差商复核的相对宽容
constexpr double kQuotientTolerance = 1e-3;
// 长度/转角退化阈值
constexpr double kLengthEpsilon = 1e-9;
constexpr double kAngleEpsilon = 1e-9;
// 行列式退化阈值（2×2 线性求解）
constexpr double kDetEpsilon = 1e-14;
// 候选形状评分的采样点数（单侧分支内部采样）
constexpr int kCandidateSampleCount = 32;
// ESDF 侵入复核采样间距 (m)
constexpr double kEsdfSampleSpacing = 0.02;
// 侵入增量容差 (m)：按"无新增侵入"相对量比较
constexpr double kIntrusionTolerance = 1e-6;
// 扩窗倍率
constexpr double kExpansionFactor = 1.5;

// 航向归一化到 (-π, π]
double WrapToPi(double angle) {
    return std::remainder(angle, 2.0 * M_PI);
}

// 二维旋转
Eigen::Vector2d Rotate(const Eigen::Vector2d& vector, double angle) {
    const double cosine = std::cos(angle);
    const double sine = std::sin(angle);
    return {cosine * vector.x() - sine * vector.y(),
            sine * vector.x() + cosine * vector.y()};
}

// 点到线段的距离
double PointSegmentDistance(const Eigen::Vector2d& point,
                            const Eigen::Vector2d& a,
                            const Eigen::Vector2d& b) {
    const Eigen::Vector2d ab = b - a;
    const double squared = ab.squaredNorm();
    if (squared <= kLengthEpsilon * kLengthEpsilon) {
        return (point - a).norm();
    }
    const double ratio =
        std::clamp((point - a).dot(ab) / squared, 0.0, 1.0);
    return (point - (a + ratio * ab)).norm();
}
}  // namespace

MincoXyCuspReshaper::MincoXyCuspReshaper(const MincoXyConfig& config)
    : config_(config) {
    // 配置校验的单一入口：非法字段抛出带字段名的 std::invalid_argument
    config_.validate();
}

const MincoXyConfig& MincoXyCuspReshaper::config() const {
    return config_;
}

double MincoXyCuspReshaper::KappaCap() const {
    return config_.cusp_reshape_kappa_ratio * std::tan(config_.max_steer_angle) /
           config_.wheelbase;
}

MincoXyCuspReshaper::SideWindowStats MincoXyCuspReshaper::MeasureSide(
    const std::vector<TrajectoryPoint>& points, bool front_side,
    double probe_arc) {
    SideWindowStats stats;
    const std::size_t count = points.size();
    if (count < 2) {
        return stats;
    }
    const std::size_t cusp_index = front_side ? (count - 1) : 0;
    stats.outer_index = cusp_index;
    double local_arc = 0.0;
    for (std::size_t k = 1; k < count; ++k) {
        // a→b 沿行驶方向；front 侧 a 在外、b 靠 cusp，back 侧相反
        const std::size_t a = front_side ? (count - 1 - k) : (k - 1);
        const std::size_t b = front_side ? (count - k) : k;
        const double step = std::hypot(points[b].x - points[a].x,
                                       points[b].y - points[a].y);
        if (step <= kLengthEpsilon) {
            continue;
        }
        local_arc += step;
        if (local_arc > probe_arc) {
            break;
        }
        const double turn = WrapToPi(points[b].theta - points[a].theta);
        stats.turn += turn;
        stats.arc = local_arc;
        stats.outer_index = front_side ? a : b;
        const double quotient = std::abs(turn) / step;
        if (quotient > stats.peak) {
            stats.peak = quotient;
            stats.peak_arc = local_arc;
        }
    }
    stats.chord = std::hypot(points[stats.outer_index].x - points[cusp_index].x,
                             points[stats.outer_index].y - points[cusp_index].y);
    return stats;
}

std::vector<MincoXyCuspReshaper::BranchSample> MincoXyCuspReshaper::SampleBranch(
    const BranchShape& shape, int sample_count) {
    std::vector<BranchSample> samples;
    if (sample_count < 2) {
        return samples;
    }
    samples.reserve(static_cast<std::size_t>(sample_count));
    const double arc_1 = (std::abs(shape.kappa_1) > kAngleEpsilon)
                             ? shape.turn_1 / shape.kappa_1
                             : 0.0;
    const double arc_2 = (std::abs(shape.kappa_2) > kAngleEpsilon)
                             ? shape.turn_2 / shape.kappa_2
                             : 0.0;
    const double total = std::max(shape.length, kLengthEpsilon);
    // 弧₁ 终点与弧₂ 起点（局部系：起点在原点、切向角 0）
    const Eigen::Vector2d arc_1_end =
        (std::abs(shape.kappa_1) > kAngleEpsilon)
            ? Eigen::Vector2d(std::sin(shape.turn_1) / shape.kappa_1,
                              (1.0 - std::cos(shape.turn_1)) / shape.kappa_1)
            : Eigen::Vector2d(std::cos(shape.turn_1) * arc_1,
                              std::sin(shape.turn_1) * arc_1);
    const Eigen::Vector2d straight_end =
        arc_1_end + shape.straight *
                        Eigen::Vector2d(std::cos(shape.turn_1),
                                        std::sin(shape.turn_1));
    for (int i = 0; i < sample_count; ++i) {
        const double s = total * static_cast<double>(i) /
                         static_cast<double>(sample_count - 1);
        BranchSample sample;
        if (s <= arc_1 + kLengthEpsilon) {
            if (std::abs(shape.kappa_1) > kAngleEpsilon * kAngleEpsilon) {
                sample.position =
                    Eigen::Vector2d(std::sin(shape.kappa_1 * s) / shape.kappa_1,
                                    (1.0 - std::cos(shape.kappa_1 * s)) /
                                        shape.kappa_1);
            } else {
                sample.position =
                    Eigen::Vector2d(s * std::cos(shape.turn_1),
                                    s * std::sin(shape.turn_1));
            }
            sample.travel_heading = shape.turn_1 * (s / std::max(arc_1, 1e-12));
        } else if (s <= arc_1 + shape.straight + kLengthEpsilon) {
            sample.position =
                arc_1_end + (s - arc_1) *
                                Eigen::Vector2d(std::cos(shape.turn_1),
                                                std::sin(shape.turn_1));
            sample.travel_heading = shape.turn_1;
        } else {
            const double delta = (s - arc_1 - shape.straight) *
                                 shape.kappa_2;
            const double heading = shape.turn_1 + delta;
            if (std::abs(shape.kappa_2) > kAngleEpsilon * kAngleEpsilon) {
                sample.position =
                    straight_end +
                    Eigen::Vector2d((std::sin(heading) -
                                     std::sin(shape.turn_1)) /
                                        shape.kappa_2,
                                    -(std::cos(heading) -
                                      std::cos(shape.turn_1)) /
                                        shape.kappa_2);
            } else {
                sample.position =
                    straight_end +
                    (s - arc_1 - shape.straight) *
                        Eigen::Vector2d(std::cos(shape.turn_1),
                                        std::sin(shape.turn_1));
            }
            sample.travel_heading = heading;
        }
        samples.push_back(sample);
    }
    return samples;
}

double MincoXyCuspReshaper::PeakQuotient(
    const std::vector<BranchSample>& samples) {
    double peak = 0.0;
    for (std::size_t i = 1; i < samples.size(); ++i) {
        const double step =
            (samples[i].position - samples[i - 1].position).norm();
        if (step <= kLengthEpsilon) {
            continue;
        }
        const double turn =
            WrapToPi(samples[i].travel_heading - samples[i - 1].travel_heading);
        peak = std::max(peak, std::abs(turn) / step);
    }
    return peak;
}

double MincoXyCuspReshaper::MaxDeviation(
    const std::vector<Eigen::Vector2d>& samples,
    const std::vector<Eigen::Vector2d>& reference) {
    if (reference.size() < 2) {
        return 0.0;
    }
    double worst = 0.0;
    for (const Eigen::Vector2d& point : samples) {
        double best = std::numeric_limits<double>::infinity();
        for (std::size_t i = 1; i < reference.size(); ++i) {
            best = std::min(
                best, PointSegmentDistance(point, reference[i - 1], reference[i]));
        }
        worst = std::max(worst, best);
    }
    return worst;
}

bool MincoXyCuspReshaper::SearchBranchShape(
    const Eigen::Vector2d& displacement, double delta_turn, double kappa_cap,
    const std::vector<Eigen::Vector2d>& local_polyline, BranchShape* best,
    BranchSearchDiagnostics* diagnostics) {
    if (best == nullptr || kappa_cap <= 0.0) {
        return false;
    }
    double best_deviation = std::numeric_limits<double>::infinity();
    bool found = false;
    // 候选校验与评分：符号/长度/曲率上限 + 采样差商复核 + 偏离上限
    const auto consider = [&](double turn_1, double kappa_1, double kappa_2,
                              double straight) {
        if (!std::isfinite(kappa_1) || !std::isfinite(kappa_2) ||
            !std::isfinite(straight)) {
            return;
        }
        if (straight < -kLengthEpsilon) {
            return;
        }
        if (std::abs(kappa_1) > kappa_cap * (1.0 + kCapTolerance) ||
            std::abs(kappa_2) > kappa_cap * (1.0 + kCapTolerance)) {
            return;
        }
        const double turn_2 = delta_turn - turn_1;
        // 弧长非负：转角与曲率同号（转角近零时视为无该弧）
        const double arc_1 =
            (std::abs(turn_1) > kAngleEpsilon) ? turn_1 / kappa_1 : 0.0;
        const double arc_2 =
            (std::abs(turn_2) > kAngleEpsilon) ? turn_2 / kappa_2 : 0.0;
        if (arc_1 < -kLengthEpsilon || arc_2 < -kLengthEpsilon) {
            return;
        }
        BranchShape shape;
        shape.kappa_1 = (std::abs(turn_1) > kAngleEpsilon) ? kappa_1 : 0.0;
        shape.turn_1 = (std::abs(turn_1) > kAngleEpsilon) ? turn_1 : 0.0;
        shape.kappa_2 = (std::abs(turn_2) > kAngleEpsilon) ? kappa_2 : 0.0;
        shape.turn_2 = (std::abs(turn_2) > kAngleEpsilon) ? turn_2 : 0.0;
        shape.straight = std::max(0.0, straight);
        shape.length = std::abs(arc_1) + shape.straight + std::abs(arc_2);
        const std::vector<BranchSample> samples =
            MincoXyCuspReshaper::SampleBranch(shape, kCandidateSampleCount);
        if (MincoXyCuspReshaper::PeakQuotient(samples) >
            kappa_cap * (1.0 + kQuotientTolerance)) {
            return;
        }
        std::vector<Eigen::Vector2d> positions;
        positions.reserve(samples.size());
        for (const BranchSample& sample : samples) {
            positions.push_back(sample.position);
        }
        const double deviation =
            MincoXyCuspReshaper::MaxDeviation(positions, local_polyline);
        if (!std::isfinite(deviation)) {
            return;
        }
        if (diagnostics != nullptr) {
            // 解析门通过计数与最小偏离（供调用方区分"无解析可行候选"与
            // "候选全被偏离/侵入门否决"）
            if (diagnostics->analytic_pass == 0 ||
                deviation < diagnostics->min_rejected_deviation) {
                diagnostics->min_rejected_deviation = deviation;
            }
            ++diagnostics->analytic_pass;
        }
        if (deviation + 1e-12 < best_deviation) {
            best_deviation = deviation;
            *best = shape;
            found = true;
        }
    };
    // 退化情形：端点航向相同且位移沿起始切向——纯直线（含侧向偏移时无解）
    if (std::abs(delta_turn) <= kAngleEpsilon) {
        if (std::abs(displacement.y()) > kLengthEpsilon ||
            displacement.x() <= 0.0) {
            return false;
        }
        consider(0.0, 0.0, 0.0, displacement.x());
        return found;
    }
    // 两段退化族：① t₁=Δφ（弧₁ + 直线）② t₁=0（直线 + 弧₂）
    const auto solve_two_by_two = [](const Eigen::Vector2d& a,
                                     const Eigen::Vector2d& b,
                                     const Eigen::Vector2d& rhs, double* u,
                                     double* v) {
        const double determinant = a.x() * b.y() - a.y() * b.x();
        if (std::abs(determinant) <= kDetEpsilon) {
            return false;
        }
        *u = (rhs.x() * b.y() - rhs.y() * b.x()) / determinant;
        *v = (a.x() * rhs.y() - a.y() * rhs.x()) / determinant;
        return true;
    };
    const Eigen::Vector2d arc_1_vector(std::sin(delta_turn),
                                       1.0 - std::cos(delta_turn));
    {
        // 弧₁ + 直线：κ₂=0
        const Eigen::Vector2d tangent(std::cos(delta_turn),
                                      std::sin(delta_turn));
        double inverse_radius = 0.0;
        double straight = 0.0;
        if (solve_two_by_two(arc_1_vector, tangent, displacement, &inverse_radius,
                             &straight)) {
            const double kappa_1 = (std::abs(inverse_radius) > kDetEpsilon)
                                       ? 1.0 / inverse_radius
                                       : 0.0;
            consider(delta_turn, kappa_1, 0.0, straight);
        }
    }
    {
        // 直线 + 弧₂：κ₁=0
        const Eigen::Vector2d start_tangent(1.0, 0.0);
        double straight = 0.0;
        double inverse_radius = 0.0;
        if (solve_two_by_two(start_tangent, arc_1_vector, displacement,
                             &straight, &inverse_radius)) {
            const double kappa_2 = (std::abs(inverse_radius) > kDetEpsilon)
                                       ? 1.0 / inverse_radius
                                       : 0.0;
            consider(0.0, 0.0, kappa_2, straight);
        }
    }
    // 网格族：扫描 (t₁, ℓ)，对 (κ₁, κ₂) 线性求解
    const double bound = std::max(0.2, std::abs(delta_turn));
    const double turn_low = std::min(0.0, delta_turn) - bound;
    const double turn_high = std::max(0.0, delta_turn) + bound;
    const double straight_max =
        displacement.norm() + 2.0 * std::abs(delta_turn) / kappa_cap;
    for (double turn_1 = turn_low; turn_1 <= turn_high + 1e-12;
         turn_1 += kSplitStep) {
        const Eigen::Vector2d a_1(std::sin(turn_1), 1.0 - std::cos(turn_1));
        const Eigen::Vector2d a_2(std::sin(delta_turn) - std::sin(turn_1),
                                  -(std::cos(delta_turn) - std::cos(turn_1)));
        const Eigen::Vector2d tangent(std::cos(turn_1), std::sin(turn_1));
        for (int step = 0; step <= kStraightSteps; ++step) {
            const double straight =
                straight_max * static_cast<double>(step) / kStraightSteps;
            const Eigen::Vector2d rhs = displacement - straight * tangent;
            double inverse_radius_1 = 0.0;
            double inverse_radius_2 = 0.0;
            if (!solve_two_by_two(a_1, a_2, rhs, &inverse_radius_1,
                                  &inverse_radius_2)) {
                continue;
            }
            const double kappa_1 = (std::abs(inverse_radius_1) > kDetEpsilon)
                                       ? 1.0 / inverse_radius_1
                                       : 0.0;
            const double kappa_2 = (std::abs(inverse_radius_2) > kDetEpsilon)
                                       ? 1.0 / inverse_radius_2
                                       : 0.0;
            consider(turn_1, kappa_1, kappa_2, straight);
        }
    }
    return found;
}

std::vector<MincoXyCuspReshaper::PoseSample>
MincoXyCuspReshaper::SamplePolylinePoses(
    const std::vector<TrajectoryPoint>& points, double spacing) {
    std::vector<PoseSample> samples;
    if (points.empty()) {
        return samples;
    }
    samples.push_back({points.front().x, points.front().y, points.front().theta});
    if (points.size() < 2 || spacing <= 0.0) {
        return samples;
    }
    double carried = 0.0;
    for (std::size_t i = 1; i < points.size(); ++i) {
        const TrajectoryPoint& a = points[i - 1];
        const TrajectoryPoint& b = points[i];
        const double step = std::hypot(b.x - a.x, b.y - a.y);
        if (step <= kLengthEpsilon) {
            continue;
        }
        const double heading_delta = WrapToPi(b.theta - a.theta);
        double travelled = carried;
        while (travelled + spacing <= step) {
            travelled += spacing;
            const double ratio = travelled / step;
            samples.push_back({a.x + ratio * (b.x - a.x),
                               a.y + ratio * (b.y - a.y),
                               WrapToPi(a.theta + ratio * heading_delta)});
        }
        carried = travelled - step;
        if (i + 1 == points.size()) {
            samples.push_back({b.x, b.y, b.theta});
        }
    }
    return samples;
}

double MincoXyCuspReshaper::MaxSafeIntrusion(
    const std::vector<PoseSample>& samples, const ESDFMap& esdf_map,
    const VehicleFootprintModel& footprint_model) const {
    const double radius = footprint_model.getOuterRadius();
    const double margin = config_.margin_safe;
    double worst = -std::numeric_limits<double>::infinity();
    // 外圆查询要求输出缓冲预分配（与既有 ESDF 罚项同一约定）
    std::vector<Eigen::Vector2d> centers(footprint_model.getCircleNum(
        CircleType::OUTER));
    std::vector<Eigen::Matrix<double, 2, 3>> jacobians(centers.size());
    for (const PoseSample& sample : samples) {
        footprint_model.calInterpolatedCenters(sample.x, sample.y, sample.theta,
                                               CircleType::OUTER, centers,
                                               jacobians);
        for (const Eigen::Vector2d& center : centers) {
            const double distance = esdf_map.getDist(center.x(), center.y());
            worst = std::max(worst, radius + margin - distance);
        }
    }
    return std::isinf(worst) ? 0.0 : worst;
}

bool MincoXyCuspReshaper::CandidateAcceptable(
    const std::vector<BranchSample>& branch,
    const std::vector<TrajectoryPoint>& window_points, bool front_side,
    double direction_sign, const ESDFMap& esdf_map,
    const VehicleFootprintModel& footprint_model,
    double* intrusion_record) const {
    if (branch.empty() || window_points.empty()) {
        return false;
    }
    // 行驶切向 → 位姿航向（倒车加 π），与分段器的换挡航向口径一致
    const double pose_offset = (direction_sign < 0.0) ? M_PI : 0.0;
    std::vector<PoseSample> new_samples;
    new_samples.reserve(branch.size());
    std::vector<Eigen::Vector2d> new_positions;
    new_positions.reserve(branch.size());
    for (const BranchSample& sample : branch) {
        new_samples.push_back({sample.position.x(), sample.position.y(),
                               WrapToPi(sample.travel_heading + pose_offset)});
        new_positions.push_back(sample.position);
    }
    const double new_intrusion =
        this->MaxSafeIntrusion(new_samples, esdf_map, footprint_model);
    const std::vector<PoseSample> old_samples =
        MincoXyCuspReshaper::SamplePolylinePoses(window_points,
                                                 kEsdfSampleSpacing);
    const double old_intrusion =
        this->MaxSafeIntrusion(old_samples, esdf_map, footprint_model);
    if (intrusion_record != nullptr) {
        *intrusion_record = new_intrusion;
    }
    // 相对判定：不得比原窗口几何更侵入（原路径本就侵入时不额外加严）
    if (new_intrusion > std::max(0.0, old_intrusion) + kIntrusionTolerance) {
        return false;
    }
    std::vector<Eigen::Vector2d> reference_positions;
    reference_positions.reserve(window_points.size());
    for (const TrajectoryPoint& point : window_points) {
        reference_positions.emplace_back(point.x, point.y);
    }
    return MincoXyCuspReshaper::MaxDeviation(new_positions,
                                             reference_positions) <=
           config_.cusp_reshape_max_deviation * (1.0 + 1e-9);
}

bool MincoXyCuspReshaper::ReshapeSide(
    int gear_index, bool front_side, double direction_sign, double arc_limit,
    const std::vector<TrajectoryPoint>& points, const ESDFMap& esdf_map,
    const VehicleFootprintModel& footprint_model,
    std::vector<TrajectoryPoint>* new_points,
    MincoXyReshapeWindowInfo* info) const {
    const double kappa_cap = this->KappaCap();
    const double kappa_max =
        std::tan(config_.max_steer_angle) / config_.wheelbase;
    const SideWindowStats trigger =
        MincoXyCuspReshaper::MeasureSide(points, front_side,
                                         config_.cusp_reshape_probe_arc);
    info->gear_index = gear_index;
    info->front_side = front_side;
    info->trigger_peak_ratio =
        (kappa_max > 0.0) ? trigger.peak / kappa_max : 0.0;
    const std::size_t count = points.size();
    const double pose_offset = (direction_sign < 0.0) ? M_PI : 0.0;
    std::ostringstream diagnostics;
    double window_arc = std::min(config_.cusp_reshape_probe_arc, arc_limit);
    int expansion_steps = 0;
    while (true) {
        const SideWindowStats stats =
            MincoXyCuspReshaper::MeasureSide(points, front_side, window_arc);
        const double kappa_arc =
            (stats.chord > kLengthEpsilon)
                ? 2.0 * std::sin(0.5 * std::abs(stats.turn)) / stats.chord
                : 0.0;
        info->window_arc = stats.arc;
        info->expansion_steps = expansion_steps;
        info->window_kappa_ratio =
            (kappa_max > 0.0) ? kappa_arc / kappa_max : 0.0;
        // 被替换的内部顶点区间：front 侧 [outer+1, count-2]，back 侧 [1, outer-1]
        const std::size_t interior_begin =
            front_side ? (stats.outer_index + 1) : 1;
        const std::size_t interior_end =
            front_side ? (count - 2) : (stats.outer_index - 1);
        const bool has_interior =
            front_side ? (stats.outer_index + 1 + 1 < count) : (stats.outer_index > 1);
        // 本轮窗口的构造搜索统计（供失败定位诊断）
        BranchSearchDiagnostics search_diagnostics;
        bool gate_rejected = false;
        if (has_interior && stats.chord > kLengthEpsilon) {
            // 分支按行驶方向取两端：前侧为"外层顶点→cusp"，后侧为"cusp→
            // 外层顶点"；两种情形在 maneuver 内的下标都沿行驶方向递增
            const std::size_t start_index =
                front_side ? stats.outer_index : 0;
            const std::size_t end_index =
                front_side ? (count - 1) : stats.outer_index;
            // 局部坐标系：分支起点为原点、起点行驶切向为 0
            const TrajectoryPoint& start_point = points[start_index];
            const TrajectoryPoint& end_point = points[end_index];
            const double start_heading =
                WrapToPi(start_point.theta + pose_offset);
            const double end_heading = WrapToPi(end_point.theta + pose_offset);
            const Eigen::Vector2d start_position(start_point.x,
                                                 start_point.y);
            const Eigen::Vector2d displacement =
                Rotate(Eigen::Vector2d(end_point.x, end_point.y) -
                           start_position,
                       -start_heading);
            const double delta_turn = WrapToPi(end_heading - start_heading);
            std::vector<Eigen::Vector2d> local_reference;
            for (std::size_t index = start_index;; ++index) {
                local_reference.push_back(
                    Rotate(Eigen::Vector2d(points[index].x, points[index].y) -
                               start_position,
                           -start_heading));
                if (index >= end_index) {
                    break;
                }
            }
            BranchShape shape;
            if (MincoXyCuspReshaper::SearchBranchShape(
                    displacement, delta_turn, kappa_cap, local_reference,
                    &shape, &search_diagnostics)) {
                const std::size_t interior_count =
                    (interior_end >= interior_begin)
                        ? (interior_end - interior_begin + 1)
                        : 0;
                const std::vector<BranchSample> local_samples =
                    MincoXyCuspReshaper::SampleBranch(
                        shape, static_cast<int>(interior_count) + 2);
                std::vector<BranchSample> world_samples;
                world_samples.reserve(local_samples.size());
                for (const BranchSample& sample : local_samples) {
                    BranchSample world;
                    world.position =
                        start_position + Rotate(sample.position, start_heading);
                    world.travel_heading =
                        WrapToPi(start_heading + sample.travel_heading);
                    world_samples.push_back(world);
                }
                std::vector<TrajectoryPoint> window_points;
                for (std::size_t index = start_index;; ++index) {
                    window_points.push_back(points[index]);
                    if (index >= end_index) {
                        break;
                    }
                }
                double intrusion = 0.0;
                if (!this->CandidateAcceptable(
                        world_samples, window_points, front_side,
                        direction_sign, esdf_map, footprint_model,
                        &intrusion)) {
                    // 族内有解析可行候选，但被偏离上限或 ESDF 无新增侵入门否决
                    gate_rejected = true;
                } else {
                    // 写回：内部顶点按等弧长采样替换（点数不变）
                    std::vector<TrajectoryPoint> replacement;
                    replacement.reserve(interior_count);
                    for (std::size_t k = 1; k + 1 < world_samples.size(); ++k) {
                        replacement.emplace_back(
                            world_samples[k].position.x(),
                            world_samples[k].position.y(),
                            WrapToPi(world_samples[k].travel_heading +
                                     pose_offset));
                    }
                    std::vector<TrajectoryPoint> updated = points;
                    for (std::size_t k = 0; k < interior_count; ++k) {
                        updated[interior_begin + k] = replacement[k];
                    }
                    *new_points = std::move(updated);
                    info->reshaped = true;
                    info->window_arc = stats.arc;
                    info->expansion_steps = expansion_steps;
                    info->window_kappa_ratio =
                        (kappa_max > 0.0) ? kappa_arc / kappa_max : 0.0;
                    info->achieved_peak_ratio =
                        (kappa_max > 0.0)
                            ? MincoXyCuspReshaper::PeakQuotient(world_samples) /
                                  kappa_max
                            : 0.0;
                    std::vector<Eigen::Vector2d> reference_positions;
                    for (const TrajectoryPoint& point : window_points) {
                        reference_positions.emplace_back(point.x, point.y);
                    }
                    std::vector<Eigen::Vector2d> sample_positions;
                    for (const BranchSample& sample : world_samples) {
                        sample_positions.push_back(sample.position);
                    }
                    info->max_deviation = MincoXyCuspReshaper::MaxDeviation(
                        sample_positions, reference_positions);
                    return true;
                }
            }
        }
        diagnostics << "w=" << stats.arc << "(karc_ratio="
                    << info->window_kappa_ratio
                    << ",cand=" << search_diagnostics.analytic_pass
                    << ",dev=" << search_diagnostics.min_rejected_deviation
                    << (gate_rejected ? ",gate_rejected" : "") << ") ";
        // 扩窗：受探针上限、调用方给定的弧长上界与允许的最大窗口限制
        const double window_limit =
            std::min(config_.cusp_reshape_max_window_arc, arc_limit);
        if (window_arc >= window_limit - kLengthEpsilon ||
            window_arc >= config_.cusp_reshape_max_window_arc -
                              kLengthEpsilon) {
            break;
        }
        window_arc = std::min(window_arc * kExpansionFactor, window_limit);
        ++expansion_steps;
    }
    info->reshaped = false;
    std::ostringstream summary;
    summary << "换挡点 " << gear_index << (front_side ? " 前侧" : " 后侧")
            << "：窗口穷尽（" << diagnostics.str() << "）仍无满足 |κ| ≤ "
            << kappa_cap << " 的可行构造（末档窗口弧一致曲率比 "
            << info->window_kappa_ratio << "，允许 "
            << config_.cusp_reshape_kappa_ratio << "；w 括注为 窗口弧长/"
            << "候选数/最小偏离）";
    info->failure_detail = summary.str();
    return false;
}

MincoXyReshapeResult MincoXyCuspReshaper::reshape(
    const Path& path, const ESDFMap& esdf_map,
    const VehicleFootprintModel& footprint_model) const {
    if (path.empty()) {
        throw std::invalid_argument("输入 Path 为空，无法重塑");
    }
    const std::vector<Maneuver>& maneuvers = path.getManeuvers();
    for (const Maneuver& maneuver : maneuvers) {
        if (maneuver.points.empty()) {
            throw std::invalid_argument("Maneuver 不含任何路径点");
        }
        if (maneuver.direction != Direction::FORWARD &&
            maneuver.direction != Direction::BACKWARD) {
            throw std::invalid_argument("路径含 PIVOT/UNKNOWN 方向段");
        }
        for (const TrajectoryPoint& point : maneuver.points) {
            if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
                !std::isfinite(point.theta)) {
                throw std::invalid_argument("路径点必须是有限值");
            }
        }
    }
    MincoXyReshapeResult result;
    // 输出初值为输入副本：失败时按"不做部分替换"退化为输入
    result.path = path;
    if (maneuvers.size() < 2) {
        return result;
    }
    const double kappa_cap = this->KappaCap();
    std::vector<std::vector<TrajectoryPoint>> updated(maneuvers.size());
    // 每个 maneuver 上已被重塑过的内部顶点区间（避免同段两侧窗口互相覆写）
    std::vector<std::size_t> modified_lo(maneuvers.size(), 0);
    std::vector<std::size_t> modified_hi(maneuvers.size(), 0);
    std::vector<bool> has_modified(maneuvers.size(), false);
    bool any_applied = false;
    std::vector<std::string> failures;
    for (std::size_t gear = 1; gear < maneuvers.size(); ++gear) {
        for (int side = 0; side < 2; ++side) {
            const bool front_side = (side == 0);
            const std::size_t index = front_side ? (gear - 1) : gear;
            const std::vector<TrajectoryPoint>& points =
                updated[index].empty() ? maneuvers[index].points
                                       : updated[index];
            const double direction_sign =
                (maneuvers[index].direction == Direction::FORWARD) ? 1.0 : -1.0;
            // 本侧窗口可用的弧长上界：该 maneuver 弧长，且窗口（含内部替换
            // 区间）不得伸入本段已被重塑的区域
            double arc_limit = 0.0;
            for (std::size_t k = 1; k < points.size(); ++k) {
                arc_limit += std::hypot(points[k].x - points[k - 1].x,
                                        points[k].y - points[k - 1].y);
            }
            if (has_modified[index]) {
                const std::size_t count = points.size();
                // 前侧窗口的内部区间从外层顶点+1 起，要求其大于已改区间上界；
                // 后侧窗口的内部区间到外层顶点−1 止，要求其小于已改区间下界
                const std::size_t boundary = front_side
                                                 ? (modified_hi[index] + 2)
                                                 : (modified_lo[index] - 1);
                double boundary_arc = 0.0;
                if (front_side) {
                    for (std::size_t k = count - 1;
                         k > boundary && k < count; --k) {
                        boundary_arc +=
                            std::hypot(points[k].x - points[k - 1].x,
                                       points[k].y - points[k - 1].y);
                    }
                } else {
                    for (std::size_t k = 1;
                         k <= boundary && k < count; ++k) {
                        boundary_arc +=
                            std::hypot(points[k].x - points[k - 1].x,
                                       points[k].y - points[k - 1].y);
                    }
                }
                arc_limit = std::min(arc_limit, boundary_arc);
            }
            const SideWindowStats stats = MincoXyCuspReshaper::MeasureSide(
                points, front_side, config_.cusp_reshape_probe_arc);
            if (stats.peak <= kappa_cap) {
                continue;
            }
            MincoXyReshapeWindowInfo info;
            std::vector<TrajectoryPoint> replaced;
            if (this->ReshapeSide(gear, front_side, direction_sign, arc_limit,
                                  points, esdf_map, footprint_model, &replaced,
                                  &info)) {
                updated[index] = std::move(replaced);
                any_applied = true;
                // 记录本侧已改区间的下标区间（窗口内部顶点）；
                // 弧长与下标同向：前侧从外层顶点到 cusp、后侧从 cusp 到外层顶点
                const std::size_t count = points.size();
                const SideWindowStats achieved =
                    MincoXyCuspReshaper::MeasureSide(points, front_side,
                                                     info.window_arc);
                const std::size_t outer = achieved.outer_index;
                const std::size_t lo = front_side ? (outer + 1) : 1;
                const std::size_t hi = front_side ? (count - 1) : (outer - 1);
                if (!has_modified[index]) {
                    modified_lo[index] = lo;
                    modified_hi[index] = hi;
                } else {
                    modified_lo[index] = std::min(modified_lo[index], lo);
                    modified_hi[index] = std::max(modified_hi[index], hi);
                }
                has_modified[index] = true;
                result.windows.push_back(info);
            } else {
                result.success = false;
                result.windows.push_back(info);
                failures.push_back(info.failure_detail);
            }
        }
    }
    if (any_applied && result.success) {
        std::vector<Maneuver>& output = result.path.getManeuvers();
        for (std::size_t i = 0; i < output.size(); ++i) {
            if (!updated[i].empty()) {
                output[i].points = std::move(updated[i]);
            }
        }
        result.path.finalize();
        result.applied = true;
    }
    std::ostringstream summary;
    for (const std::string& failure : failures) {
        summary << failure << "\n";
    }
    result.failure_detail = summary.str();
    return result;
}
}  // namespace apa_post_processor
