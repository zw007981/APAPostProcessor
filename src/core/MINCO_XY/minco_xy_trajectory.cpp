#include "minco_xy_trajectory.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "../MINCO_THETA_S/minco_theta_s_trajectory.h"

namespace apa_post_processor {
namespace {
// 求值时刻允许的端点越界容差：吸收上游按总时长采样时产生的浮点尾差
constexpr double kTimeOvershootTolerance = 1e-9;
// 方向签名只允许 ±1（前进/倒车）；PIVOT/UNKNOWN 不属于本路径建模范围
bool IsDirectionSign(double sign) {
    return sign == 1.0 || sign == -1.0;
}
// 对角块行的 (阶, τ, 符号) 模式，与 AssembleK 的块行布局一一对应：
// 首块的 6 行是起点 PVA + 本片末端 0/1/2 阶；非首块的前两行是与上一片的
// 3/4 阶导数连续性（取负号）、第 2/3 行是两端位置、后两行是末端 1/2 阶
void DiagonalRowPattern(int block_index, int row, int* order, double* tau,
                        double* sign) {
    if (block_index == 0) {
        *order = row % 3;
        *tau = (row < 3) ? 0.0 : 1.0;
        *sign = 1.0;
        return;
    }
    static constexpr int kOrders[6] = {3, 4, 0, 0, 1, 2};
    static constexpr double kTaus[6] = {0.0, 0.0, 0.0, 1.0, 1.0, 1.0};
    static constexpr double kSigns[6] = {-1.0, -1.0, 1.0, 1.0, 1.0, 1.0};
    *order = kOrders[row];
    *tau = kTaus[row];
    *sign = kSigns[row];
}
}  // namespace

MincoXyTrajectory::MincoXyTrajectory(double creep_speed)
    : creep_speed_(creep_speed) {
    if (!std::isfinite(creep_speed) || creep_speed <= 0.0) {
        throw std::invalid_argument("蠕行速度必须为正有限值");
    }
}

void MincoXyTrajectory::setTrajectory(
    const MincoXyBoundaryCondition& start, const MincoXyBoundaryCondition& end,
    const std::vector<MincoXyGearPoint>& gear_points,
    const std::vector<MincoXyManeuverInput>& maneuvers) {
    const int num_maneuvers = static_cast<int>(maneuvers.size());
    if (num_maneuvers < 1) {
        throw std::invalid_argument("至少需要一个 maneuver");
    }
    if (static_cast<int>(gear_points.size()) != num_maneuvers - 1) {
        throw std::invalid_argument("换挡点数量必须等于 maneuver 数减一");
    }
    if (!start.position.allFinite() || !std::isfinite(start.heading) ||
        !end.position.allFinite() || !std::isfinite(end.heading)) {
        throw std::invalid_argument("首末边界必须是有限值");
    }
    if (!IsDirectionSign(start.direction_sign) ||
        !IsDirectionSign(end.direction_sign)) {
        throw std::invalid_argument("首末边界的方向签名必须是 ±1");
    }
    if (start.direction_sign != maneuvers.front().direction_sign ||
        end.direction_sign != maneuvers.back().direction_sign) {
        throw std::invalid_argument("首末边界方向签名必须与首末 maneuver 一致");
    }
    for (int i = 0; i < num_maneuvers; ++i) {
        const MincoXyManeuverInput& maneuver = maneuvers[i];
        if (maneuver.num_pieces < 1) {
            throw std::invalid_argument("片数必须不小于 1");
        }
        if (static_cast<int>(maneuver.waypoints.size()) !=
            maneuver.num_pieces - 1) {
            throw std::invalid_argument("内部路径点数量必须等于片数减一");
        }
        if (!std::isfinite(maneuver.duration) || maneuver.duration <= 0.0) {
            throw std::invalid_argument("段时长必须为正有限值");
        }
        if (!IsDirectionSign(maneuver.direction_sign)) {
            throw std::invalid_argument("maneuver 的方向签名必须是 ±1");
        }
        if (i > 0 && maneuver.direction_sign != -maneuvers[i - 1].direction_sign) {
            throw std::invalid_argument("相邻 maneuver 的方向签名必须相反");
        }
        for (const Eigen::Vector2d& waypoint : maneuver.waypoints) {
            if (!waypoint.allFinite()) {
                throw std::invalid_argument("内部路径点必须是有限值");
            }
        }
    }
    for (const MincoXyGearPoint& gear : gear_points) {
        if (!gear.position.allFinite() || !std::isfinite(gear.heading)) {
            throw std::invalid_argument("换挡点必须是有限值");
        }
    }
    // 输入校验已全部前置，K(T) 的块行布局在正片时长下结构性非奇异，
    // 故装配循环没有可抛异常的路径；即使块奇异守卫理论上被触发，
    // 部分填充状态也不会污染后续调用（成员会被下一次成功装配覆盖）
    durations_.resize(num_maneuvers);
    num_pieces_.resize(num_maneuvers);
    direction_signs_.resize(num_maneuvers);
    coeffs_x_.resize(num_maneuvers);
    coeffs_y_.resize(num_maneuvers);
    solvers_.resize(num_maneuvers);
    cumulative_durations_.assign(num_maneuvers + 1, 0.0);
    std::vector<double> piece_durations;
    for (int i = 0; i < num_maneuvers; ++i) {
        const MincoXyManeuverInput& maneuver = maneuvers[i];
        const double piece_duration =
            maneuver.duration / static_cast<double>(maneuver.num_pieces);
        piece_durations.assign(static_cast<std::size_t>(maneuver.num_pieces),
                               piece_duration);
        const CreepState maneuver_start =
            (i == 0) ? this->BoundaryCreepState(start)
                     : this->GearCreepState(gear_points[i - 1], -1.0);
        const CreepState maneuver_end =
            (i == num_maneuvers - 1)
                ? this->BoundaryCreepState(end)
                : this->GearCreepState(gear_points[i], 1.0);
        MincoXyTrajectory::AssembleK(piece_durations, k_lower_, k_diagonal_,
                                     k_upper_);
        solvers_[i].factorize(k_lower_, k_diagonal_, k_upper_);
        rhs_merged_.resize(COEFFS_PER_PIECE, 2 * maneuver.num_pieces);
        MincoXyTrajectory::AssembleRhs(maneuver_start, maneuver_end,
                                       maneuver.waypoints, &rhs_merged_);
        const MincoXyCoeffMatrix coeffs = solvers_[i].solve(rhs_merged_);
        coeffs_x_[i] = coeffs.leftCols(maneuver.num_pieces);
        coeffs_y_[i] = coeffs.rightCols(maneuver.num_pieces);
        durations_[i] = maneuver.duration;
        num_pieces_[i] = maneuver.num_pieces;
        direction_signs_[i] = maneuver.direction_sign;
        cumulative_durations_[i + 1] = cumulative_durations_[i] +
                                       maneuver.duration;
    }
}

Eigen::Vector2d MincoXyTrajectory::evaluate(double t, int order) const {
    this->checkEvaluable(order);
    const int maneuver_index = this->locateManeuver(t);
    const double piece_duration = this->pieceDuration(maneuver_index);
    const double local_time =
        std::min(std::max(t - cumulative_durations_[maneuver_index], 0.0),
                 durations_[maneuver_index]);
    const int piece_index =
        std::min(static_cast<int>(local_time / piece_duration),
                 num_pieces_[maneuver_index] - 1);
    const double piece_local_time =
        local_time - piece_index * piece_duration;
    const auto basis = MincoXyTrajectory::DerivativeBasisRow(
        std::min(piece_local_time / piece_duration, 1.0), order,
        piece_duration);
    return {basis.dot(coeffs_x_[maneuver_index].col(piece_index)),
            basis.dot(coeffs_y_[maneuver_index].col(piece_index))};
}

Eigen::Vector2d MincoXyTrajectory::evaluatePiece(int maneuver_index,
                                                 int piece_index,
                                                 double local_time,
                                                 int order) const {
    this->checkEvaluable(order);
    const std::size_t maneuver = this->ManeuverIndex(maneuver_index);
    if (piece_index < 0 || piece_index >= num_pieces_[maneuver]) {
        throw std::out_of_range("片索引越界");
    }
    const double piece_duration = this->pieceDuration(maneuver_index);
    const double clamped_time =
        std::min(std::max(local_time, 0.0), piece_duration);
    const auto basis =
        MincoXyTrajectory::DerivativeBasisRow(clamped_time / piece_duration,
                                              order, piece_duration);
    return {basis.dot(coeffs_x_[maneuver].col(piece_index)),
            basis.dot(coeffs_y_[maneuver].col(piece_index))};
}

int MincoXyTrajectory::numManeuvers() const {
    return static_cast<int>(durations_.size());
}

int MincoXyTrajectory::numPieces(int maneuver_index) const {
    return num_pieces_[this->ManeuverIndex(maneuver_index)];
}

double MincoXyTrajectory::maneuverDuration(int maneuver_index) const {
    return durations_[this->ManeuverIndex(maneuver_index)];
}

double MincoXyTrajectory::pieceDuration(int maneuver_index) const {
    const std::size_t maneuver = this->ManeuverIndex(maneuver_index);
    return durations_[maneuver] / static_cast<double>(num_pieces_[maneuver]);
}

double MincoXyTrajectory::maneuverStartTime(int maneuver_index) const {
    return cumulative_durations_[this->ManeuverIndex(maneuver_index)];
}

double MincoXyTrajectory::totalDuration() const {
    return cumulative_durations_.empty() ? 0.0 : cumulative_durations_.back();
}

double MincoXyTrajectory::directionSign(int maneuver_index) const {
    return direction_signs_[this->ManeuverIndex(maneuver_index)];
}

const MincoXyCoeffMatrix& MincoXyTrajectory::coeffsX(int maneuver_index) const {
    return coeffs_x_[this->ManeuverIndex(maneuver_index)];
}

const MincoXyCoeffMatrix& MincoXyTrajectory::coeffsY(int maneuver_index) const {
    return coeffs_y_[this->ManeuverIndex(maneuver_index)];
}

double MincoXyTrajectory::creepSpeed() const {
    return creep_speed_;
}

MincoXyJerkTerms MincoXyTrajectory::jerkTerms() const {
    if (this->numManeuvers() == 0) {
        throw std::logic_error("MincoXyTrajectory 尚未构建轨迹");
    }
    MincoXyJerkTerms terms;
    terms.gradients.x.resize(static_cast<std::size_t>(this->numManeuvers()));
    terms.gradients.y.resize(static_cast<std::size_t>(this->numManeuvers()));
    terms.gradients.durations.assign(static_cast<std::size_t>(this->numManeuvers()),
                                     0.0);
    for (int i = 0; i < this->numManeuvers(); ++i) {
        const std::size_t maneuver = static_cast<std::size_t>(i);
        const double piece_duration = this->pieceDuration(i);
        const int num_pieces = num_pieces_[maneuver];
        // T⁵ 与 1/T⁵ 保留 std::pow：该因子直接进入代价函数，乘法形式的
        // 1 ulp 级差异会翻转 L-BFGS 收敛路径（与 θ-s 路径同一约定）
        const double inverse_t5 = 1.0 / std::pow(piece_duration, 5);
        terms.gradients.x[maneuver] =
            MincoXyCoeffMatrix::Zero(COEFFS_PER_PIECE, num_pieces);
        terms.gradients.y[maneuver] =
            MincoXyCoeffMatrix::Zero(COEFFS_PER_PIECE, num_pieces);
        double duration_gradient = 0.0;
        for (int dim = 0; dim < 2; ++dim) {
            const MincoXyCoeffMatrix& coeffs =
                (dim == 0) ? coeffs_x_[maneuver] : coeffs_y_[maneuver];
            MincoXyCoeffMatrix& gradient = (dim == 0) ? terms.gradients.x[maneuver]
                                                      : terms.gradients.y[maneuver];
            for (int piece = 0; piece < num_pieces; ++piece) {
                const double c3 = coeffs(3, piece);
                const double c4 = coeffs(4, piece);
                const double c5 = coeffs(5, piece);
                const double quadratic = 36.0 * c3 * c3 + 192.0 * c4 * c4 +
                                         720.0 * c5 * c5 +
                                         144.0 * c3 * c4 +
                                         240.0 * c3 * c5 +
                                         720.0 * c4 * c5;
                terms.cost += quadratic * inverse_t5;
                gradient(3, piece) = inverse_t5 * (72.0 * c3 + 144.0 * c4 +
                                                   240.0 * c5);
                gradient(4, piece) = inverse_t5 * (144.0 * c3 + 384.0 * c4 +
                                                   720.0 * c5);
                gradient(5, piece) = inverse_t5 * (240.0 * c3 + 720.0 * c4 +
                                                   1440.0 * c5);
                // 归一化基口径下的显式时长梯度：∂(Q/δT⁵)/∂δT·(1/M)
                duration_gradient -= 5.0 * quadratic * inverse_t5 /
                                     piece_duration /
                                     static_cast<double>(num_pieces);
            }
        }
        terms.gradients.durations[maneuver] = duration_gradient;
    }
    return terms;
}

MincoXyAdjointGradients MincoXyTrajectory::propagateAdjoint(
    const std::vector<MincoXyCoeffMatrix>& gradient_x,
    const std::vector<MincoXyCoeffMatrix>& gradient_y) const {
    if (this->numManeuvers() == 0) {
        throw std::logic_error("MincoXyTrajectory 尚未构建轨迹");
    }
    if (static_cast<int>(gradient_x.size()) != this->numManeuvers() ||
        static_cast<int>(gradient_y.size()) != this->numManeuvers()) {
        throw std::invalid_argument("∂J/∂c 的 maneuver 数量与轨迹不一致");
    }
    const int num_maneuvers = this->numManeuvers();
    // 逐 maneuver 求 K(T)^{-T}∂J/∂c：x/y 两个分量共享同一份块 LU 分解，
    // 右端项拼接为 6×2M_i 一次转置求解
    std::vector<MincoXyCoeffMatrix> adjoints_x(
        static_cast<std::size_t>(num_maneuvers));
    std::vector<MincoXyCoeffMatrix> adjoints_y(
        static_cast<std::size_t>(num_maneuvers));
    MincoXyCoeffMatrix merged;
    MincoXyAdjointGradients result;
    result.waypoints.resize(static_cast<std::size_t>(num_maneuvers));
    result.durations.assign(static_cast<std::size_t>(num_maneuvers), 0.0);
    if (num_maneuvers > 1) {
        result.gear_positions.resize(static_cast<std::size_t>(num_maneuvers - 1));
        result.gear_velocities.resize(static_cast<std::size_t>(num_maneuvers - 1));
        result.gear_accelerations.resize(
            static_cast<std::size_t>(num_maneuvers - 1));
    }
    for (int i = 0; i < num_maneuvers; ++i) {
        const std::size_t maneuver = static_cast<std::size_t>(i);
        const int num_pieces = num_pieces_[maneuver];
        if (gradient_x[maneuver].rows() != COEFFS_PER_PIECE ||
            gradient_x[maneuver].cols() != num_pieces ||
            gradient_y[maneuver].rows() != COEFFS_PER_PIECE ||
            gradient_y[maneuver].cols() != num_pieces) {
            throw std::invalid_argument("∂J/∂c 的形状与轨迹不一致");
        }
        merged.resize(COEFFS_PER_PIECE, 2 * num_pieces);
        merged.leftCols(num_pieces) = gradient_x[maneuver];
        merged.rightCols(num_pieces) = gradient_y[maneuver];
        const MincoXyCoeffMatrix adjoint = solvers_[maneuver].solveTranspose(merged);
        adjoints_x[maneuver] = adjoint.leftCols(num_pieces);
        adjoints_y[maneuver] = adjoint.rightCols(num_pieces);
    }
    for (int i = 0; i < num_maneuvers; ++i) {
        const std::size_t maneuver = static_cast<std::size_t>(i);
        const int num_pieces = num_pieces_[maneuver];
        const MincoXyCoeffMatrix& adjoint_x = adjoints_x[maneuver];
        const MincoXyCoeffMatrix& adjoint_y = adjoints_y[maneuver];
        // 每个内部路径点在右端项中出现两次：本片末位置 + 下片首位置
        result.waypoints[maneuver].resize(
            static_cast<std::size_t>(std::max(num_pieces - 1, 0)));
        for (int index = 0; index + 1 < num_pieces; ++index) {
            result.waypoints[maneuver][static_cast<std::size_t>(index)] = {
                adjoint_x(3, index) + adjoint_x(2, index + 1),
                adjoint_y(3, index) + adjoint_y(2, index + 1)};
        }
        // 段时长梯度：K 的每个非零行都是某片某阶导数的基函数行，其对
        // 片时长的偏导为 -(阶/δT)·行本身，故按三条块对角线的非零行枚举
        const double piece_duration = this->pieceDuration(i);
        const auto accumulate_row_part = [&](const MincoXyCoeffMatrix& coeffs,
                                             int piece, int order, double tau,
                                             double sign,
                                             double* derivative) {
            const auto basis = MincoXyTrajectory::DerivativeBasisRow(
                tau, order, piece_duration);
            const double scale =
                -static_cast<double>(order) / piece_duration;
            *derivative += scale * sign * basis.dot(coeffs.col(piece));
        };
        double duration_total = 0.0;
        for (int block = 0; block < num_pieces; ++block) {
            for (int row = 0; row < COEFFS_PER_PIECE; ++row) {
                double derivative_x = 0.0;
                double derivative_y = 0.0;
                int order = 0;
                double tau = 0.0;
                double sign = 1.0;
                DiagonalRowPattern(block, row, &order, &tau, &sign);
                accumulate_row_part(coeffs_x_[maneuver], block, order, tau, sign,
                                    &derivative_x);
                accumulate_row_part(coeffs_y_[maneuver], block, order, tau, sign,
                                    &derivative_y);
                // 下对角块（上一片，仅 block>0 的行 0/1，阶 3/4、τ=1）
                if (block > 0 && row < 2) {
                    const int lower_order = (row == 0) ? 3 : 4;
                    accumulate_row_part(coeffs_x_[maneuver], block - 1,
                                        lower_order, 1.0, 1.0, &derivative_x);
                    accumulate_row_part(coeffs_y_[maneuver], block - 1,
                                        lower_order, 1.0, 1.0, &derivative_y);
                }
                // 上对角块（下一片，仅 block+1<M 的行 4/5，阶 1/2、τ=0，负号）
                if (block + 1 < num_pieces && row >= 4) {
                    const int upper_order = (row == 4) ? 1 : 2;
                    accumulate_row_part(coeffs_x_[maneuver], block + 1,
                                        upper_order, 0.0, -1.0, &derivative_x);
                    accumulate_row_part(coeffs_y_[maneuver], block + 1,
                                        upper_order, 0.0, -1.0, &derivative_y);
                }
                duration_total += adjoint_x(row, block) * derivative_x +
                                  adjoint_y(row, block) * derivative_y;
            }
        }
        result.durations[maneuver] =
            -duration_total / static_cast<double>(num_pieces);
        if (i + 1 < num_maneuvers) {
            const MincoXyCoeffMatrix& next_adjoint_x = adjoints_x[maneuver + 1];
            const MincoXyCoeffMatrix& next_adjoint_y = adjoints_y[maneuver + 1];
            // 换挡位置：前侧 maneuver 末位置（末片行 3）+ 后侧 maneuver
            // 首位置（首片行 0——首块的块行布局是起点 PVA，位置在第 0 行；
            // 与内部片的位置行 2 不同，见 AssembleK）
            result.gear_positions[maneuver] = {
                adjoint_x(3, num_pieces - 1) + next_adjoint_x(0, 0),
                adjoint_y(3, num_pieces - 1) + next_adjoint_y(0, 0)};
            // 换挡速度：前侧末速度为 +v^g、后侧首速度为 -v^g（式 71）
            result.gear_velocities[maneuver] = {
                adjoint_x(4, num_pieces - 1) - next_adjoint_x(1, 0),
                adjoint_y(4, num_pieces - 1) - next_adjoint_y(1, 0)};
            // 换挡边界加速度：a^g 以同一值同号进入两侧右端项（末片行 5
            // + 下段首片行 2）
            result.gear_accelerations[maneuver] = {
                adjoint_x(5, num_pieces - 1) + next_adjoint_x(2, 0),
                adjoint_y(5, num_pieces - 1) + next_adjoint_y(2, 0)};
        }
    }
    return result;
}

Eigen::Matrix<double, 1, MincoXyTrajectory::COEFFS_PER_PIECE>
MincoXyTrajectory::DerivativeBasisRow(double tau_norm, int order,
                                      double duration) {
    Eigen::Matrix<double, 1, COEFFS_PER_PIECE> row =
        Eigen::Matrix<double, 1, COEFFS_PER_PIECE>::Zero();
    // 实时间 order 阶导数基行：k>=order 时取
    // k!/(k-order)!·τ^(k-order)/T^order
    double falling = 1.0;
    for (int k = 1; k <= order; ++k) {
        falling *= static_cast<double>(k);
    }
    double tau_power = 1.0;
    // T^order 保留 std::pow：K(T) 装配的高阶导数行对 1 ulp 级差异敏感
    const double duration_power = std::pow(duration, order);
    for (int k = order; k < COEFFS_PER_PIECE; ++k) {
        row[k] = falling * tau_power / duration_power;
        falling *= static_cast<double>(k + 1) /
                   static_cast<double>(k + 1 - order);
        tau_power *= tau_norm;
    }
    return row;
}

double MincoXyTrajectory::GearAngleGradient(
    double creep_speed, double gear_heading,
    const Eigen::Vector2d& velocity_gradient) {
    // 式 72：极坐标参数化 v^g=v̄·u(θ^g) 的链式法则
    return creep_speed * (-std::sin(gear_heading) * velocity_gradient.x() +
                          std::cos(gear_heading) * velocity_gradient.y());
}

double MincoXyTrajectory::GearAngleGradientComposed(
    double creep_speed, double gear_heading, double cusp_curvature,
    const Eigen::Vector2d& velocity_gradient,
    const Eigen::Vector2d& accel_gradient) {
    // 派生边界加速度的链式项：∂a^g/∂θ^g = κ*·v̄²·(−u(θ^g))
    const double scale = cusp_curvature * creep_speed * creep_speed;
    return GearAngleGradient(creep_speed, gear_heading, velocity_gradient) -
           scale * (std::cos(gear_heading) * accel_gradient.x() +
                    std::sin(gear_heading) * accel_gradient.y());
}

double MincoXyTrajectory::TauToDuration(double tau) {
    // 式 73 的虚拟时间映射与 MINCO_THETA_S 共用同一份实现，不重复实现
    return MincoThetaSTrajectory::TauToDuration(tau);
}

double MincoXyTrajectory::DurationToTau(double duration) {
    return MincoThetaSTrajectory::DurationToTau(duration);
}

double MincoXyTrajectory::TauToDurationDerivative(double tau) {
    return MincoThetaSTrajectory::TauToDurationDerivative(tau);
}

double MincoXyTrajectory::DurationToTauDerivative(double duration) {
    return MincoThetaSTrajectory::DurationToTauDerivative(duration);
}

void MincoXyTrajectory::AssembleK(
    const std::vector<double>& piece_durations,
    std::vector<BlockTridiagonalSolver::Block>& lower,
    std::vector<BlockTridiagonalSolver::Block>& diagonal,
    std::vector<BlockTridiagonalSolver::Block>& upper) {
    const int num_pieces = static_cast<int>(piece_durations.size());
    lower.clear();
    diagonal.clear();
    upper.clear();
    diagonal.reserve(piece_durations.size());
    if (num_pieces > 1) {
        lower.reserve(piece_durations.size() - 1);
        upper.reserve(piece_durations.size() - 1);
    }
    for (int piece = 0; piece < num_pieces; ++piece) {
        const double piece_duration = piece_durations[piece];
        BlockTridiagonalSolver::Block diag =
            BlockTridiagonalSolver::Block::Zero();
        if (piece == 0) {
            // 首片：起点 PVA + 本片末端位置/1/2 阶导数（M=1 时即末端 PVA）
            diag.row(0) =
                MincoXyTrajectory::DerivativeBasisRow(0.0, 0, piece_duration);
            diag.row(1) =
                MincoXyTrajectory::DerivativeBasisRow(0.0, 1, piece_duration);
            diag.row(2) =
                MincoXyTrajectory::DerivativeBasisRow(0.0, 2, piece_duration);
            diag.row(3) =
                MincoXyTrajectory::DerivativeBasisRow(1.0, 0, piece_duration);
            diag.row(4) =
                MincoXyTrajectory::DerivativeBasisRow(1.0, 1, piece_duration);
            diag.row(5) =
                MincoXyTrajectory::DerivativeBasisRow(1.0, 2, piece_duration);
        } else {
            // 其余片：与上一片的 3/4 阶导数连续性（取负号）+ 两端位置 +
            // 末端 1/2 阶导数；该排列保证全部主对角块非奇异
            diag.row(0) =
                -MincoXyTrajectory::DerivativeBasisRow(0.0, 3, piece_duration);
            diag.row(1) =
                -MincoXyTrajectory::DerivativeBasisRow(0.0, 4, piece_duration);
            diag.row(2) =
                MincoXyTrajectory::DerivativeBasisRow(0.0, 0, piece_duration);
            diag.row(3) =
                MincoXyTrajectory::DerivativeBasisRow(1.0, 0, piece_duration);
            diag.row(4) =
                MincoXyTrajectory::DerivativeBasisRow(1.0, 1, piece_duration);
            diag.row(5) =
                MincoXyTrajectory::DerivativeBasisRow(1.0, 2, piece_duration);
        }
        diagonal.push_back(diag);
    }
    for (int piece = 0; piece + 1 < num_pieces; ++piece) {
        // 下对角块：上一片末端 3/4 阶导数（连续性的正半部分）
        BlockTridiagonalSolver::Block low = BlockTridiagonalSolver::Block::Zero();
        low.row(0) = MincoXyTrajectory::DerivativeBasisRow(
            1.0, 3, piece_durations[piece]);
        low.row(1) = MincoXyTrajectory::DerivativeBasisRow(
            1.0, 4, piece_durations[piece]);
        lower.push_back(low);
        // 上对角块：下一片起点 1/2 阶导数（连续性的负半部分）
        BlockTridiagonalSolver::Block up = BlockTridiagonalSolver::Block::Zero();
        up.row(4) = -MincoXyTrajectory::DerivativeBasisRow(
            0.0, 1, piece_durations[piece + 1]);
        up.row(5) = -MincoXyTrajectory::DerivativeBasisRow(
            0.0, 2, piece_durations[piece + 1]);
        upper.push_back(up);
    }
}

void MincoXyTrajectory::AssembleRhs(
    const CreepState& start, const CreepState& end,
    const std::vector<Eigen::Vector2d>& waypoints,
    MincoXyCoeffMatrix* rhs_merged) {
    const int num_pieces = static_cast<int>(waypoints.size()) + 1;
    rhs_merged->setZero();
    for (int dim = 0; dim < 2; ++dim) {
        // 左半为 x 分量、右半为 y 分量，与 CoeffMatrix 的列切分一致
        auto rhs = rhs_merged->middleCols(dim * num_pieces, num_pieces);
        rhs(0, 0) = start.position(dim);
        rhs(1, 0) = start.velocity(dim);
        rhs(2, 0) = start.acceleration(dim);
        if (num_pieces == 1) {
            rhs(3, 0) = end.position(dim);
            rhs(4, 0) = end.velocity(dim);
            rhs(5, 0) = end.acceleration(dim);
            continue;
        }
        rhs(3, 0) = waypoints[0](dim);
        for (int piece = 1; piece + 1 < num_pieces; ++piece) {
            rhs(2, piece) = waypoints[piece - 1](dim);
            rhs(3, piece) = waypoints[piece](dim);
        }
        rhs(2, num_pieces - 1) = waypoints[num_pieces - 2](dim);
        rhs(3, num_pieces - 1) = end.position(dim);
        rhs(4, num_pieces - 1) = end.velocity(dim);
        rhs(5, num_pieces - 1) = end.acceleration(dim);
    }
}

MincoXyTrajectory::CreepState MincoXyTrajectory::BoundaryCreepState(
    const MincoXyBoundaryCondition& boundary) const {
    CreepState state;
    state.position = boundary.position;
    state.velocity =
        boundary.direction_sign * creep_speed_ *
        Eigen::Vector2d(std::cos(boundary.heading), std::sin(boundary.heading));
    state.acceleration = Eigen::Vector2d::Zero();
    return state;
}

MincoXyTrajectory::CreepState MincoXyTrajectory::GearCreepState(
    const MincoXyGearPoint& gear, double side) const {
    CreepState state;
    state.position = gear.position;
    state.velocity = side * creep_speed_ *
                     Eigen::Vector2d(std::cos(gear.heading),
                                     std::sin(gear.heading));
    // 换挡边界加速度由 cusp 目标曲率派生：a^g=κ*·v̄²·u⊥(θ^g)
    // （u⊥(θ)=(-sinθ, cosθ) 为左法向）——两侧 maneuver 以同一值进入右端
    // 项，κ(cusp)=η(a^g×v^g)/v̄³=κ* 严格成立（η 与 σ̇ 同时反号）。
    // κ*=0 时退化为旧的钉零行为
    state.acceleration = gear.cusp_curvature * creep_speed_ * creep_speed_ *
                         Eigen::Vector2d(-std::sin(gear.heading),
                                         std::cos(gear.heading));
    return state;
}

std::size_t MincoXyTrajectory::ManeuverIndex(int maneuver_index) const {
    if (maneuver_index < 0 || maneuver_index >= this->numManeuvers()) {
        throw std::out_of_range("maneuver 索引越界");
    }
    return static_cast<std::size_t>(maneuver_index);
}

void MincoXyTrajectory::checkEvaluable(int order) const {
    if (this->numManeuvers() == 0) {
        throw std::logic_error("MincoXyTrajectory 尚未构建轨迹");
    }
    if (order < 0 || order >= COEFFS_PER_PIECE) {
        throw std::invalid_argument("求导阶数必须在 [0, 5] 内");
    }
}

int MincoXyTrajectory::locateManeuver(double t) const {
    const double total = this->totalDuration();
    if (t < -kTimeOvershootTolerance || t > total + kTimeOvershootTolerance) {
        throw std::out_of_range("求值时刻超出轨迹时间范围");
    }
    const double clamped = std::min(std::max(t, 0.0), total);
    // upper_bound 找到首个累计时刻严格大于 t 的位置，其前一段即所属
    // maneuver；t 恰好落在段交接点时取后一段（位置与二阶导连续）
    const auto it = std::upper_bound(cumulative_durations_.begin(),
                                     cumulative_durations_.end(), clamped);
    const int index =
        static_cast<int>(std::distance(cumulative_durations_.begin(), it)) - 1;
    return std::min(index, this->numManeuvers() - 1);
}
}  // namespace apa_post_processor
