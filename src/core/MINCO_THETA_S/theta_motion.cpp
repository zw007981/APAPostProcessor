#include "theta_motion.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

#include "bicycle_kinematics_extractor.h"

namespace apa_post_processor::theta_motion {
namespace {
using Real = long double;
using Root = std::pair<Real, int>;
using Roots = std::vector<Root>;
using Range = std::pair<Real, Real>;
using Controls = std::array<Range, 9>;
constexpr Real ROUND = 1e-8L;
constexpr Real PRECISION = std::numeric_limits<Real>::epsilon();

// 用实际系数尺度判别消去误差，不能用固定速度阈值判断停车。
Real Norm(const Series& series) {
    Real norm = 0;
    for (const auto value : series) {
        if (!std::isfinite(value)) {
            throw std::invalid_argument("非有限多项式系数");
        }
        norm += std::abs(value);
    }
    return norm;
}

// 在片内归一化时刻按降幂递推求值。
Real Value(const Series& series, Real u) {
    Real value = series.back();
    for (int i = 3; i >= 0; --i) {
        value = value * u + series[i];
    }
    return value;
}

// 对片内坐标求导，实际时间缩放由调用方处理。
Series Derivative(const Series& series) {
    return {series[1], 2 * series[2], 3 * series[3], 4 * series[4], 0};
}

// 已知起末速度和加速度为零时按两条等式恢复边界。
// 任意低速点不得进入此分支。
void Restore(Series& series, int left, int right) {
    const auto original = series;
    if (left) {
        series[0] = 0;
    }
    if (left == 2) {
        series[1] = 0;
    }
    if (right == 1) {
        series[4] = -series[0] - series[1] - series[2] - series[3];
    }
    if (right == 2) {
        series[3] = -4 * series[0] - 3 * series[1] - 2 * series[2];
        series[4] = 3 * series[0] + 2 * series[1] + series[2];
    }
    const Real bound =
        2048 * std::numeric_limits<double>::epsilon() * Norm(original);
    for (int i = 0; i < 5; ++i) {
        if (std::abs(original[i] - series[i]) > bound) {
            throw std::domain_error("声明的停车边界与分片不一致");
        }
    }
}

// 在导数根划分的每个单调开区间最多有一个简单根。
// 端点和驻点单独检验，重数等于导数根重数加一。
Roots Locate(const Series& series) {
    const Real norm = Norm(series);
    Roots roots;
    roots.reserve(4);
    const auto derivative = Derivative(series);
    if (Norm(derivative) == 0) {
        return roots;
    }
    const auto critical = Locate(derivative);
    Real previous = 0;
    Real value = 0;
    const auto visit = [&](Real point, int multiplicity) {
        const Real next = Value(series, point);
        if (next == 0) {
            roots.emplace_back(point, multiplicity + 1);
        } else if (std::abs(next) <= 64 * PRECISION * norm) {
            throw std::domain_error("近重根不可判定");
        } else if (value != 0 && std::signbit(value) != std::signbit(next)) {
            Real lo = previous;
            Real hi = point;
            for (int k = 0; k < 80; ++k) {
                const Real mid = (lo + hi) / 2;
                const Real sample = Value(series, mid);
                if (sample == 0) {
                    lo = hi = mid;
                    break;
                }
                if (std::signbit(sample) == std::signbit(value)) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            roots.emplace_back((lo + hi) / 2, 1);
        }
        previous = point;
        value = next;
    };
    if (critical.empty() || critical.front().first != 0) {
        visit(0, 0);
    }
    for (const auto& [point, multiplicity] : critical) {
        visit(point, multiplicity);
    }
    if (critical.empty() || critical.back().first != 1) {
        visit(1, 0);
    }
    return roots;
}

// 综合除法返回商。只有余项能确认为零时才消去该因子。
Series Divide(const Series& p, Real root) {
    Series quotient{};
    for (int i = 3; i >= 0; --i) {
        quotient[i] = p[i + 1] + root * quotient[i + 1];
    }
    return quotient;
}

// 约分后的v和r仍按归一化时间求导，最后除以真实片时长。
Steering Limit(const Rates& reduced, Real u, Real wheelbase) {
    const Real v = Value(reduced.v, u);
    const Real y = wheelbase * Value(reduced.yaw, u);
    const Real dv = Value(Derivative(reduced.v), u);
    const Real dy = wheelbase * Value(Derivative(reduced.yaw), u);
    if (v == 0) {
        throw std::domain_error("转角极限未定义");
    }
    return {static_cast<double>(std::atan(y / v)),
            static_cast<double>((dy * v - y * dv) / (v * v + y * y) /
                                reduced.duration)};
}

// 记录所有根及单侧符号，包括与期望方向不一致的根。
Rates Reduce(const Rates& input, const Roots& roots, Real wheelbase,
             Evidence& evidence) {
    Rates reduced = input;
    for (const auto& [u, order] : roots) {
        auto derivative = input.v;
        for (int i = 0; i < order; ++i) {
            derivative = Derivative(derivative);
        }
        const Real slope = Value(derivative, u);
        if (std::abs(slope) <= 64 * PRECISION * Norm(derivative)) {
            throw std::domain_error("根阶次不确定");
        }
        const int sign = slope > 0 ? 1 : -1;
        Zero event;
        event.u = static_cast<double>(u);
        event.order = order;
        event.before = u == 0 ? 0 : (order % 2 ? -sign : sign);
        event.after = u == 1 ? 0 : sign;
        if (u > 0 && u < 1) {
            event.kind = order % 2 ? EventKind::REVERSAL : EventKind::TOUCH;
        }
        int common = 0;
        for (; common < order; ++common) {
            const Real remainder = Value(reduced.yaw, u);
            if (remainder != 0) {
                if (std::abs(remainder) <= 64 * PRECISION * Norm(reduced.yaw)) {
                    throw std::domain_error("公共零因子不确定");
                }
                break;
            }
            reduced.v = Divide(reduced.v, u);
            reduced.yaw = Divide(reduced.yaw, u);
        }
        event.removable = common == order;
        if (event.removable) {
            event.limit = Limit(reduced, u, wheelbase);
        }
        evidence.zeros.push_back(event);
    }
    return reduced;
}

// 以下区间四则运算逐次向外舍入，包住基变换和细分误差。
Range Widen(Real low, Real high) {
    constexpr Real INF = std::numeric_limits<Real>::infinity();
    return {std::nextafter(low, -INF), std::nextafter(high, INF)};
}

// 逐端点累加并向外扩展。
Range Add(Range a, Range b) {
    return Widen(a.first + b.first, a.second + b.second);
}

// 覆盖四种端点组合。
Range Multiply(Range a, Range b) {
    const auto bounds = std::minmax({a.first * b.first, a.first * b.second,
                                     a.second * b.first, a.second * b.second});
    return Widen(bounds.first, bounds.second);
}

// 用点区间处理有符号尺度。
Range Scale(Range a, Real factor) { return Multiply(a, {factor, factor}); }

// 将最高八次幂基统一升阶到八次Bernstein基。
Controls Bernstein(const Controls& coefficients) {
    constexpr std::array<int, 9> CHOOSE{1, 8, 28, 56, 70, 56, 28, 8, 1};
    Controls result{};
    for (int i = 0; i <= 8; ++i) {
        int binomial = 1;
        for (int j = 0; j <= i; ++j) {
            const Real ratio = static_cast<Real>(binomial) / CHOOSE[j];
            result[i] =
                Add(result[i], Multiply(coefficients[j], Widen(ratio, ratio)));
            binomial = binomial * (i - j) / (j + 1);
        }
    }
    return result;
}

// 在中点作de Casteljau细分，两侧共用中点控制量。
std::pair<Controls, Controls> Split(Controls work) {
    Controls left{}, right{};
    for (int i = 0; i <= 8; ++i) {
        left[i] = work[0];
        right[8 - i] = work[8 - i];
        for (int j = 0; j < 8 - i; ++j) {
            work[j] = Scale(Add(work[j], work[j + 1]), 0.5L);
        }
    }
    return {left, right};
}

// 统一为同阶有理多项式。转角先界定正切，速率分母为平方和。
std::pair<Controls, Controls> Form(const Rates& original, const Rates& reduced,
                                   int metric, Real wheelbase) {
    Controls numerator{}, denominator{};
    if (metric < 2) {
        const auto series = metric == 0 ? original.v : Derivative(original.v);
        for (int i = 0; i < 5; ++i) {
            numerator[i] = {series[i], series[i]};
        }
        const Real scale = metric == 0 ? 1 : original.duration;
        denominator[0] = {scale, scale};
    } else if (metric == 2) {
        for (int i = 0; i < 5; ++i) {
            numerator[i] = Scale({reduced.yaw[i], reduced.yaw[i]}, wheelbase);
            denominator[i] = {reduced.v[i], reduced.v[i]};
        }
    } else {
        for (int i = 0; i < 5; ++i) {
            const Range v{reduced.v[i], reduced.v[i]};
            const auto y = Scale({reduced.yaw[i], reduced.yaw[i]}, wheelbase);
            for (int j = 0; j < 5; ++j) {
                const Range w{reduced.v[j], reduced.v[j]};
                const auto z =
                    Scale({reduced.yaw[j], reduced.yaw[j]}, wheelbase);
                const auto square = Add(Multiply(v, w), Multiply(y, z));
                auto& bottom = denominator[i + j];
                bottom = Add(bottom, Scale(square, original.duration));
                if (i > 0) {
                    auto& top = numerator[i + j - 1];
                    top = Add(top, Scale(Add(Multiply(y, w),
                                             Scale(Multiply(v, z), -1)),
                                         i));
                }
            }
        }
    }
    return {Bernstein(numerator), Bernstein(denominator)};
}

// 只有分母控制量严格同号时才应用有理凸包界。
Real Upper(const Controls& top, const Controls& bottom, bool angle) {
    const bool positive = bottom.front().first > 0;
    Real maximum = 0;
    for (int i = 0; i <= 8; ++i) {
        const Real lower = positive ? bottom[i].first : -bottom[i].second;
        if (!(lower > 0)) {
            return angle ? std::acos(-1.L) / 2
                         : std::numeric_limits<Real>::infinity();
        }
        maximum = std::max(
            maximum,
            std::max(std::abs(top[i].first), std::abs(top[i].second)) / lower);
    }
    return Widen(0, angle ? std::atan(maximum) : maximum).second;
}

// 非零的最小保护量避免次正规数运算。中心值和半径都用
// long double，逐步以四倍舍入误差包络，不能确定时回到逐端点外舍入。
struct Ball {
    // 多项式中心值。
    Real value = 0;
    // 绝对误差上界。
    Real radius = 0;
    // 精确输入，或外部指定的包络。
    Ball(Real center = 0, Real error = 0) : value(center), radius(error) {}
    // 加法同时包含中心值与半径的舍入。
    Ball operator+(Ball other) const {
        return Ball::Round(value + other.value, radius + other.radius);
    }
    // 乘法保留两个一次项和交叉项。
    Ball operator*(Ball other) const {
        return Ball::Round(value * other.value,
                           std::abs(value) * other.radius +
                               std::abs(other.value) * radius +
                               radius * other.radius);
    }
    // 一次操作的误差覆盖中心舍入和误差上界装配舍入。
    static Ball Round(Real center, Real error) {
        return {center,
                error + 16 * PRECISION * (std::abs(center) + error) + 1e-140L};
    }
};

// 先检查同阶Bernstein系数。只能在每个控制量都留有余量时提前通过。
bool Bound(const Rates& original, const Rates& reduced, int metric,
           Real wheelbase, Real limit, Peak& peak) {
    using Poly = std::array<Ball, 9>;
    Poly top{}, bottom{};
    if (metric < 2) {
        for (int i = 0; i < 5; ++i) {
            if (metric == 0) {
                top[i] = original.v[i];
            } else if (i < 4) {
                top[i] = Ball(original.v[i + 1]) * (i + 1);
            }
        }
        bottom[0] = metric == 0 ? 1 : original.duration;
    } else if (metric == 2) {
        for (int i = 0; i < 5; ++i) {
            top[i] = Ball(reduced.yaw[i]) * wheelbase;
            bottom[i] = reduced.v[i];
        }
    } else {
        for (int i = 0; i < 5; ++i) {
            const Ball v(reduced.v[i]), y = Ball(reduced.yaw[i]) * wheelbase;
            for (int j = 0; j < 5; ++j) {
                const Ball w(reduced.v[j]),
                    z = Ball(reduced.yaw[j]) * wheelbase;
                bottom[i + j] =
                    bottom[i + j] + (v * w + y * z) * original.duration;
                if (i > 0) {
                    top[i + j - 1] =
                        top[i + j - 1] + (y * w + v * z * (-1)) * i;
                }
            }
        }
    }
    constexpr std::array<int, 9> CHOOSE{1, 8, 28, 56, 70, 56, 28, 8, 1};
    const auto convert = [&](Poly& poly) {
        for (int i = 8; i >= 0; --i) {
            int choose = 1;
            Ball sum;
            for (int j = 0; j <= i; ++j) {
                const Real factor = static_cast<Real>(choose) / CHOOSE[j];
                sum = sum + poly[j] * Ball::Round(factor, 0);
                choose = choose * (i - j) / (j + 1);
            }
            poly[i] = sum;
        }
    };
    convert(top);
    convert(bottom);
    Real maximum = 0;
    const auto prove = [&](auto&& self, Poly a, Poly b, int depth) -> bool {
        Real ratio = 0;
        const int sign = b.front().value > 0 ? 1 : -1;
        for (int i = 0; i <= 8; ++i) {
            const Real lower = sign * b[i].value - b[i].radius;
            if (!(lower > 0 && std::isfinite(lower) &&
                  std::isfinite(a[i].value) && std::isfinite(a[i].radius))) {
                return false;
            }
            ratio =
                std::max(ratio, (std::abs(a[i].value) + a[i].radius) / lower);
        }
        const Real upper = (metric == 2 ? std::atan(ratio) : ratio) +
                           64 * PRECISION * (1 + ratio);
        if (upper <= limit) {
            maximum = std::max(maximum, upper);
            return true;
        }
        if (depth == 0) {
            return false;
        }
        Poly left_a{}, left_b{}, right_a{}, right_b{};
        for (int i = 0; i <= 8; ++i) {
            left_a[i] = a[0];
            left_b[i] = b[0];
            right_a[8 - i] = a[8 - i];
            right_b[8 - i] = b[8 - i];
            for (int j = 0; j < 8 - i; ++j) {
                a[j] = (a[j] + a[j + 1]) * 0.5L;
                b[j] = (b[j] + b[j + 1]) * 0.5L;
            }
        }
        return self(self, left_a, left_b, depth - 1) &&
               self(self, right_a, right_b, depth - 1);
    };
    if (!prove(prove, top, bottom, 5)) {
        return false;
    }
    peak.upper = std::nextafter(static_cast<double>(maximum),
                                std::numeric_limits<double>::infinity());
    return true;
}

// 同时细化最大值和首次越限。未能隔离的区间一律保守拒绝。
bool Search(const Controls& top, const Controls& bottom, int metric, Real cap,
            double lo, double hi, int depth, int budget, Evidence& result,
            bool detailed) {
    auto& peak = result.peaks[metric];
    auto& crossing = result.crossings[metric];
    if (result.visits >= budget || depth > 48) {
        result.exhausted = true;
        peak.interval = {lo, hi};
        return false;
    }
    ++result.visits;
    const bool angle = metric == 2;
    const Real upper = Upper(top, bottom, angle);
    for (int i : {0, 8}) {
        const Real n = std::abs((top[i].first + top[i].second) / 2);
        const Real d = std::abs((bottom[i].first + bottom[i].second) / 2);
        const Real value = angle ? std::atan2(n, d) : n / d;
        if (std::isfinite(value) && value > peak.value) {
            peak.value = static_cast<double>(value);
            peak.u = i == 0 ? lo : hi;
        }
        const Real min_n = std::max({0.L, top[i].first, -top[i].second});
        const Real max_d =
            std::max(std::abs(bottom[i].first), std::abs(bottom[i].second));
        const Real lower = angle ? std::atan2(min_n, max_d) : min_n / max_d;
        const double u = i == 0 ? lo : hi;
        // 除全局起点外，只由右端见证更新首次越限区间。
        // 不能用相邻区间的同一个左端点把区间错误压成零宽。
        if ((i == 8 || lo == 0) && lower > cap &&
            (!crossing || u < (*crossing)[1] ||
             (u == (*crossing)[1] && lo > (*crossing)[0]))) {
            crossing = {lo, u};
        }
    }
    const bool locate =
        upper > cap && (!crossing || (lo < (*crossing)[1] &&
                                      (hi < (*crossing)[1] || hi - lo > 1e-7)));
    const bool refine =
        detailed && upper > peak.value + 1e-8 * std::max(1.0, peak.value);
    if (locate || refine) {
        const auto a = Split(top);
        const auto b = Split(bottom);
        const double mid = (lo + hi) / 2;
        return Search(a.first, b.first, metric, cap, lo, mid, depth + 1, budget,
                      result, detailed) &&
               Search(a.second, b.second, metric, cap, mid, hi, depth + 1,
                      budget, result, detailed);
    }
    if (upper > peak.upper) {
        peak.upper = std::nextafter(static_cast<double>(upper),
                                    std::numeric_limits<double>::infinity());
        peak.interval = {lo, hi};
    }
    return true;
}
}

Rates PieceRates(const MincoThetaSTrajectory& curve, int piece, int start_order,
                 int end_order) {
    Rates rates;
    rates.duration = curve.duration(piece);
    for (int i = 0; i < 5; ++i) {
        rates.v[i] = (i + 1.L) * curve.coeffsS()(i + 1, piece) / rates.duration;
        rates.yaw[i] =
            (i + 1.L) * curve.coeffsTheta()(i + 1, piece) / rates.duration;
    }
    rates.start_order = start_order;
    rates.end_order = end_order;
    return rates;
}

// 两个入口共享根辨识、约分及全部放行条件。
static Evidence Analyze(Rates rates, int direction,
                        const MincoThetaSConfig& limits, int budget,
                        bool detailed) {
    if ((direction != 1 && direction != -1) || !(rates.duration > 0) ||
        !std::isfinite(rates.duration) || budget < 0) {
        throw std::invalid_argument("非法片时长、方向或预算");
    }
    if (rates.start_order < 0 || rates.start_order > 2 || rates.end_order < 0 ||
        rates.end_order > 2) {
        throw std::invalid_argument("边界声明仅允许一阶或二阶公共零点");
    }
    const BicycleKinematicsExtractor validated(limits);
    Evidence result;
    result.zeros.reserve(4);
    const Real yaw_norm = Norm(rates.yaw);
    if (Norm(rates.v) == 0) {
        result.status = yaw_norm == 0 ? Status::STATIONARY : Status::SINGULAR;
        result.first = 0;
        return result;
    }
    try {
        Restore(rates.v, rates.start_order, rates.end_order);
        Restore(rates.yaw, rates.start_order, rates.end_order);
        Rates factored = rates;
        if (rates.end_order) {
            // 原式为(1-u)^m q(u)，从低阶系数直接解q，避免消去。
            const auto quotient = [&](const Series& p) -> Series {
                if (rates.end_order == 1) {
                    return {p[0], p[1] + p[0], p[2] + p[1] + p[0],
                            p[3] + p[2] + p[1] + p[0], 0};
                }
                return {p[0], p[1] + 2 * p[0], p[2] + 2 * p[1] + 3 * p[0], 0,
                        0};
            };
            factored.v = quotient(rates.v);
            factored.yaw = quotient(rates.yaw);
        }
        const auto roots = Locate(factored.v);
        const auto reduced = Reduce(factored, roots, limits.wheelbase, result);
        if (rates.end_order) {
            if (!result.zeros.empty() && result.zeros.back().u == 1) {
                result.zeros.back().order += rates.end_order;
            } else {
                const int before = Value(factored.v, 1) > 0 ? 1 : -1;
                result.zeros.push_back({1, rates.end_order, EventKind::ENDPOINT,
                                        before, 0, true,
                                        Limit(reduced, 1, limits.wheelbase)});
            }
        }
        result.status = Status::PASS;
        const auto fail = [&](Status status, double u) {
            if (!result.first || u < *result.first) {
                result.first = u;
            }
            if (result.status == Status::PASS || status == Status::SINGULAR) {
                result.status = status;
            }
        };
        for (const auto& event : result.zeros) {
            if (!event.removable) {
                fail(Status::SINGULAR, event.u);
            } else if (event.kind == EventKind::REVERSAL) {
                fail(Status::REVERSAL, event.u);
            }
        }
        if (rates.v[0] * direction < 0 ||
            (rates.v[0] == 0 && !result.zeros.empty() &&
             result.zeros.front().after != direction)) {
            fail(Status::DIRECTION, 0);
        }
        if (reduced.v[0] != 0) {
            result.start = Limit(reduced, 0, limits.wheelbase);
        }
        if (Value(reduced.v, 1) != 0) {
            result.end = Limit(reduced, 1, limits.wheelbase);
        }
        const std::array<double, 4> caps{
            limits.max_velocity, limits.max_acceleration,
            limits.max_steer_angle, limits.max_steer_rate};
        for (int metric = 0; metric < 4; ++metric) {
            if (!detailed &&
                Bound(rates, reduced, metric, limits.wheelbase,
                      caps[metric] + ROUND, result.peaks[metric])) {
                ++result.visits;
                continue;
            }
            const auto [top, bottom] =
                Form(rates, reduced, metric, limits.wheelbase);
            if (!Search(top, bottom, metric, caps[metric] + ROUND, 0, 1, 0,
                        budget, result, detailed)) {
                result.status = Status::UNRESOLVED;
                return result;
            }
            if (result.crossings[metric]) {
                fail(Status::EXCESS, (*result.crossings[metric])[1]);
            }
        }
    } catch (const std::domain_error&) {
        result.status = Status::UNRESOLVED;
    }
    return result;
}

Evidence Inspect(Rates rates, int direction, const MincoThetaSConfig& limits,
                 int budget) {
    return Analyze(rates, direction, limits, budget, true);
}

Evidence Certify(Rates rates, int direction, const MincoThetaSConfig& limits) {
    return Analyze(rates, direction, limits, 8192, false);
}
}
