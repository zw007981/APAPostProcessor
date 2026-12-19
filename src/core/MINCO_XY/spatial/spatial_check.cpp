#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <vector>

#include "spatial_bounds.h"
#include "spatial_curve.h"

namespace apa_post_processor {
namespace {
// 对已求出的双精度系数验证。每次运算向外扩一格，避免
// 幂基相消或贴限时把舍入误差当作可行余量。
using Real = long double;
using Range = std::pair<Real, Real>;
using Controls = std::array<Range, 9>;

Real Down(Real value) {
    return std::nextafter(value, -std::numeric_limits<Real>::infinity());
}

Real Up(Real value) {
    return std::nextafter(value, std::numeric_limits<Real>::infinity());
}

// 区间加法、乘法分别包住端点和四个角点。
Range Add(Range a, Range b) {
    return {Down(a.first + b.first), Up(a.second + b.second)};
}

Range Multiply(Range a, Range b) {
    const auto [low, high] =
        std::minmax({a.first * b.first, a.first * b.second, a.second * b.first,
                     a.second * b.second});
    return {Down(low), Up(high)};
}

// 小整数比值用于幂基转八次Bernstein基。
Real Choose(int n, int k) {
    Real result = 1;
    for (int i = 1; i <= k; ++i) {
        result = result * (n - i + 1) / i;
    }
    return result;
}

// 同时转换w与叉积，统一升阶便于共用细分流程。
Controls Bernstein(const Controls& powers) {
    Controls result{};
    for (int i = 0; i <= 8; ++i) {
        for (int j = 0; j <= i; ++j) {
            const Real ratio = Choose(i, j) / Choose(8, j);
            result[i] =
                Add(result[i], Multiply(powers[j], {Down(ratio), Up(ratio)}));
        }
    }
    return result;
}

// 在局部z上卷积，导数尺度均按u还原。
std::pair<Controls, Controls> Polynomials(const SpatialPiece& piece) {
    const auto derivative = [&](int i, int axis) {
        const Real coefficient = piece.coefficients(i, axis);
        const Real scale = i / Real(piece.width);
        return Multiply({coefficient, coefficient}, {Down(scale), Up(scale)});
    };
    // 卷积重复使用同一组导数区间，提前计算避免重复向外舍入。
    std::array<std::pair<Range, Range>, 5> derivatives;
    for (int i = 1; i <= 5; ++i) {
        derivatives[i - 1] = {derivative(i, 0), derivative(i, 1)};
    }
    Controls squared{}, cross{};
    for (int i = 1; i <= 5; ++i) {
        const auto& [x, y] = derivatives[i - 1];
        for (int j = 1; j <= 5; ++j) {
            const auto& [a, b] = derivatives[j - 1];
            auto& w = squared[i + j - 2];
            w = Add(w, Add(Multiply(x, a), Multiply(y, b)));
            if (j >= 2) {
                const Real scale = (j - 1) / Real(piece.width);
                auto& value = cross[i + j - 3];
                const auto determinant =
                    Add(Multiply(x, b), Multiply(y, {-a.second, -a.first}));
                value =
                    Add(value, Multiply(determinant, {Down(scale), Up(scale)}));
            }
        }
    }
    return {Bernstein(squared), Bernstein(cross)};
}

// de Casteljau二分保留多项式的凸包界。
std::pair<Controls, Controls> Split(Controls work) {
    Controls left{}, right{};
    for (int i = 0; i <= 8; ++i) {
        left[i] = work[0];
        right[8 - i] = work[8 - i];
        for (int j = 0; j < 8 - i; ++j) {
            work[j] = Multiply(Add(work[j], work[j + 1]), {0.5L, 0.5L});
        }
    }
    return {left, right};
}

// 凸包给出整片值域，单点时直接使用端控制量。
Range Hull(const Controls& values) {
    Range result = values.front();
    for (const auto& value : values) {
        result.first = std::min(result.first, value.first);
        result.second = std::max(result.second, value.second);
    }
    return result;
}

// 两次搜索统一为最大化，分别取-h和|κ|。
Range Score(Range w, Range cross, bool regularity) {
    const Real low = std::max(0.L, Down(std::sqrt(std::max(0.L, w.first))));
    const Real high = Up(std::sqrt(std::max(0.L, w.second)));
    if (regularity) {
        return {-high, -low};
    }
    const Real minimum = std::max({0.L, cross.first, -cross.second});
    const Real maximum = std::max(-cross.first, cross.second);
    return {Down(minimum / Up(high * w.second)),
            low > 0 ? Up(maximum / Down(low * w.first))
                    : std::numeric_limits<Real>::infinity()};
}

// w^(3/2)在a²处的切线给出分母下界。逐控制点取比值
// 保留分子与分母的相关性，减少平缓极值附近的细分。
Real UpperBound(const Controls& squared, const Controls& cross,
                bool regularity) {
    const Range w = Hull(squared);
    const Real coarse = Score(w, Hull(cross), regularity).second;
    if (regularity || w.first <= 0) {
        return coarse;
    }
    const Real a = std::sqrt((w.first + w.second) / 2);
    const Real intercept = Up(Up(a * a) * a) / 2;
    const Real slope = Down(1.5L * a);
    Real bound = 0;
    for (size_t i = 0; i < squared.size(); ++i) {
        const Real denominator =
            Down(Down(slope * squared[i].first) - intercept);
        if (denominator <= 0) {
            return coarse;
        }
        const Real numerator = std::max(-cross[i].first, cross[i].second);
        bound = std::max(bound, Up(numerator / denominator));
    }
    return std::min(coarse, bound);
}

// 节点仅服务本文件的区间搜索，避免将内部控制量暴露给调用方。
struct Region {
    // 最大可能得分。
    Real bound;
    // 全段片号。
    size_t piece;
    // 左端局部参数。
    double begin;
    // 右端局部参数。
    double end;
    // 已二分次数。
    int depth;
    // 伸缩率平方控制量。
    Controls squared;
    // 叉积控制量。
    Controls cross;
    // 优先处理上界较大的区间。
    bool operator<(const Region& other) const { return bound < other.bound; }
};

// 搜索全段极值。仅当最坏上界和见证下界足够接近且
// 硬限已有结论才停止。预算耗尽保留未决区间。
SpatialStatus Search(const std::vector<SpatialPiece>& pieces, bool regularity,
                     Real limit, int max_depth, SpatialCheck& result) {
    // 预留初始片和一条完整二分分支，避免小曲线按最坏预算分配。
    std::vector<Region> pending;
    pending.reserve(pieces.size() + static_cast<size_t>(max_depth));
    Real best = -std::numeric_limits<Real>::infinity();
    const auto enqueue = [&](Region region) {
        region.bound = UpperBound(region.squared, region.cross, regularity);
        for (int index : {0, 8}) {
            const auto score =
                Score(region.squared[index], region.cross[index], regularity);
            if (score.first <= best) {
                continue;
            }
            best = score.first;
            const double z = index == 0 ? region.begin : region.end;
            const auto& piece = pieces[region.piece];
            const auto tangent = piece.derivative(z, 1);
            if (regularity) {
                result.min_h = tangent.norm();
                result.min_piece = region.piece;
                result.min_z = z;
            } else {
                const auto second = piece.derivative(z, 2);
                result.peak_curvature = std::abs(tangent.x() * second.y() -
                                                 tangent.y() * second.x()) /
                                        std::pow(tangent.norm(), 3);
                result.peak_piece = region.piece;
                result.peak_z = z;
            }
        }
        pending.push_back(std::move(region));
        std::push_heap(pending.begin(), pending.end());
    };
    for (size_t i = 0; i < pieces.size(); ++i) {
        const auto [w, cross] = Polynomials(pieces[i]);
        enqueue({0, i, 0, 1, 0, w, cross});
    }
    // 给三角函数及阈值计算预留舍入带，不放宽硬限。
    const Real margin =
        16 * std::numeric_limits<double>::epsilon() * std::abs(limit);
    for (int iteration = 0;; ++iteration) {
        const auto& current = pending.front();
        const bool safe = current.bound < limit - margin;
        const bool failed = regularity ? best >= limit : best > limit + margin;
        const bool accurate =
            current.bound - best <= 1e-11L * (1 + std::abs(best));
        const bool exhausted = current.depth >= max_depth || iteration >= 32768;
        if ((accurate || exhausted) && (safe || failed)) {
            result.piece = regularity ? result.min_piece : result.peak_piece;
            result.begin = result.end =
                regularity ? result.min_z : result.peak_z;
            if (failed) {
                return regularity ? SpatialStatus::SINGULAR
                                  : SpatialStatus::EXCESS;
            }
            return SpatialStatus::FEASIBLE;
        }
        if (exhausted) {
            result.piece = current.piece;
            result.begin = current.begin;
            result.end = current.end;
            // 贴限平台上多个相邻区间的上界可能仅差舍入误差。
            // 合并同片所有待决区间的包络，保留临界端点。
            for (const auto& candidate : pending) {
                if (candidate.piece == result.piece &&
                    candidate.bound >= limit - margin) {
                    result.begin = std::min(result.begin, candidate.begin);
                    result.end = std::max(result.end, candidate.end);
                }
            }
            return SpatialStatus::UNRESOLVED;
        }
        // 出队会使队首引用失效，先拆出子片和必要的标量。
        const auto [left_w, right_w] = Split(current.squared);
        const auto [left_cross, right_cross] = Split(current.cross);
        const double mid = (current.begin + current.end) / 2;
        const size_t piece = current.piece;
        const double begin = current.begin;
        const double end = current.end;
        const int depth = current.depth + 1;
        std::pop_heap(pending.begin(), pending.end());
        pending.pop_back();
        enqueue({0, piece, begin, mid, depth, left_w, left_cross});
        enqueue({0, piece, mid, end, depth, right_w, right_cross});
    }
}

// 已细分的八次Bernstein控制量求导后为七次，跨度按u计算。
Range DerivativeHull(const Controls& values, Real span) {
    Range result{std::numeric_limits<Real>::infinity(),
                 -std::numeric_limits<Real>::infinity()};
    for (size_t i = 1; i < values.size(); ++i) {
        const Range prior = values[i - 1];
        const auto delta = Add(values[i], {-prior.second, -prior.first});
        result.first = std::min(result.first, Down(8 * delta.first / span));
        result.second = std::max(result.second, Up(8 * delta.second / span));
    }
    return result;
}

// δℓ=L(C'w−1.5Cw')/(w³+L²C²)，导数对u。
// 同时包住整片的分子和分母，避免节点间漏峰。
Real GradientBound(const Controls& squared, const Controls& cross, Real span,
                   Real base) {
    const auto w = Hull(squared);
    if (w.first <= 0) {
        return std::numeric_limits<Real>::infinity();
    }
    const auto c = Hull(cross);
    const auto first = Multiply(DerivativeHull(cross, span), w);
    const auto second = Multiply(c, DerivativeHull(squared, span));
    const auto numerator = Add(first, Multiply(second, {-1.5L, -1.5L}));
    const Real minimum = std::max({0.L, c.first, -c.second});
    const Real tangent = Down(base * minimum);
    const Real denominator =
        Down(Down(Down(w.first * w.first) * w.first) + Down(tangent * tangent));
    return Up(Up(base * std::max(-numerator.first, numerator.second)) /
              denominator);
}

// 按物理跨度和伸缩率变化二分；无法可靠包围时拒绝该片。
void Subdivide(const Controls& w, const Controls& cross, Real width, Real base,
               double left, double right, int depth,
               std::vector<spatial_detail::GeometryBound>& output) {
    const Real span = width * (right - left);
    const auto range = Hull(w);
    if (range.first > 0 &&
        (depth >= 18 || (depth > 0 && span * std::sqrt(range.second) <= 0.02L &&
                         range.second <= range.first * 1.02L))) {
        const double curvature =
            static_cast<double>(UpperBound(w, cross, false));
        const double gradient =
            static_cast<double>(GradientBound(w, cross, span, base));
        output.push_back({right, std::nextafter(curvature, INFINITY),
                          std::nextafter(gradient, INFINITY)});
        return;
    }
    if (depth >= 18) {
        throw std::runtime_error("无法证明正则性 z=" + std::to_string(left) +
                                 ".." + std::to_string(right));
    }
    const auto [a, b] = Split(w);
    const auto [c, d] = Split(cross);
    const double mid = (left + right) / 2;
    Subdivide(a, c, width, base, left, mid, depth + 1, output);
    Subdivide(b, d, width, base, mid, right, depth + 1, output);
}
}

std::vector<spatial_detail::GeometryBound> spatial_detail::TimingBounds(
    const SpatialPiece& piece, double wheelbase) {
    const auto [w, cross] = Polynomials(piece);
    std::vector<GeometryBound> output;
    output.reserve(128);
    Subdivide(w, cross, piece.width, wheelbase, 0, 1, 0, output);
    return output;
}

SpatialCheck spatial_detail::CheckGeometry(
    const std::vector<SpatialPiece>& pieces, double base, double limit,
    int max_depth) {
    if (max_depth < 0 || max_depth > 52) {
        throw std::invalid_argument("二分深度超出双精度范围");
    }
    SpatialCheck result;
    result.status =
        Search(pieces, true, -SpatialCurve::MIN_H, max_depth, result);
    if (result.status != SpatialStatus::FEASIBLE) {
        return result;
    }
    result.status =
        Search(pieces, false, std::tan(Real(limit)) / base, max_depth, result);
    result.peak_steer = std::atan(base * result.peak_curvature);
    result.excess = std::max(0., result.peak_steer - limit);
    return result;
}

SpatialCheck SpatialCurve::check(int max_depth) const {
    return spatial_detail::CheckGeometry(pieces_, wheelbase_, limit_,
                                         max_depth);
}
}
