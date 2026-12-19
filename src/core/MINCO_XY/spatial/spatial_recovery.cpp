#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "spatial_optimizer.h"

namespace apa_post_processor {
namespace {
// 同一挡位内按累计弧长线性插值，航向已经展开。
Eigen::Vector3d Interpolate(const std::vector<Eigen::Vector3d>& samples,
                            const std::vector<double>& arc, double s) {
    if (s <= 0) {
        return samples.front();
    }
    if (s >= arc.back()) {
        return samples.back();
    }
    const size_t i = std::upper_bound(arc.begin(), arc.end(), s) - arc.begin();
    const double ratio = (s - arc[i - 1]) / (arc[i] - arc[i - 1]);
    // 圆弧的弦长比和弦向旋转在恒曲率时精确，直线取连续极限。
    const Eigen::Vector3d delta = samples[i] - samples[i - 1];
    const double half = delta.z() / 2;
    const double scale = std::abs(half) < 1e-10
                             ? ratio
                             : std::sin(ratio * half) / std::sin(half);
    Eigen::Vector3d result = samples[i - 1] + ratio * delta;
    result.head<2>() =
        samples[i - 1].head<2>() +
        scale * (Eigen::Rotation2Dd((ratio - 1) * half) * delta.head<2>());
    return result;
}

// 以0.2m单侧窗口估计运动学曲率。过短或只有一条弦时保留欠定。
void Assemble(SpatialLeg& leg, double base, size_t index) {
    const auto& samples = leg.observations;
    if (samples.size() < 2) {
        throw std::invalid_argument("无有效弦段 " + std::to_string(index));
    }
    std::vector<double> arc;
    arc.reserve(samples.size());
    arc.push_back(0);
    for (size_t i = 1; i < samples.size(); ++i) {
        const double chord = (samples[i] - samples[i - 1]).head<2>().norm();
        const double half = (samples[i].z() - samples[i - 1].z()) / 2;
        const double length =
            std::abs(half) < 1e-10 ? chord : chord * half / std::sin(half);
        arc.push_back(arc.back() + length);
    }
    const double length = arc.back();
    if (!std::isfinite(length) || length > std::numeric_limits<int>::max()) {
        throw std::invalid_argument("弧长异常 " + std::to_string(index));
    }
    const double window = std::min(0.2, length);
    const auto boundary = [&](bool start) {
        const auto& sample = start ? samples.front() : samples.back();
        SpatialEnd end{sample.head<2>(), sample.z(), std::nullopt, false};
        if (samples.size() >= 3 && length >= 0.02) {
            const double other =
                Interpolate(samples, arc, start ? window : length - window).z();
            const double delta =
                start ? other - sample.z() : sample.z() - other;
            end.steer = std::atan(base * leg.gear * delta / window);
        }
        return end;
    };
    leg.start = boundary(true);
    leg.finish = boundary(false);
    // 以约一米为片宽，同侧短腿仍保留一片。
    const int count = std::max(1, static_cast<int>(std::ceil(length - 1e-10)));
    leg.widths.reserve(count);
    leg.widths.assign(count, length / count);
    leg.points.reserve(count - 1);
    for (int i = 1; i < count; ++i) {
        leg.points.emplace_back(
            Interpolate(samples, arc, length * i / count).head<2>());
    }
}
}

SpatialProblem RecoverSpatial(const std::vector<SpatialTrace>& traces,
                              double base, double limit) {
    if (traces.empty() ||
        !(base > 0 && std::isfinite(base) && limit > 0 && limit < M_PI_2)) {
        throw std::invalid_argument("空轨迹或车辆参数非法");
    }
    SpatialProblem problem{base, limit, {}};
    problem.legs.reserve(traces.size());
    for (size_t i = 0; i < traces.size(); ++i) {
        const auto& trace = traces[i];
        const auto error = [&](const std::string& reason) {
            return std::invalid_argument(reason + " 段 " + std::to_string(i));
        };
        if ((trace.gear != 1 && trace.gear != -1) || trace.samples.empty()) {
            throw error("未知方向、PIVOT或空输入");
        }
        if (!problem.legs.empty()) {
            const auto delta =
                trace.samples.front() - problem.legs.back().observations.back();
            if (delta.head<2>().norm() > 1e-9 ||
                std::abs(std::remainder(delta.z(), 2 * M_PI)) > 1e-9) {
                throw error("交界断开");
            }
        }
        if (problem.legs.empty() || trace.gear != problem.legs.back().gear) {
            problem.legs.emplace_back();
            problem.legs.back().gear = trace.gear;
        }
        auto& samples = problem.legs.back().observations;
        samples.reserve(samples.size() + trace.samples.size());
        for (auto point : trace.samples) {
            if (!point.allFinite()) {
                throw error("非有限位姿");
            }
            if (!samples.empty()) {
                const auto& last = samples.back();
                const double delta =
                    std::remainder(point.z() - last.z(), 2 * M_PI);
                if ((point - last).head<2>().norm() < 1e-10) {
                    if (std::abs(delta) > 1e-9) {
                        throw error("原地旋转");
                    }
                    continue;
                }
                point.z() = last.z() + delta;
            }
            samples.push_back(point);
        }
    }
    for (size_t i = 0; i < problem.legs.size(); ++i) {
        Assemble(problem.legs[i], base, i);
    }
    return problem;
}
}
