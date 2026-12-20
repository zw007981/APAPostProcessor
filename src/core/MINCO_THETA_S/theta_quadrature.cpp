#include "theta_quadrature.h"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace apa_post_processor::theta_model {
namespace {
// 旧复合辛普森权重，端点各只贡献一次。
double Weight(int j, int intervals) {
    if (j == 0 || j == intervals) {
        return 1.0;
    }
    return j % 2 == 0 ? 2.0 : 4.0;
}

// 二次拉格朗日基从0积至z，z按小区间步长计。
Eigen::Vector3d IntegratedBasis(double z) {
    const double square = z * z;
    const double cubic = square * z / 6;
    return {z - 0.75 * square + cubic, square - 2 * cubic,
            cubic - 0.25 * square};
}
}

bool UsesPairs(ThetaDiscretization mode) {
    return mode == ThetaDiscretization::PAIRED ||
           mode == ThetaDiscretization::EXACT;
}

Grid::Grid(const MincoThetaSTrajectory& curve, const Eigen::Vector2d& start,
           int intervals, bool legacy)
    : intervals_(intervals), legacy_(legacy) {
    const int count = curve.numSegments();
    if (count < 1 || !start.allFinite() || intervals < 2 || intervals % 2 ||
        intervals >= std::numeric_limits<int>::max() / count) {
        throw std::invalid_argument("积分网格尺寸或起点非法");
    }
    nodes_.reserve(count * (intervals + 1));
    steps_.reserve(count);
    Eigen::Vector2d position = start;
    for (int i = 0; i < count; ++i) {
        const int begin = static_cast<int>(nodes_.size());
        const double duration = curve.duration(i);
        const double step = duration / intervals;
        steps_.push_back(step);
        for (int j = 0; j <= intervals; ++j) {
            const auto sample = curve.evaluateSegmentOrders02(
                i, duration * (static_cast<double>(j) / intervals));
            const Eigen::Vector2d direction(std::cos(sample.d0.x()),
                                            std::sin(sample.d0.x()));
            nodes_.push_back(
                {sample, direction, sample.d1.y() * direction, position});
        }
        if (legacy) {
            Eigen::Vector2d displacement = Eigen::Vector2d::Zero();
            for (int j = 0; j <= intervals; ++j) {
                auto& node = nodes_[begin + j];
                displacement +=
                    (step / 3 * Weight(j, intervals)) * node.velocity;
                node.position = position + displacement;
            }
            position += displacement;
            continue;
        }
        // 共享端点只加一次，下一片首点直接取上一片末值。
        for (int j = begin; j < begin + intervals; j += 2) {
            const auto& left = nodes_[j].velocity;
            const auto& mid = nodes_[j + 1].velocity;
            const auto& right = nodes_[j + 2].velocity;
            nodes_[j + 1].position =
                position + (step / 12) * (5 * left + 8 * mid - right);
            position += (step / 3) * (left + 4 * mid + right);
            nodes_[j + 2].position = position;
        }
    }
}

Eigen::Vector2d Grid::position(int piece, double u) const {
    if (piece < 0 || piece >= static_cast<int>(steps_.size()) ||
        !(u >= 0 && u <= 1)) {
        throw std::out_of_range("分片或局部时间越界");
    }
    const double scaled = u * intervals_;
    const int index = static_cast<int>(scaled);
    const int begin = piece * (intervals_ + 1);
    if (scaled == index) {
        return nodes_[begin + index].position;
    }
    if (legacy_) {
        throw std::logic_error("旧部分和不定义网格外插值");
    }
    const int pair = index - index % 2;
    const int first = begin + pair;
    const Eigen::Vector3d weights =
        steps_[piece] * IntegratedBasis(scaled - pair);
    return nodes_[first].position + weights[0] * nodes_[first].velocity +
           weights[1] * nodes_[first + 1].velocity +
           weights[2] * nodes_[first + 2].velocity;
}

Vectors Grid::pullback(Vectors seeds,
                       const std::vector<Observation>& queries) const {
    if (seeds.size() != nodes_.size()) {
        throw std::invalid_argument("位置梯度数量与网格不符");
    }
    Vectors result(nodes_.size(), Eigen::Vector2d::Zero());
    // 非网格观测先散射到左端位置和三个局部速度。
    for (const auto& query : queries) {
        if (legacy_ || query.piece < 0 ||
            query.piece >= static_cast<int>(steps_.size()) ||
            !(query.u >= 0 && query.u <= 1) || !query.force.allFinite()) {
            throw std::invalid_argument("无效查询或不支持网格外观测");
        }
        const double scaled = query.u * intervals_;
        const int index = static_cast<int>(scaled);
        const int begin = query.piece * (intervals_ + 1);
        if (scaled == index) {
            seeds[begin + index] += query.force;
            continue;
        }
        const int pair = index - index % 2;
        seeds[begin + pair] += query.force;
        const auto weights = IntegratedBasis(scaled - pair);
        for (int j = 0; j < 3; ++j) {
            result[begin + pair + j] +=
                steps_[query.piece] * weights[j] * query.force;
        }
    }
    Eigen::Vector2d suffix = Eigen::Vector2d::Zero();
    for (int i = static_cast<int>(steps_.size()) - 1; i >= 0; --i) {
        const double step = steps_[i];
        const int begin = i * (intervals_ + 1);
        if (legacy_) {
            for (int j = intervals_; j >= 0; --j) {
                suffix += seeds[begin + j];
                result[begin + j] = step / 3 * Weight(j, intervals_) * suffix;
            }
            continue;
        }
        // 右端接收跨片后缀，中点单独回传到三个速度。
        // 本对的左端也是前一对的右端，梯度须相加。
        for (int j = begin + intervals_; j > begin; j -= 2) {
            suffix += seeds[j];
            const auto& mid = seeds[j - 1];
            result[j] += step / 12 * (4 * suffix - mid);
            result[j - 1] += step / 12 * (16 * suffix + 8 * mid);
            result[j - 2] += step / 12 * (4 * suffix + 5 * mid);
            suffix += mid;
        }
        suffix += seeds[begin];
    }
    return result;
}
}
