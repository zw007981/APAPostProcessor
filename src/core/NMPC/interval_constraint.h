#pragma once

#include <constraints/constraint.hpp>

#include "motion_check.h"

namespace apa_post_processor {
// 二次Bernstein中间控制点。端点已由节点盒和动力学等式约束。
class IntervalConstraint final : public stc_SQP::Constraint {
   public:
    // 方向固定在段内，p(2)为步长，p(5)为行驶或停车标签。
    IntervalConstraint(const nmpc_motion::Limits& limits, double sign)
        : limits_(limits), sign_(sign) {}
    // 速度和转角各有两条硬行。
    int ng() const override { return 4; }
    // 返回中间控制点对上下界的违反量。
    void evaluate(const stc_SQP::Vector& x, const stc_SQP::Vector&,
                  const stc_SQP::Vector& p, stc_SQP::Vector& g) const override {
        const double half = p(2) / 2.0;
        const double speed = sign_ * (x(3) + half * x(5));
        const double angle = x(4) + half * x(6);
        g.resize(4);
        g << speed - limits_.speed, -speed, angle - limits_.angle,
            -angle - limits_.angle;
        // 停车步由速度、加速度和跃度等式保证，避免重复激活。
        if (p(5) == 0.0) {
            g.head(2).setConstant(-1.0);
        }
    }
    // 对左端状态求导，中间控制点不直接依赖本步控制。
    void jacobian(const stc_SQP::Vector& x, const stc_SQP::Vector& u,
                  const stc_SQP::Vector& p, stc_SQP::Matrix& C,
                  stc_SQP::Matrix& D) const override {
        C.setZero(4, x.size());
        D.setZero(4, u.size());
        if (p(5) != 0.0) {
            C(0, 3) = sign_;
            C(0, 5) = sign_ * p(2) / 2.0;
            C.row(1) = -C.row(0);
        }
        C(2, 4) = 1.0;
        C(2, 6) = p(2) / 2.0;
        C.row(3) = -C.row(2);
    }
    // 供并行线性化独立使用。
    std::shared_ptr<stc_SQP::Constraint> clone() const override {
        return std::make_shared<IntervalConstraint>(*this);
    }

   protected:
    // 车辆与配置共同限定的能力
    nmpc_motion::Limits limits_;
    // 当前挡位符号
    double sign_;
};
}
