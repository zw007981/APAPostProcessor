#pragma once

#include <costs/composite_cost.h>

namespace apa_post_processor {
// 把连续代价密度按区间左端矩形公式求积，末点由独立代价处理。
class RunningCost final : public stc_SQP::CompositeCost {
   public:
    // 传入未加权的代价密度。
    explicit RunningCost(std::shared_ptr<stc_SQP::CostTerm> density)
        : CompositeCost({std::move(density)}) {}
    // 无上下文的旧入口与单项求值一样返回未积分的密度。
    void evaluateGradientAndHessian(const stc_SQP::Vector& x,
                                    const stc_SQP::Vector& u, double& value,
                                    stc_SQP::Vector& q, stc_SQP::Vector& r,
                                    stc_SQP::Matrix& Q, stc_SQP::Matrix& R,
                                    stc_SQP::Matrix& S) const override {
        terms_.front()->evaluateGradientAndHessian(x, u, value, q, r, Q, R, S);
    }
    // 状态、控制与全部导数共用上下文中的实际时长。
    void evaluateStage(const stc_SQP::CostContext& context,
                       const stc_SQP::Vector& x, const stc_SQP::Vector& u,
                       double& value, stc_SQP::Vector& q, stc_SQP::Vector& r,
                       stc_SQP::Matrix& Q, stc_SQP::Matrix& R,
                       stc_SQP::Matrix& S) const override {
        terms_.front()->evaluateStage(context, x, u, value, q, r, Q, R, S);
        // 兼容组合代价从无上下文接口传入的空标记。
        if (context.dt == 0.0 && !context.terminal && !context.p.size()) {
            return;
        }
        value *= context.dt;
        q *= context.dt;
        r *= context.dt;
        Q *= context.dt;
        R *= context.dt;
        S *= context.dt;
    }
    // 线程副本保留时间求积语义。
    std::shared_ptr<stc_SQP::CostTerm> clone() const override {
        return std::make_shared<RunningCost>(terms_.front()->clone());
    }
};
}  // namespace apa_post_processor
