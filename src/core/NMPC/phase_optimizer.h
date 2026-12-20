#pragma once

#include <costs/cost_term.hpp>
#include <stdexcept>

#include "../../preprocessing/preprocessing_pipeline.h"
#include "delivery.h"

namespace apa_post_processor::nmpc_phase {
// 每个常跃度区间的精确有向位移。含控制项，不能只对节点速度求和。
double Distance(const stc_SQP::Vector& x, const stc_SQP::Vector& u, double dt);

// 对整段行驶量的凹罚在上一轮解处取切线，控制问题内只增加仿射项。
class PhaseCost final : public stc_SQP::CostTerm {
   public:
    // 单位弧长价格以及本轮参考位置的近端权重。
    PhaseCost(double price, double tracking);
    // 无时长与阶段参数时，不允许以节点代价代替积分。
    void evaluate(const stc_SQP::Vector&, const stc_SQP::Vector&,
                  double&) const override {
        throw std::logic_error("PhaseCost requires a running stage");
    }
    // 梯度与实际步长绑定。
    void gradient(const stc_SQP::Vector&, const stc_SQP::Vector&,
                  stc_SQP::Vector&, stc_SQP::Vector&) const override {
        throw std::logic_error("PhaseCost requires a running stage");
    }
    // 近端项曲率同样需要阶段上下文。
    void hessian(const stc_SQP::Vector&, const stc_SQP::Vector&,
                 stc_SQP::Matrix&, stc_SQP::Matrix&,
                 stc_SQP::Matrix&) const override {
        throw std::logic_error("PhaseCost requires a running stage");
    }
    // 按实际区间时长、行驶标签和参考点装配目标与导数。
    void evaluateStage(const stc_SQP::CostContext& context,
                       const stc_SQP::Vector& x, const stc_SQP::Vector& u,
                       double& cost, stc_SQP::Vector& q, stc_SQP::Vector& r,
                       stc_SQP::Matrix& Q, stc_SQP::Matrix& R,
                       stc_SQP::Matrix& S) const override;
    // 线程副本保留当前段的行驶量价格。
    std::shared_ptr<stc_SQP::CostTerm> clone() const override;

   protected:
    // 距离项与分段惩罚导数之和。
    double price_;
    // 限制单轮参考位姿的变化幅度。
    double tracking_;
};

// 一轮七维NMPC的暖启动。弦长只用于重采样，活跃性按控制积分决定。
struct Phase {
    // 前进或后退。
    int sign = 0;
    // 上一轮的实际行驶量。
    double distance = 0;
    // 每步速度Bernstein系数绝对值积分给出的整段行驶量上界。
    double travel_bound = 0;
    // 暖启动各节点的累计弦长。
    std::vector<double> arc;
    // 后轴位置、车头航向和前轮角。
    std::vector<Eigen::Vector4d> knots;
};

// 全部原始方向参与首轮优化。只有重求解并通过验收后才返回新轨迹。
nmpc_delivery::Selection Optimize(const nmpc_delivery::Context& ctx,
                                  const PreprocessingPipelineResult& input);
}
