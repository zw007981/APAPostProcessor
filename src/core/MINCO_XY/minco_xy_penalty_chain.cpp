#include "minco_xy_penalty_chain.h"

#include <cstddef>

namespace apa_post_processor {
void AccumulateMincoXyNodePenaltyGradients(
    double node_scale, double node_cost, int piece, double tau_norm,
    double piece_duration, double maneuver_duration,
    const MincoXyNodeDerivatives& sigma_derivatives,
    const MincoXyNodeDerivatives& d_sigma, MincoXyCoeffMatrix* gradient_x,
    MincoXyCoeffMatrix* gradient_y, double* duration_gradient) {
    // 显式时长梯度：节点积分系数含 δT=T/M，故 ∂(scale·cost)/∂T=scale·cost/T
    const double scale_per_duration = node_scale / maneuver_duration;
    *duration_gradient += scale_per_duration * node_cost;
    // 系数梯度（式 10）：∂G/∂c=Σ_d β⁽ᵈ⁾(τ)(∂G/∂σ⁽ᵈ⁾)ᵀ，逐阶装配基函数行；
    // 同时累计归一化时间基的时长补偿项系数 Σ_d d·(∂G/∂σ⁽ᵈ⁾)·σ⁽ᵈ⁾
    double compensation = 0.0;
    for (int order = 0; order < 4; ++order) {
        const std::size_t index = static_cast<std::size_t>(order);
        const Eigen::Vector2d& gradient = d_sigma[index];
        if (gradient.x() == 0.0 && gradient.y() == 0.0) {
            continue;
        }
        const Eigen::Matrix<double, 1, MincoXyTrajectory::COEFFS_PER_PIECE>
            row = MincoXyTrajectory::DerivativeBasisRow(tau_norm, order,
                                                        piece_duration);
        gradient_x->col(piece) += node_scale * gradient.x() * row.transpose();
        gradient_y->col(piece) += node_scale * gradient.y() * row.transpose();
        compensation += static_cast<double>(order) *
                        gradient.dot(sigma_derivatives[index]);
    }
    // 补偿项：σ⁽ᵈ⁾∝δT^{-d} 在固定 τ 下 ∂σ⁽ᵈ⁾/∂T=-d·σ⁽ᵈ⁾/T，故该项贡献
    // -scale·Σ_d d·(∂G/∂σ⁽ᵈ⁾)·σ⁽ᵈ⁾/T（论文式 12/13 在归一化基下的等价式）
    *duration_gradient -= scale_per_duration * compensation;
}
}  // namespace apa_post_processor
