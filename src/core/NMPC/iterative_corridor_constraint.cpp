#include "iterative_corridor_constraint.h"

#include <Eigen/Core>
#include <cmath>
#include <stdexcept>

#include "../../spatial/esdf_map.h"
#include "../../vehicle/vehicle_footprint_model.h"

namespace apa_post_processor {
IterativeCorridorConstraint::IterativeCorridorConstraint(
    const ESDFMap& esdf_map,
    const std::vector<Eigen::Vector2d>& circle_local_positions,
    double circle_radius, int global_start_idx, int constraints_per_step,
    double hard_margin)
    : esdf_map_(esdf_map),
      circle_local_positions_(circle_local_positions),
      circle_radius_(circle_radius),
      hard_margin_(hard_margin),
      global_start_idx_(global_start_idx),
      constraints_per_step_(constraints_per_step) {
    if (constraints_per_step_ <= 0) {
        throw std::invalid_argument(
            "IterativeCorridorConstraint: constraints_per_step must be "
            "positive, got " +
            std::to_string(constraints_per_step_));
    }
    if (global_start_idx_ < 0) {
        throw std::invalid_argument(
            "IterativeCorridorConstraint: global_start_idx must be "
            "non-negative, got " +
            std::to_string(global_start_idx_));
    }
    if (circle_local_positions_.empty()) {
        throw std::invalid_argument(
            "IterativeCorridorConstraint: circle_local_positions must be "
            "non-empty");
    }
    if (static_cast<int>(circle_local_positions_.size()) != constraints_per_step_ ||
        !std::isfinite(hard_margin_) || !std::isfinite(circle_radius_)) {
        throw std::invalid_argument("Invalid circle layout or clearance");
    }
    if (!(circle_radius_ > 0.0)) {
        throw std::invalid_argument(
            "IterativeCorridorConstraint: circle_radius must be positive, "
            "got " +
            std::to_string(circle_radius_));
    }
}

int IterativeCorridorConstraint::ng() const { return constraints_per_step_; }

// 三个求值入口共用相同圆心与距离，弱梯度点仍保留真实违反量。
void IterativeCorridorConstraint::evaluateAndJacobian(
    const stc_SQP::Vector& x, const stc_SQP::Vector& u,
    const stc_SQP::Vector&, stc_SQP::Vector& g, stc_SQP::Matrix& Cx,
    stc_SQP::Matrix& Cu) const {
    if (x.size() < 3 || !x.allFinite()) {
        throw std::invalid_argument("Invalid corridor pose");
    }
    g.resize(this->ng());
    Cx.setZero(this->ng(), x.size());
    Cu.setZero(this->ng(), u.size());
    const double cosine = std::cos(x(2)), sine = std::sin(x(2));
    for (int i = 0; i < this->ng(); ++i) {
        const auto& local = circle_local_positions_[i];
        const double dx = cosine * local.x() - sine * local.y();
        const double dy = sine * local.x() + cosine * local.y();
        const auto [distance, grad] =
            esdf_map_.getDistAndDerivative(x(0) + dx, x(1) + dy);
        g(i) = circle_radius_ + hard_margin_ - distance;
        Cx(i, 0) = -grad.x();
        Cx(i, 1) = -grad.y();
        Cx(i, 2) = dy * grad.x() - dx * grad.y();
    }
}

void IterativeCorridorConstraint::evaluate(
    const stc_SQP::Vector& x, const stc_SQP::Vector& u,
    const stc_SQP::Vector& p, stc_SQP::Vector& g) const {
    stc_SQP::Matrix Cx, Cu;
    this->evaluateAndJacobian(x, u, p, g, Cx, Cu);
}

void IterativeCorridorConstraint::jacobian(
    const stc_SQP::Vector& x, const stc_SQP::Vector& u,
    const stc_SQP::Vector& p, stc_SQP::Matrix& Cx, stc_SQP::Matrix& Cu) const {
    stc_SQP::Vector g;
    this->evaluateAndJacobian(x, u, p, g, Cx, Cu);
}

std::shared_ptr<stc_SQP::Constraint> IterativeCorridorConstraint::clone()
    const {
    return std::make_shared<IterativeCorridorConstraint>(
        esdf_map_, circle_local_positions_, circle_radius_, global_start_idx_,
        constraints_per_step_, hard_margin_);
}
}  // namespace apa_post_processor
