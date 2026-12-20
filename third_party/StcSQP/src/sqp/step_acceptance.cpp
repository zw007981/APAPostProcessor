#include "sqp_algorithm.h"

#include <algorithm>
#include <limits>

namespace stc_SQP {
namespace {
// 输入当前节点的有符号缺陷，分别记录最大分量与累计违反。
void AddDefect(int k, const Vector& defect, Residuals& out)
{
    const double worst = defect.lpNorm<Eigen::Infinity>();
    if (worst > out.dynamics) {
        out.interval = k;
        out.dynamics = worst;
    }
    out.infeasibility += defect.lpNorm<1>();
}

// 状态和控制的双侧越界都进入硬约束罚。
void AddBox(const Vector& value, const Vector& lower, const Vector& upper, Residuals& out)
{
    for (int i = 0; i < value.size(); ++i) {
        const double excess = std::max({0.0, lower(i) - value(i), value(i) - upper(i)});
        out.box = std::max(out.box, excess);
        out.infeasibility += excess;
    }
}

// 对独立非负上界松弛解析消元，预测与实际使用完全相同的罚函数。
void AddRow(int k, int row, int slack, double value, const SoftConstraintConfig& config,
    Residuals& out)
{
    const double excess = std::max(0.0, value);
    out.raw = std::max(out.raw, excess);
    if (slack < 0) {
        out.hard = std::max(out.hard, excess);
        out.infeasibility += excess;
        return;
    }
    out.penalty += excess * (config.zu(slack) + 0.5 * config.Zu(slack) * excess);
    if (excess > out.slack) {
        out.slack = excess;
        out.node = k;
        out.row = row;
    }
}
}

// 实际模式求非线性值。预测模式使用当前QP的二次代价与仿射约束。
bool SQPSolver::evaluateResiduals(const Trajectory& trajectory, bool model, Residuals& out) const
{
    out = {};
    const auto& data = *qp_data_;
    if (model) {
        // iterate()先写入本轮before，acceptStep()再调用预测。
        // QP只给出代价增量，过程和末点的常数项均取自该基准点。
        const auto& base = report_.iterations.back().before;
        out.running = base.running;
        out.terminal = base.terminal;
    }
    Vector q, r, prediction, defect, values;
    Matrix Q, R, S;
    try {
        for (int k = 0; k <= data.N; ++k) {
            const bool end = k == data.N;
            const auto& segment = end ? ocp_->segments().back() :
                ocp_->segments()[steps_[k].segment_idx];
            const auto& x = trajectory.x[k];
            const auto& u = end ? empty_u_ : trajectory.u[k];
            const auto& box = bounds_[k];
            const auto& soft = data.softAt(k);
            const auto context = this->costContext(k);
            double value = 0;
            if (model) {
                const auto& dx = delta_traj_.x[k];
                value = data.q[k].dot(dx) + 0.5 * dx.dot(data.Q[k] * dx);
                AddBox(x + dx, box.x_min, box.x_max, out);
                const int rows = data.active_rows[k];
                values = data.C[k].topRows(rows) * dx - data.d[k].head(rows);
                if (!end) {
                    const auto& du = delta_traj_.u[k];
                    value += data.r[k].dot(du) + 0.5 * du.dot(data.R[k] * du)
                        + du.dot(data.S[k] * dx);
                    AddBox(u + du, box.u_min, box.u_max, out);
                    defect = data.b[k] + data.A[k] * dx + data.B[k] * du - delta_traj_.x[k+1];
                    values.noalias() += data.D[k].topRows(rows) * du;
                }
            } else {
                const auto& cost = end && ocp_->terminal ? ocp_->terminal->cost : segment.cost;
                if (cost) {
                    const auto& control = end && !ocp_->terminal ? zero_u_ : u;
                    cost->evaluateStage(context, x, control, value, q, r, Q, R, S);
                    if (!q.allFinite() || !r.allFinite() || !Q.allFinite() ||
                        !R.allFinite() || !S.allFinite()) {
                        return false;
                    }
                }
                AddBox(x, box.x_min, box.x_max, out);
                if (!end) {
                    AddBox(u, box.u_min, box.u_max, out);
                    segment.dynamics->discretize(x, u, context.dt, segment.v_sign, prediction);
                    if (prediction.size() != data.nx || !prediction.allFinite()) {
                        return false;
                    }
                    defect = segment.dynamics->difference(prediction, trajectory.x[k+1]);
                }
                values.resize(data.active_rows[k]);
                if (values.size()) {
                    const auto& rows = end ? ocp_->terminal->constraints : segment.constraints;
                    int offset = 0;
                    for (const auto& item : rows) {
                        if (!this->evaluateConstraintValue(*item, x, u, context.p,
                                k, false, mutable_g_)) {
                            return false;
                        }
                        values.segment(offset, item->ng()) = mutable_g_;
                        offset += item->ng();
                    }
                }
            }
            if (!values.allFinite() || !std::isfinite(value)) {
                return false;
            }
            if (end) {
                out.terminal += value;
            } else {
                if (defect.size() != data.nx || !defect.allFinite()) {
                    return false;
                }
                out.running += value;
                AddDefect(k, defect, out);
            }
            for (int i = 0; i < values.size(); ++i) {
                const int index = soft_index_[k][i];
                AddRow(k, i, index, values(i), soft, out);
                if (index >= 0 && values(i) > out.monitored) {
                    const auto& declared = end ? ocp_->terminal->soft_rows : segment.soft_rows;
                    if (!declared.empty() && declared[index].monitor) {
                        out.monitored = values(i);
                        out.monitored_node = k;
                    }
                }
            }
        }
    } catch (const std::exception& error) {
        LOG_ERROR("Residual evaluation failed: ", error.what());
        return false;
    }
    return std::isfinite(out.merit(options_.merit_penalty));
}

double SQPSolver::computeMerit(const Trajectory& trajectory) const
{
    Residuals residuals;
    return this->evaluateResiduals(trajectory, false, residuals) ?
        residuals.merit(options_.merit_penalty) : std::numeric_limits<double>::infinity();
}

bool SQPSolver::acceptStep(IterationReport& record)
{
    Residuals predicted;
    if (!this->evaluateResiduals(current_traj_, true, predicted)) {
        return false;
    }
    const double base = record.before.merit(options_.merit_penalty);
    record.predicted = base - predicted.merit(options_.merit_penalty);
    if (!std::isfinite(record.predicted)) {
        return false;
    }
    // 使用全步模型下降的割线界，允许已达精度的零方向。
    const double roundoff = 64 * std::numeric_limits<double>::epsilon() *
        std::max({1.0, std::abs(base), options_.merit_penalty});
    double alpha = 1;
    bool finite_trial = false;
    constexpr int kMaxTrials = 21;
    for (int i = 0; i < kMaxTrials; ++i) {
        ++record.trials;
        Residuals trial;
        const bool valid = this->applyRetraction(*ocp_, current_traj_, alpha, delta_traj_, trial_)
            && this->evaluateResiduals(trial_, false, trial);
        if (i == 0 && valid) {
            record.full_valid = true;
            record.full = trial;
        }
        finite_trial |= valid;
        const double decrease = base - trial.merit(options_.merit_penalty);
        const bool descent = record.predicted > 0 &&
            decrease + roundoff >= options_.line_search_c * alpha * record.predicted;
        const bool stationary = record.direction < options_.stationarity_tol &&
            record.predicted >= -roundoff && decrease >= -roundoff;
        if (valid && (!options_.use_line_search || descent || stationary)) {
            record.alpha = alpha;
            record.after = trial;
            std::swap(current_traj_, trial_);
            return true;
        }
        if (!options_.use_line_search || alpha <= options_.line_search_alpha_min) {
            break;
        }
        alpha = std::max(options_.line_search_alpha_min, alpha * options_.line_search_rho);
    }
    report_.reason = finite_trial ? StopReason::NO_ACCEPTABLE_STEP : StopReason::NUMERICAL_ERROR;
    return false;
}

bool SQPSolver::checkConvergence(const IterationReport& record) const
{
    return record.direction < options_.stationarity_tol &&
        record.after.dynamics < options_.kkt_tol &&
        std::max(record.after.box, record.after.hard) < options_.constr_viol_tol;
}
}
