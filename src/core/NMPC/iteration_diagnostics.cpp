#include <array>
#include <nlohmann/json.hpp>

#include "nmpc_solver.h"

namespace apa_post_processor {
namespace {
using Json = nlohmann::json;

// 未减松弛的一般行与硬行单独报告，不把软可行当成无碰撞。
Json Metrics(const stc_SQP::Residuals& item) {
    return {{"running", item.running},
            {"terminal", item.terminal},
            {"slack_cost", item.penalty},
            {"hard_l1", item.infeasibility},
            {"dynamics", item.dynamics},
            {"interval", item.interval},
            {"box", item.box},
            {"hard", item.hard},
            {"raw", item.raw},
            {"slack", item.slack},
            {"corridor_violation_m", item.monitored},
            {"corridor_node", item.monitored_node},
            {"node", item.node},
            {"row", item.row}};
}

// 以实际到达的阶段区分内层失败、拒步与外层到限。
const char* Reason(const stc_SQP::SolveReport& report) {
    using Reason = stc_SQP::StopReason;
    switch (report.reason) {
        case Reason::INVALID_INPUT:
            return "invalid_input";
        case Reason::NUMERICAL_ERROR:
            return "numerical_error";
        case Reason::NO_ACCEPTABLE_STEP:
            return "no_acceptable_step";
        case Reason::ITERATION_LIMIT:
            return "sqp_iteration_limit";
        case Reason::RTI_COMPLETED:
            return "rti_completed";
        case Reason::CONVERGED:
            return "converged";
        case Reason::QP_FAILURE:
            break;
    }
    constexpr std::array<const char*, 7> QP_REASONS{
        "success",        "qp_iteration_limit",  "qp_infeasible",
        "qp_nonfinite",   "qp_invalid_argument", "qp_unknown",
        "qp_minimum_step"};
    return QP_REASONS.at(
        static_cast<std::size_t>(report.iterations.back().status));
}
}  // namespace

nlohmann::json NmpcSolver::Result::diagnostics() const {
    const auto* reason = Reason(report);
    const bool accepted = report.accepted > 0;
    Json result = {{"solver_stop", reason},
                   {"stop", report.reason == stc_SQP::StopReason::CONVERGED &&
                                    !terminal_passed.value_or(false)
                                ? "terminal_rejected"
                                : reason},
                   {"candidate", !accepted   ? "none"
                                 : converged ? "converged"
                                             : "last_accepted"},
                   {"accepted_iteration", report.accepted},
                   {"iterations", Json::array()}};
    if (terminal_passed) {
        result["position_error_m"] = *position_error;
        result["heading_error_deg"] = *heading_error_deg;
        result["terminal_passed"] = *terminal_passed;
        result["node_clearance_m"] = *clearance;
    }
    auto& iterations = result["iterations"].get_ref<Json::array_t&>();
    iterations.reserve(report.iterations.size());
    for (const auto& step : report.iterations) {
        const auto& backend = step.backend;
        Json row = {{"iteration", iterations.size() + 1},
                    {"trials", step.trials},
                    {"alpha", step.alpha},
                    {"direction", step.direction},
                    {"predicted", step.predicted},
                    {"before", Metrics(step.before)},
                    {"after", Metrics(step.after)}};
        if (step.full_valid) {
            row["full"] = Metrics(step.full);
        }
        if (step.attempted) {
            row["qp"] = {
                {"status", static_cast<int>(step.status)},
                {"raw", backend.raw_status},
                {"iterations", backend.iterations},
                {"warm_start", backend.warm_start},
                {"stationarity", backend.stationarity},
                {"equality", backend.equality},
                {"inequality", backend.inequality},
                {"complementarity", backend.complementarity},
                {"max_slack", step.status == stc_SQP::QPSolverStatus::SUCCESS
                                  ? Json(step.qp_slack)
                                  : Json(nullptr)}};
            if (step.status != stc_SQP::QPSolverStatus::SUCCESS) {
                row["direction"] = nullptr;
                row["predicted"] = nullptr;
            }
        }
        iterations.emplace_back(std::move(row));
    }
    return result;
}
}  // namespace apa_post_processor
