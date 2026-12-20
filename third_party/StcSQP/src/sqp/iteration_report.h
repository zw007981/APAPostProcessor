#pragma once

#include <vector>

#include "../qp/qp_solver.h"

namespace stc_SQP {
// 只有完整外循环满足步长、缺陷和可行性门限才报告收敛。
enum class StopReason {
    INVALID_INPUT,
    NUMERICAL_ERROR,
    QP_FAILURE,
    NO_ACCEPTABLE_STEP,
    ITERATION_LIMIT,
    RTI_COMPLETED,
    CONVERGED
};

// 松弛取满足非线性上界的最小非负值，独立于后端工作区。
struct Residuals {
    // 过程目标。
    double running = 0;
    // 单次末点目标。
    double terminal = 0;
    // 最小可行松弛的线性与二次代价。
    double penalty = 0;
    // 等式、盒与硬行违反量的一范数之和。
    double infeasibility = 0;
    // 逐分量最大的打靶缺陷。
    double dynamics = 0;
    // 最坏打靶区间，零基。
    int interval = -1;
    // 最大盒越界。
    double box = 0;
    // 未软化的一般行最大超限。
    double hard = 0;
    // 全部一般行的原始最大超限。
    double raw = 0;
    // 软行最大所需松弛。
    double slack = 0;
    // 最大松弛所在节点。
    int node = -1;
    // 最大松弛所在一般行。
    int row = -1;
    // 指定行组的原始最大违反量。
    double monitored = 0;
    // 指定行组最坏节点，无违反时为负。
    int monitored_node = -1;
    // 以给定硬约束罚因子计算实际或预测目标。
    double merit(double weight) const
    {
        return running + terminal + penalty + weight * infeasibility;
    }
};

// 单轮退出时的搜索与后端证据。
struct IterationReport {
    // 进入QP前的非线性残差。
    Residuals before;
    // 当前保留点，拒步或QP失败时仍为原点。
    Residuals after;
    // 本轮是否实际尝试求解QP。
    bool attempted = false;
    // 求解器标准化状态。
    QPSolverStatus status = QPSolverStatus::UNKNOWN_ERROR;
    // 实际后端的原始统计。
    QPDiagnostics backend;
    // 后端返回的最大上界松弛。
    double qp_slack = 0;
    // 未缩放的最大增量，避免小步长掩盖大方向。
    double direction = 0;
    // 已接受步长，0表示未更新。
    double alpha = 0;
    // 首次全步的实际残差，用于分析回溯。
    Residuals full;
    // 是否得到有限的全步。
    bool full_valid = false;
    // 全步模型预测的下降量。
    double predicted = 0;
    // 实际尝试次数。
    int trials = 0;
};

// 每次求解覆盖，候选只来自本次被接受的迭代。
struct SolveReport {
    // 本次调用的停止原因。
    StopReason reason = StopReason::INVALID_INPUT;
    // 最后接受的迭代编号，从1开始，0表示无候选。
    int accepted = 0;
    // 按调用顺序记录，包括最后的失败轮次。
    std::vector<IterationReport> iterations;
};
}
