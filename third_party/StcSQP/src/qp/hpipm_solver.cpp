#include "hpipm_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <vector>

#include "soft_constraint_validation.h"

#include <blasfeo_common.h>
#include <blasfeo_target.h>
#include <hpipm_common.h>
#include <hpipm_d_ocp_qp.h>
#include <hpipm_d_ocp_qp_dim.h>
#include <hpipm_d_ocp_qp_ipm.h>
#include <hpipm_d_ocp_qp_sol.h>
#include <hpipm_d_ocp_qp_solver.h>
#include <hpipm_d_part_cond.h>

namespace stc_SQP {
namespace {
    // 自定义释放器：配合 std::aligned_alloc 使用 std::free
    struct AlignedDeleter {
        void operator()(void* p) const
        {
            std::free(p);
        }
    };
    // 64 字节对齐的内存缓冲区，满足 HPIPM/BLASFEO 内部对齐假设
    struct AlignedBuffer {
        AlignedBuffer() = default;
        explicit AlignedBuffer(size_t size)
        {
            // std::aligned_alloc 要求 size 为对齐值的整数倍
            const size_t aligned_size = (size + 63) & ~size_t(63);
            void* raw = std::aligned_alloc(64, aligned_size);
            if (!raw) {
                throw std::bad_alloc();
            }
            ptr.reset(static_cast<char*>(raw));
        }
        char* data() const { return ptr.get(); }
        std::unique_ptr<char, AlignedDeleter> ptr;
    };
} // namespace

struct HPIPMQPSolver::Impl {
    // ====================================================
    // OCP QP 维度参数（与 QPData 维度对应）
    // ====================================================
    // 预测时域步数
    int N = 0;
    // 状态维度
    int nx = 0;
    // 控制维度
    int nu = 0;
    // 带边界的状态维度（<= nx）
    int nbx = 0;
    // 带边界的控制维度（<= nu）
    int nbu = 0;
    // 普通约束维度
    int ng = 0;
    // 每步软约束维度
    int ns = 0;
    // 节点有效维度，计入末点。
    std::vector<int> rows;
    std::vector<int> slacks;
    // 行数小于池宽时需压实列主序矩阵。
    Matrix packed_C;
    Matrix packed_D;
    // 凝聚后的宏观步数，-1 表示不启用
    int cond_N = -1;
    // 是否启用 Partial Condensing（cond_N > 0 且 cond_N < N）
    bool use_partial_condensing = false;
    // 求解精度
    double tol = 1e-12;
    // ====================================================
    // HPIPM C 结构体：描述 QP 维度、QP 本体、解、求解器参数与工作空间
    // ====================================================
    struct d_ocp_qp_dim dim;
    struct d_ocp_qp qp;
    struct d_ocp_qp_sol qp_sol;
    struct d_ocp_qp_solver_arg arg;
    struct d_ocp_qp_solver_ws ws;
    // 64 字节对齐内存缓冲，分别对应上述 HPIPM C 结构体
    AlignedBuffer dim_mem;
    AlignedBuffer qp_mem;
    AlignedBuffer qp_sol_mem;
    AlignedBuffer arg_mem;
    AlignedBuffer ws_mem;
    // ====================================================
    // Partial Condensing 专用资源（仅当 use_partial_condensing 时创建）
    // ====================================================
    // 每块原始步数（长度 cond_N）
    std::vector<int> block_size;
    // 凝聚后维度 / QP / 解
    struct d_ocp_qp_dim cond_dim;
    struct d_ocp_qp cond_qp;
    struct d_ocp_qp_sol cond_qp_sol;
    // Partial Condensing 参数与工作空间
    struct d_part_cond_qp_arg cond_arg;
    struct d_part_cond_qp_ws cond_ws;
    // 凝聚后 QP 的 IPM 参数与工作空间（因 solver API 不直接支持 condensing）
    struct d_ocp_qp_ipm_arg ipm_arg;
    struct d_ocp_qp_ipm_ws ipm_ws;
    AlignedBuffer cond_dim_mem;
    AlignedBuffer cond_qp_mem;
    AlignedBuffer cond_qp_sol_mem;
    AlignedBuffer cond_arg_mem;
    AlignedBuffer cond_ws_mem;
    AlignedBuffer ipm_arg_mem;
    AlignedBuffer ipm_ws_mem;
    // 盒式边界变量索引（每个阶段重复使用的 0..nbx-1 / 0..nbu-1）
    std::vector<std::vector<int>> idxbx;
    std::vector<std::vector<int>> idxbu;
    // ====================================================
    // 可复用临时缓冲，在构造期按维度预分配，solve() 中只填值复用
    // ====================================================
    // 普通约束上界备份（将 +inf 裁剪为大有限数，避免 HPIPM 内部出现非有限值）
    std::vector<std::vector<double>> ug_backup;
    // box 边界备份（将 ±inf 裁剪为大有限数，保证 HPIPM 数值稳定）
    std::vector<std::vector<double>> lbx_backup;
    std::vector<std::vector<double>> ubx_backup;
    std::vector<std::vector<double>> lbu_backup;
    std::vector<std::vector<double>> ubu_backup;
    // 普通约束下界掩码，恒为 0 以禁用下界
    std::vector<double> lg_mask;
    // 软约束在 HPIPM 全局约束索引中的位置
    std::vector<int> soft_idxs;
    // 软约束下界 L2 权重
    std::vector<double> Zl;
    // 软约束上界 L2 权重
    std::vector<double> Zu;
    // 软约束下界 L1 权重
    std::vector<double> zl;
    // 软约束上界 L1 权重
    std::vector<double> zu;
    // HPIPM 软约束 reverse map（未软化位置为 -1）
    std::vector<int> idxs_rev;
    // ====================================================
    // 跨迭代热启动缓存
    // ====================================================
    // 仅显式指定的单次原始变量初值。
    QPSolution warm_start_cache_;
    // 当前缓存是否可用；维度不匹配或求解失败时必须置为 false
    bool has_warm_start_ = false;
    // 本次调用的实际IPM参数与统计。
    QPDiagnostics info;
    // 自构造以来所有成功 solve() 的 IPM 内部迭代次数累计值
    int total_iter_ = 0;
    // 清空热启动缓存，避免脏解污染下一次求解
    void clearWarmStartCache()
    {
        warm_start_cache_.x.clear();
        warm_start_cache_.u.clear();
        warm_start_cache_.s.clear();
        has_warm_start_ = false;
    }
    // 校验缓存维度是否与当前求解器构造维度一致
    bool isWarmStartCacheValid() const
    {
        if (static_cast<int>(warm_start_cache_.x.size()) != N + 1
            || static_cast<int>(warm_start_cache_.u.size()) != N) {
            return false;
        }
        for (int k = 0; k <= N; ++k) {
            if (warm_start_cache_.x[k].size() != nx || !warm_start_cache_.x[k].allFinite()) {
                return false;
            }
        }
        for (int k = 0; k < N; ++k) {
            if (warm_start_cache_.u[k].size() != nu || !warm_start_cache_.u[k].allFinite()) {
                return false;
            }
        }
        if (ns > 0) {
            if (static_cast<int>(warm_start_cache_.s.size()) != N + (slacks.back() > 0)) {
                return false;
            }
            for (int k = 0; k < static_cast<int>(warm_start_cache_.s.size()); ++k) {
                if (warm_start_cache_.s[k].size() != slacks[k] || !warm_start_cache_.s[k].allFinite()) {
                    return false;
                }
            }
        }
        return true;
    }
    // 将缓存中的 primal 解写入 HPIPM qp_sol，供本次 IPM 作为热启动初值
    void applyWarmStartToQpSol()
    {
        for (int k = 0; k <= N; ++k) {
            d_ocp_qp_sol_set_x(k, warm_start_cache_.x[k].data(), &qp_sol);
        }
        for (int k = 0; k < N; ++k) {
            d_ocp_qp_sol_set_u(k, warm_start_cache_.u[k].data(), &qp_sol);
        }
        if (ns > 0) {
            for (int k = 0; k <= N; ++k) {
                if (slacks[k] == 0) {
                    continue;
                }
                // 本仓库软约束仅用作上界松弛，因此复用 su
                d_ocp_qp_sol_set_su(k, warm_start_cache_.s[k].data(), &qp_sol);
            }
        }
    }
};

HPIPMQPSolver::HPIPMQPSolver(int N, int nx, int nu, int nbx, int nbu, int ng,
    int ns, int cond_N)
    : pimpl_(std::make_unique<Impl>())
{
    if (N <= 0 || nx <= 0 || nu <= 0 || ng < 0 || ns < 0) {
        throw std::invalid_argument("HPIPMQPSolver: dimensions must be positive (ng/ns may be 0)");
    }
    if (nbx < 0 || nbx > nx || nbu < 0 || nbu > nu) {
        throw std::invalid_argument("HPIPMQPSolver: nbx/nbu out of valid range");
    }
    if (cond_N < -1 || cond_N == 0 || cond_N > N) {
        throw std::invalid_argument(
            "HPIPMQPSolver: cond_N must be -1 or a macro-step in [1, N]");
    }
    pimpl_->N = N;
    pimpl_->nx = nx;
    pimpl_->nu = nu;
    pimpl_->nbx = nbx;
    pimpl_->nbu = nbu;
    pimpl_->ng = ng;
    pimpl_->ns = ns;
    pimpl_->cond_N = cond_N;
    // 当前凝聚路径不支持软行，有松弛时使用原始OCP维度。
    pimpl_->use_partial_condensing = (cond_N > 0 && cond_N < N && ns == 0);
}

void HPIPMQPSolver::initialize(const QPData& data)
{
    const int N = pimpl_->N, nx = pimpl_->nx, nu = pimpl_->nu;
    const int nbx = pimpl_->nbx, nbu = pimpl_->nbu, ng = pimpl_->ng;
    const int ns = pimpl_->ns, cond_N = pimpl_->cond_N;
    if (!pimpl_->rows.empty()) {
        pimpl_->clearWarmStartCache();
    }
    pimpl_->rows = data.active_rows;
    pimpl_->slacks.resize(N+1);
    for (int k = 0; k <= N; ++k) {
        pimpl_->slacks[k] = data.softAt(k).ns;
    }
    // 构造原始 OCP QP 维度
    pimpl_->dim_mem = AlignedBuffer(d_ocp_qp_dim_memsize(N));
    d_ocp_qp_dim_create(N, &pimpl_->dim, pimpl_->dim_mem.data());
    std::vector<int> nx_arr(N + 1, nx);
    std::vector<int> nu_arr(N + 1, 0);
    for (int k = 0; k < N; ++k) {
        nu_arr[k] = nu;
    }
    std::vector<int> nbx_arr(N + 1, nbx);
    std::vector<int> nbu_arr(N + 1, 0);
    for (int k = 0; k < N; ++k) {
        nbu_arr[k] = nbu;
    }
    auto& ng_arr = pimpl_->rows;
    auto& ns_arr = pimpl_->slacks;
    d_ocp_qp_dim_set_all(nx_arr.data(), nu_arr.data(), nbx_arr.data(),
        nbu_arr.data(), ng_arr.data(), ns_arr.data(), &pimpl_->dim);

    // 构造原始 QP 与解结构
    pimpl_->qp_mem = AlignedBuffer(d_ocp_qp_memsize(&pimpl_->dim));
    d_ocp_qp_create(&pimpl_->dim, &pimpl_->qp, pimpl_->qp_mem.data());
    pimpl_->qp_sol_mem = AlignedBuffer(d_ocp_qp_sol_memsize(&pimpl_->dim));
    d_ocp_qp_sol_create(&pimpl_->dim, &pimpl_->qp_sol, pimpl_->qp_sol_mem.data());

    if (!pimpl_->use_partial_condensing) {
        // 无凝聚：使用 HPIPM solver API
        pimpl_->arg_mem = AlignedBuffer(d_ocp_qp_solver_arg_memsize(&pimpl_->dim));
        d_ocp_qp_solver_arg_create(&pimpl_->dim, &pimpl_->arg, pimpl_->arg_mem.data());
        d_ocp_qp_solver_arg_set_default(ROBUST, &pimpl_->dim, &pimpl_->arg);
        pimpl_->ws_mem = AlignedBuffer(d_ocp_qp_solver_ws_memsize(&pimpl_->dim, &pimpl_->arg));
        d_ocp_qp_solver_ws_create(&pimpl_->dim, &pimpl_->arg, &pimpl_->ws, pimpl_->ws_mem.data());
    } else {
        // Partial Condensing：cond_N 为宏观步数，block_size 由 HPIPM 自动计算
        pimpl_->block_size.resize(cond_N + 1);
        d_part_cond_qp_compute_block_size(N, cond_N, pimpl_->block_size.data());

        pimpl_->cond_dim_mem = AlignedBuffer(d_ocp_qp_dim_memsize(cond_N));
        d_ocp_qp_dim_create(cond_N, &pimpl_->cond_dim, pimpl_->cond_dim_mem.data());
        d_part_cond_qp_compute_dim(
            &pimpl_->dim, pimpl_->block_size.data(), &pimpl_->cond_dim);

        pimpl_->cond_qp_mem = AlignedBuffer(d_ocp_qp_memsize(&pimpl_->cond_dim));
        d_ocp_qp_create(&pimpl_->cond_dim, &pimpl_->cond_qp, pimpl_->cond_qp_mem.data());
        pimpl_->cond_qp_sol_mem = AlignedBuffer(d_ocp_qp_sol_memsize(&pimpl_->cond_dim));
        d_ocp_qp_sol_create(
            &pimpl_->cond_dim, &pimpl_->cond_qp_sol, pimpl_->cond_qp_sol_mem.data());

        pimpl_->cond_arg_mem = AlignedBuffer(d_part_cond_qp_arg_memsize(cond_N));
        d_part_cond_qp_arg_create(cond_N, &pimpl_->cond_arg, pimpl_->cond_arg_mem.data());
        d_part_cond_qp_arg_set_default(&pimpl_->cond_arg);

        pimpl_->cond_ws_mem = AlignedBuffer(
            d_part_cond_qp_ws_memsize(&pimpl_->dim, pimpl_->block_size.data(),
                &pimpl_->cond_dim, &pimpl_->cond_arg));
        d_part_cond_qp_ws_create(&pimpl_->dim, pimpl_->block_size.data(), &pimpl_->cond_dim,
            &pimpl_->cond_arg, &pimpl_->cond_ws, pimpl_->cond_ws_mem.data());

        // 凝聚后 QP 使用 IPM 直接求解
        pimpl_->ipm_arg_mem = AlignedBuffer(d_ocp_qp_ipm_arg_memsize(&pimpl_->cond_dim));
        d_ocp_qp_ipm_arg_create(
            &pimpl_->cond_dim, &pimpl_->ipm_arg, pimpl_->ipm_arg_mem.data());
        d_ocp_qp_ipm_arg_set_default(ROBUST, &pimpl_->ipm_arg);

        pimpl_->ipm_ws_mem = AlignedBuffer(
            d_ocp_qp_ipm_ws_memsize(&pimpl_->cond_dim, &pimpl_->ipm_arg));
        d_ocp_qp_ipm_ws_create(
            &pimpl_->cond_dim, &pimpl_->ipm_arg, &pimpl_->ipm_ws, pimpl_->ipm_ws_mem.data());
    }
    // 预生成边界变量索引
    pimpl_->idxbx.resize(N + 1);
    pimpl_->idxbu.resize(N + 1);
    for (int k = 0; k <= N; ++k) {
        pimpl_->idxbx[k].resize(nbx);
        for (int i = 0; i < nbx; ++i) {
            pimpl_->idxbx[k][i] = i;
        }
    }
    for (int k = 0; k <= N; ++k) {
        pimpl_->idxbu[k].resize(nbu);
        for (int i = 0; i < nbu; ++i) {
            pimpl_->idxbu[k][i] = i;
        }
    }
    // 预分配可复用临时缓冲：按阶段独立存储，防止 HPIPM setter 保存指针导致别名。
    // 构造期直接 resize 到固定长度，solve() 中只通过索引/拷贝写入，避免实时路径动态分配。
    if (ng > 0) {
        pimpl_->lg_mask.assign(ng, 0.0);
        pimpl_->ug_backup.resize(N + 1);
        for (auto& buf : pimpl_->ug_backup) {
            buf.resize(ng);
        }
    }
    if (nbx > 0) {
        pimpl_->lbx_backup.resize(N + 1);
        pimpl_->ubx_backup.resize(N + 1);
        for (auto& buf : pimpl_->lbx_backup) {
            buf.resize(nbx);
        }
        for (auto& buf : pimpl_->ubx_backup) {
            buf.resize(nbx);
        }
    }
    if (nbu > 0) {
        pimpl_->lbu_backup.resize(N);
        pimpl_->ubu_backup.resize(N);
        for (auto& buf : pimpl_->lbu_backup) {
            buf.resize(nbu);
        }
        for (auto& buf : pimpl_->ubu_backup) {
            buf.resize(nbu);
        }
    }
    if (ns > 0) {
        pimpl_->soft_idxs.resize(ns);
        pimpl_->Zl.resize(ns);
        pimpl_->Zu.resize(ns);
        pimpl_->zl.resize(ns);
        pimpl_->zu.resize(ns);
    }
    if (nbu + nbx + ng > 0) {
        pimpl_->idxs_rev.assign(nbu + nbx + ng, -1);
    }
}

HPIPMQPSolver::~HPIPMQPSolver() = default;

void HPIPMQPSolver::setTolerance(double tol)
{
    if (!std::isfinite(tol) || tol <= 0.0) {
        throw std::invalid_argument("HPIPMQPSolver: tolerance must be a finite positive number");
    }
    pimpl_->tol = tol;
}

void HPIPMQPSolver::setWarmStart(const QPSolution& qp_sol)
{
    // 维度不匹配时退化到冷启动：清空缓存，静默返回，不影响后续 solve()
    if (static_cast<int>(qp_sol.x.size()) != pimpl_->N + 1
        || static_cast<int>(qp_sol.u.size()) != pimpl_->N) {
        pimpl_->clearWarmStartCache();
        return;
    }
    for (int k = 0; k <= pimpl_->N; ++k) {
        if (qp_sol.x[k].size() != pimpl_->nx) {
            pimpl_->clearWarmStartCache();
            return;
        }
    }
    for (int k = 0; k < pimpl_->N; ++k) {
        if (qp_sol.u[k].size() != pimpl_->nu) {
            pimpl_->clearWarmStartCache();
            return;
        }
    }
    // 松弛长度在solve端按实际节点布局复核。
    pimpl_->warm_start_cache_ = qp_sol;
    pimpl_->has_warm_start_ = true;
}

QPDiagnostics HPIPMQPSolver::diagnostics() const
{
    return pimpl_->info;
}

int HPIPMQPSolver::lastIterations() const
{
    return pimpl_->info.iterations;
}

int HPIPMQPSolver::totalIterations() const
{
    return pimpl_->total_iter_;
}

int HPIPMQPSolver::slackDim() const
{
    return pimpl_->ns;
}

QPSolverStatus HPIPMQPSolver::mapHpipmStatus(int status) const
{
    switch (status) {
    case SUCCESS:
        return QPSolverStatus::SUCCESS;
    case MAX_ITER:
        return QPSolverStatus::MAX_ITER_REACHED;
    case MIN_STEP:
        return QPSolverStatus::MINIMUM_STEP;
    case NAN_SOL:
        return QPSolverStatus::NAN_IN_SOLUTION;
    case INCONS_EQ:
        return QPSolverStatus::INFEASIBLE;
    default:
        return QPSolverStatus::UNKNOWN_ERROR;
    }
}

QPSolverStatus HPIPMQPSolver::solve(const QPData& qp_data, QPSolution& qp_sol)
{
    // 在输入校验前消费标志，拒绝异维输入也不会污染下一次重试。
    const bool requested = pimpl_->has_warm_start_;
    pimpl_->has_warm_start_ = false;
    pimpl_->info = {};
    // 校验 QPData 维度与求解器构造维度一致
    if (qp_data.N != pimpl_->N || qp_data.nx != pimpl_->nx || qp_data.nu != pimpl_->nu || qp_data.ng_max != pimpl_->ng) {
        qp_sol = {};
        return QPSolverStatus::INVALID_ARGUMENT;
    }
    // 校验 QPData 内部容器尺寸，防止外部修改 N 或清空 vector 后导致越界访问
    if (!qp_data.hasValidContainerSizes()) {
        qp_sol = {};
        return QPSolverStatus::INVALID_ARGUMENT;
    }
    const int N = pimpl_->N;
    const int nx = pimpl_->nx;
    const int nu = pimpl_->nu;
    const int nbx = pimpl_->nbx;
    const int nbu = pimpl_->nbu;
    const int ng = pimpl_->ng;
    const int ns = pimpl_->ns;
    const bool has_soft = ns > 0;
    if (!soft_constraint_validation::validate(qp_data)) {
        qp_sol = {};
        return QPSolverStatus::INVALID_ARGUMENT;
    }
    bool rebuild = pimpl_->rows != qp_data.active_rows;
    int max_soft = 0;
    for (int k = 0; k <= N; ++k) {
        const int count = qp_data.softAt(k).ns;
        max_soft = std::max(max_soft, count);
        rebuild = rebuild || pimpl_->slacks[k] != count;
    }
    if (max_soft != ns) {
        qp_sol = {};
        return QPSolverStatus::INVALID_ARGUMENT;
    }
    if (rebuild) {
        this->initialize(qp_data);
    }
    // 设置 QP 数据
    for (int k = 0; k < N; ++k) {
        d_ocp_qp_set_A(k, const_cast<double*>(qp_data.rawA(k)), &pimpl_->qp);
        d_ocp_qp_set_B(k, const_cast<double*>(qp_data.rawB(k)), &pimpl_->qp);
        d_ocp_qp_set_b(k, const_cast<double*>(qp_data.rawb(k)), &pimpl_->qp);
        d_ocp_qp_set_Q(k, const_cast<double*>(qp_data.rawQ(k)), &pimpl_->qp);
        d_ocp_qp_set_R(k, const_cast<double*>(qp_data.rawR(k)), &pimpl_->qp);
        d_ocp_qp_set_S(k, const_cast<double*>(qp_data.rawS(k)), &pimpl_->qp);
        d_ocp_qp_set_q(k, const_cast<double*>(qp_data.rawq(k)), &pimpl_->qp);
        d_ocp_qp_set_r(k, const_cast<double*>(qp_data.rawr(k)), &pimpl_->qp);
    }
    d_ocp_qp_set_Q(N, const_cast<double*>(qp_data.rawQ(N)), &pimpl_->qp);
    d_ocp_qp_set_q(N, const_cast<double*>(qp_data.rawq(N)), &pimpl_->qp);
    // 盒式边界：HPIPM C API 需要非 const 指针，且不能接收 ±inf，因此裁剪为大有限数
    constexpr double k_inf_bound = 1e12;
    auto clip_bound = [k_inf_bound](double v) {
        if (std::isinf(v)) {
            return v > 0.0 ? k_inf_bound : -k_inf_bound;
        }
        return v;
    };
    for (int k = 0; k <= N; ++k) {
        if (nbx > 0) {
            const double* raw_lbx = qp_data.rawLbx(k);
            const double* raw_ubx = qp_data.rawUbx(k);
            for (int i = 0; i < nbx; ++i) {
                pimpl_->lbx_backup[k][i] = clip_bound(raw_lbx[i]);
                pimpl_->ubx_backup[k][i] = clip_bound(raw_ubx[i]);
            }
            d_ocp_qp_set_idxbx(k, pimpl_->idxbx[k].data(), &pimpl_->qp);
            d_ocp_qp_set_lbx(k, pimpl_->lbx_backup[k].data(), &pimpl_->qp);
            d_ocp_qp_set_ubx(k, pimpl_->ubx_backup[k].data(), &pimpl_->qp);
        }
        if (nbu > 0 && k < N) {
            const double* raw_lbu = qp_data.rawLbu(k);
            const double* raw_ubu = qp_data.rawUbu(k);
            for (int i = 0; i < nbu; ++i) {
                pimpl_->lbu_backup[k][i] = clip_bound(raw_lbu[i]);
                pimpl_->ubu_backup[k][i] = clip_bound(raw_ubu[i]);
            }
            d_ocp_qp_set_idxbu(k, pimpl_->idxbu[k].data(), &pimpl_->qp);
            d_ocp_qp_set_lbu(k, pimpl_->lbu_backup[k].data(), &pimpl_->qp);
            d_ocp_qp_set_ubu(k, pimpl_->ubu_backup[k].data(), &pimpl_->qp);
        }
    }
    // 后端只分配有效行，填充不参加内点求解。列主序矩阵按真实行距压实。
    for (int k = 0; k <= N; ++k) {
        const int count = qp_data.active_rows[k];
        if (!count) {
            continue;
        }
        if (count == ng) {
            d_ocp_qp_set_C(k, const_cast<double*>(qp_data.rawC(k)), &pimpl_->qp);
            if (k < N) {
                d_ocp_qp_set_D(k, const_cast<double*>(qp_data.rawD(k)), &pimpl_->qp);
            }
        } else {
            pimpl_->packed_C = qp_data.C[k].topRows(count);
            d_ocp_qp_set_C(k, pimpl_->packed_C.data(), &pimpl_->qp);
            if (k < N) {
                pimpl_->packed_D = qp_data.D[k].topRows(count);
                d_ocp_qp_set_D(k, pimpl_->packed_D.data(), &pimpl_->qp);
            }
        }
        d_ocp_qp_set_lg_mask(k, pimpl_->lg_mask.data(), &pimpl_->qp);
        for (int j = 0; j < count; ++j) {
            pimpl_->ug_backup[k][j] = clip_bound(qp_data.d[k](j));
        }
        d_ocp_qp_set_ug(k, pimpl_->ug_backup[k].data(), &pimpl_->qp);
        const auto& soft = qp_data.softAt(k);
        if (!soft.ns) {
            continue;
        }
        const int offset = nbx + (k < N ? nbu : 0);
        std::fill(pimpl_->idxs_rev.begin(), pimpl_->idxs_rev.end(), -1);
        for (int j = 0; j < soft.ns; ++j) {
            const int index = offset + soft.idxs[j];
            pimpl_->soft_idxs[j] = index;
            pimpl_->idxs_rev[index] = j;
            pimpl_->Zl[j] = soft.Zl(j);
            pimpl_->Zu[j] = soft.Zu(j);
            pimpl_->zl[j] = soft.zl(j);
            pimpl_->zu[j] = soft.zu(j);
        }
        d_ocp_qp_set_Zl(k, pimpl_->Zl.data(), &pimpl_->qp);
        d_ocp_qp_set_Zu(k, pimpl_->Zu.data(), &pimpl_->qp);
        d_ocp_qp_set_zl(k, pimpl_->zl.data(), &pimpl_->qp);
        d_ocp_qp_set_zu(k, pimpl_->zu.data(), &pimpl_->qp);
        d_ocp_qp_set_idxs_rev(k, pimpl_->idxs_rev.data(), &pimpl_->qp);
        d_ocp_qp_set_idxs(k, pimpl_->soft_idxs.data(), &pimpl_->qp);
    }
    // 设置求解精度与迭代上限，并执行求解
    int iter_max = 1000;
    // HPIPM 内部对极接近 0 的变量仍有约 1e-7 的互补残差，因此 tol 不小于 1e-12
    double tol = std::max(pimpl_->tol, 1e-12);
    int status = 0;
    // solver接口会深拷贝参数，直接设置工作区实际使用的副本。
    auto& arg = pimpl_->use_partial_condensing ? pimpl_->ipm_arg : *pimpl_->ws.arg->ipm_arg;
    auto& ws = pimpl_->use_partial_condensing ? pimpl_->ipm_ws : *pimpl_->ws.ipm_ws;
    int mode = requested && pimpl_->isWarmStartCacheValid() ? 1 : 0;
    d_ocp_qp_ipm_arg_set_warm_start(&mode, &arg);
    pimpl_->info.warm_start = arg.warm_start;
    if (mode) {
        pimpl_->applyWarmStartToQpSol();
    }
    if (!pimpl_->use_partial_condensing) {
        d_ocp_qp_solver_set_iter_max(&iter_max, &pimpl_->ws);
        d_ocp_qp_solver_set_tol_stat(&tol, &pimpl_->ws);
        d_ocp_qp_solver_set_tol_eq(&tol, &pimpl_->ws);
        d_ocp_qp_solver_set_tol_ineq(&tol, &pimpl_->ws);
        d_ocp_qp_solver_set_tol_comp(&tol, &pimpl_->ws);
        d_ocp_qp_solver_solve(&pimpl_->qp, &pimpl_->qp_sol, &pimpl_->ws);
        d_ocp_qp_solver_get_status(&pimpl_->ws, &status);
        d_ocp_qp_solver_get_iter(&pimpl_->ws, &pimpl_->info.iterations);
    } else {
        // Partial Condensing：凝聚 -> 求解凝聚后 QP -> 展开解
        d_ocp_qp_ipm_arg_set_iter_max(&iter_max, &pimpl_->ipm_arg);
        d_ocp_qp_ipm_arg_set_tol_stat(&tol, &pimpl_->ipm_arg);
        d_ocp_qp_ipm_arg_set_tol_eq(&tol, &pimpl_->ipm_arg);
        d_ocp_qp_ipm_arg_set_tol_ineq(&tol, &pimpl_->ipm_arg);
        d_ocp_qp_ipm_arg_set_tol_comp(&tol, &pimpl_->ipm_arg);
        d_part_cond_qp_cond(
            &pimpl_->qp, &pimpl_->cond_qp, &pimpl_->cond_arg, &pimpl_->cond_ws);
        if (mode) {
            d_part_cond_qp_cond_sol(&pimpl_->qp, &pimpl_->cond_qp, &pimpl_->qp_sol,
                &pimpl_->cond_qp_sol, &pimpl_->cond_arg, &pimpl_->cond_ws);
        }
        d_ocp_qp_ipm_solve(
            &pimpl_->cond_qp, &pimpl_->cond_qp_sol, &pimpl_->ipm_arg, &pimpl_->ipm_ws);
        d_ocp_qp_ipm_get_status(&pimpl_->ipm_ws, &status);
        d_ocp_qp_ipm_get_iter(&pimpl_->ipm_ws, &pimpl_->info.iterations);
        if (status == SUCCESS) {
            d_part_cond_qp_expand_sol(&pimpl_->qp, &pimpl_->cond_qp_sol, &pimpl_->qp_sol,
                &pimpl_->cond_arg, &pimpl_->cond_ws);
        }
    }
    auto& info = pimpl_->info;
    info.raw_status = status;
    d_ocp_qp_ipm_get_max_res_stat(&ws, &info.stationarity);
    d_ocp_qp_ipm_get_max_res_eq(&ws, &info.equality);
    d_ocp_qp_ipm_get_max_res_ineq(&ws, &info.inequality);
    d_ocp_qp_ipm_get_max_res_comp(&ws, &info.complementarity);
    if (status != SUCCESS) {
        // 求解失败时清空热启动缓存：用脏解做下一次热启动可能导致后续迭代被污染
        pimpl_->clearWarmStartCache();
        qp_sol = {};
        return this->mapHpipmStatus(status);
    }
    // 提取解
    qp_sol.resize(N, nx, nu, ns);
    for (int k = 0; k <= N; ++k) {
        d_ocp_qp_sol_get_x(k, &pimpl_->qp_sol, qp_sol.x[k].data());
    }
    for (int k = 0; k < N; ++k) {
        d_ocp_qp_sol_get_u(k, &pimpl_->qp_sol, qp_sol.u[k].data());
    }
    if (has_soft) {
        qp_sol.s.resize(N + (pimpl_->slacks.back() > 0));
        for (int k = 0; k <= N; ++k) {
            if (k < N || pimpl_->slacks[k]) {
                qp_sol.s[k].resize(pimpl_->slacks[k]);
            }
            if (pimpl_->slacks[k]) {
                d_ocp_qp_sol_get_su(k, &pimpl_->qp_sol, qp_sol.s[k].data());
            }
        }
    }
    pimpl_->total_iter_ += pimpl_->info.iterations;
    return QPSolverStatus::SUCCESS;
}
} // namespace stc_SQP
