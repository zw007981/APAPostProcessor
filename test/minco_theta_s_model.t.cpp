#include <gtest/gtest.h>

#include <iomanip>
#include <iostream>
#include <limits>

#include "../src/core/MINCO_THETA_S/minco_theta_s_solver.h"
#include "../src/core/MINCO_THETA_S/minco_theta_s_trace.h"
#include "../src/core/MINCO_THETA_S/theta_model.h"
#include "../src/util/data_loader.hpp"

namespace apa_post_processor {
namespace {
// 各入口同时测试正式装配和实验分支。
class SolverProbe : public MincoThetaSSolver {
   public:
    // 沿用正式构造校验。
    using MincoThetaSSolver::MincoThetaSSolver;
    // 复用正式装配以固定各组输入。
    using MincoThetaSSolver::buildProblem;
    // 公开对同一向量的代价与梯度。
    using MincoThetaSSolver::evaluateCostAndGradient;
};

class PreProbe : public MincoThetaSPreprocessor {
   public:
    // 沿用预处理权重校验。
    using MincoThetaSPreprocessor::MincoThetaSPreprocessor;
    // 取得正式跟踪锚点和换向位置。
    using MincoThetaSPreprocessor::buildProblem;
    // 暴露相同的外部输入。
    using MincoThetaSPreprocessor::evaluateCostAndGradient;
};

// 两阶段使用完全相同的几何、时间变量和候选换向点。
template <class TProblem>
TProblem Problem() {
    TProblem p;
    p.start_position = {0.347, 0.283};
    p.start = {{0.14, 0.11, -0.05}, {0.0, 0.23, 0.03}};
    p.end = {{0.23, -0.07, 0.03}, {0.0, -0.15, -0.03}};
    p.initial_durations = {0.85, 1.35, 1.12};
    p.initial_waypoints = {{0.27, 0.37}, {0.18, 0.83}};
    p.initial_final_arc_length = 0.52;
    p.cusp_segment_indices = {1};
    if constexpr (std::is_same_v<TProblem, MincoThetaSSolverProblem>) {
        p.target_position = {0.932, 0.42};
        p.target_theta = p.end.theta.pos;
    } else {
        p.track_positions = {{0.62, 0.36}, {1.13, 0.40}, {0.932, 0.42}};
    }
    return p;
}

// 非轴对齐外圆靠近孤立占据格。平面墙组另用纵向直墙。
GridMap Field(bool wall) {
    std::vector<Position> cells;
    cells.reserve(80);
    if (wall) {
        for (int i = 0; i < 80; ++i) {
            cells.emplace_back(-4.0 + 0.125 * i, 1.625);
        }
    } else {
        cells.emplace_back(1.75, 1.375);
        cells.emplace_back(0.75, 1.25);
    }
    return GridMap(0.125, 80, 80, {-4, -4}, cells);
}

// 每次只打开一个物理或几何项。末端等式单独求值并作差。
MincoThetaSConfig Weights(const std::string& term) {
    MincoThetaSConfig c;
    c.discretization = ThetaDiscretization::EXACT;
    const auto weight = [&](const std::string& name) {
        return term == "all" || term == name ? 1.0 : 0.0;
    };
    c.max_velocity = 0.3;
    c.max_acceleration = 0.33;
    c.max_steer_angle = 0.28;
    c.max_steer_rate = 0.12;
    c.weight_jerk_theta = 0.03 * weight("jerk");
    c.weight_jerk_s = 0.08 * weight("jerk");
    c.pre_epsilon_time = c.solver_epsilon_time = 0.05 * weight("time");
    c.pre_weight_velocity = c.solver_weight_velocity = weight("speed");
    c.pre_weight_acceleration = c.solver_weight_acceleration = weight("accel");
    c.pre_weight_steer_angle = c.solver_weight_steer_angle = weight("steer");
    c.pre_weight_steer_rate = c.solver_weight_steer_rate = weight("rate");
    c.pre_weight_gear_cusp = c.solver_weight_gear_cusp = weight("cusp");
    c.pre_weight_gear_cusp_theta = c.solver_weight_gear_cusp_theta =
        weight("yaw");
    c.pre_weight_duration_balance = c.solver_weight_duration_balance =
        weight("balance");
    c.pre_duration_balance_upper = c.solver_duration_balance_upper = 1.1;
    c.pre_duration_balance_lower = c.solver_duration_balance_lower = 0.9;
    c.weight_endpoint_track = weight("track");
    c.weight_safe = weight("safe");
    c.weight_comf = weight("comfort");
    return c;
}

// 全量约化坐标中心差分，另记小梯度及多步长的绝对误差。
template <class TFunction>
void Difference(const std::string& name, const Eigen::VectorXd& x,
                TFunction&& evaluate) {
    SCOPED_TRACE(name);
    Eigen::VectorXd analytic;
    const double cost = evaluate(x, analytic);
    ASSERT_GT(cost, 0.0);
    ASSERT_EQ(analytic.size(), x.size());
    ASSERT_TRUE(analytic.allFinite());
    const auto small_count = (analytic.array().abs() < 1.0).count();
    std::cout << "FD " << name << ' ' << small_count << ' '
              << std::setprecision(9) << cost;
    for (double h : {1e-4, 1e-5, 1e-6}) {
        double peak = 0.0;
        double small = 0.0;
        for (int i = 0; i < x.size(); ++i) {
            Eigen::VectorXd plus = x;
            Eigen::VectorXd minus = x;
            plus[i] += h;
            minus[i] -= h;
            Eigen::VectorXd scratch;
            const double positive = evaluate(plus, scratch);
            const double negative = evaluate(minus, scratch);
            const double diff = (positive - negative) / (2 * h);
            const double scale =
                std::max({1.0, std::abs(diff), std::abs(analytic[i])});
            peak = std::max(peak, std::abs(analytic[i] - diff) / scale);
            if (std::abs(analytic[i]) < 1.0) {
                small = std::max(small, std::abs(analytic[i] - diff));
            }
            if (h == 1e-6) {
                EXPECT_NEAR(diff, analytic[i], 1e-6 * scale) << i;
            }
        }
        std::cout << ' ' << peak << ' ' << small;
    }
    std::cout << std::setprecision(6) << '\n';
}

// 错误的航点数量不能被静默截断。两阶段打包和解包应互逆。
TEST(ThetaModel, VariableLayout) {
    auto a = Problem<MincoThetaSPreprocessorProblem>();
    auto b = Problem<MincoThetaSSolverProblem>();
    const auto x = a.initialGuess();
    EXPECT_EQ(x, b.initialGuess());
    const auto curve = theta_model::Build(a.start, a.end, a.numSegments(), x);
    for (int i = 0; i < curve.numSegments(); ++i) {
        EXPECT_NEAR(curve.duration(i), a.initial_durations[i], 1e-14);
        const auto end = curve.evaluateSegment(i, curve.duration(i), 0);
        if (i + 1 < curve.numSegments()) {
            EXPECT_LT((end - a.initial_waypoints[i]).norm(), 1e-12);
        } else {
            EXPECT_NEAR(end.y(), a.initial_final_arc_length, 1e-12);
        }
    }
    a.initial_waypoints.emplace_back(0.0, 0.0);
    b.initial_waypoints.emplace_back(0.0, 0.0);
    EXPECT_THROW(a.initialGuess(), std::invalid_argument);
    EXPECT_THROW(b.initialGuess(), std::invalid_argument);
}

// 同一运动学对象可配不同地图和外层罚权，逐次校验实际入参。
TEST(ThetaModel, ValidateMainEvaluationInputs) {
    const auto problem = Problem<MincoThetaSSolverProblem>();
    const auto x = problem.initialGuess();
    const auto config = Weights("all");
    const BicycleKinematicsExtractor model(config);
    const ESDFMap map(Field(false));
    const VehicleFootprintModel footprint({4.3, 1.8, 2.7, 0.6, 0.8}, 233, 2, 2);
    const MincoThetaSEsdfPenalty field(map, footprint, config);
    auto other = config;
    other.discretization = ThetaDiscretization::PAIRED;
    const MincoThetaSEsdfPenalty mismatch(map, footprint, other);
    const auto evaluate = [&](const MincoThetaSEsdfPenalty& penalty, double rho) {
        return theta_model::Evaluate(problem, model, x, penalty, {0, 0, rho});
    };
    const double first = evaluate(field, 1.0).cost.minco_theta_s_terminal;
    EXPECT_GT(first, 0.0);
    EXPECT_THROW(evaluate(mismatch, 1.0), std::invalid_argument);
    for (double rho : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(),
                       std::numeric_limits<double>::infinity()}) {
        EXPECT_THROW(evaluate(field, rho), std::invalid_argument);
    }
    EXPECT_DOUBLE_EQ(evaluate(field, 2.0).cost.minco_theta_s_terminal, 2 * first);
}

// 强制在同一向量上比较，避免浮点末位差经迭代放大干扰等价判据。
TEST(ThetaModel, LegacyEquivalence) {
    const auto pre = Problem<MincoThetaSPreprocessorProblem>();
    const auto main = Problem<MincoThetaSSolverProblem>();
    const ESDFMap map(Field(false));
    const VehicleFootprintModel footprint({4.3, 1.8, 2.7, 0.6, 0.8}, 233, 2, 2);
    auto c = Weights("all");
    const auto x = pre.initialGuess();
    for (bool initial : {true, false}) {
        Eigen::VectorXd old;
        Eigen::VectorXd shared;
        const auto run = [&](ThetaDiscretization mode,
                             Eigen::VectorXd& gradient) {
            c.discretization = mode;
            if (initial) {
                return PreProbe(c).evaluateCostAndGradient(pre, x, &gradient);
            }
            const MincoThetaSEsdfPenalty field(map, footprint, c);
            return SolverProbe(c).evaluateCostAndGradient(
                main, field, {0.2, -0.3, 2.0}, x, &gradient, nullptr);
        };
        const double a = run(ThetaDiscretization::BASELINE, old);
        const double b = run(ThetaDiscretization::SHARED, shared);
        EXPECT_NEAR(a, b, 1e-11);
        EXPECT_LT((old - shared).lpNorm<Eigen::Infinity>(), 1e-10);
        std::cout << "EQUIVALENCE " << initial << ' ' << std::abs(a - b) << ' '
                  << (old - shared).lpNorm<Eigen::Infinity>() << '\n';
    }
}

// 检查双余量与非零乘子并存，含所有内部航点、s_f及正负时间变量。
TEST(ThetaModel, TermwiseGradient) {
    const auto main = Problem<MincoThetaSSolverProblem>();
    const auto pre = Problem<MincoThetaSPreprocessorProblem>();
    const auto x = main.initialGuess();
    const VehicleFootprintModel footprint({4.3, 1.8, 2.7, 0.6, 0.8}, 233, 2, 2);
    const MincoThetaSMultiplierState state{0.2, -0.3, 2.0};
    for (const std::string term :
         {"jerk", "time", "speed", "accel", "steer", "rate", "cusp", "yaw",
          "balance", "track", "safe", "comfort", "terminal", "all", "wall"}) {
        const bool wall = term == "wall";
        const auto config = Weights(wall ? "all" : term);
        if (term != "jerk" && term != "terminal" && term != "safe" &&
            term != "comfort" && !wall) {
            const PreProbe processor(config);
            Difference("pre_" + term, x, [&](const auto& vars, auto& grad) {
                return processor.evaluateCostAndGradient(pre, vars, &grad);
            });
        }
        if (term == "track") {
            continue;
        }
        const ESDFMap field(Field(wall));
        const MincoThetaSEsdfPenalty penalty(field, footprint, config);
        const SolverProbe solver(config);
        const auto zero = Weights("terminal");
        const SolverProbe control(zero);
        const MincoThetaSEsdfPenalty inactive(field, footprint, zero);
        Difference("main_" + term, x, [&](const auto& vars, auto& grad) {
            double value = solver.evaluateCostAndGradient(main, penalty, state,
                                                          vars, &grad, nullptr);
            if (term != "terminal" && term != "all" && !wall) {
                Eigen::VectorXd other;
                value -= control.evaluateCostAndGradient(main, inactive, state,
                                                         vars, &other, nullptr);
                grad -= other;
            }
            return value;
        });
    }
}

// data1旧位置映射的搜索失败现场。冻结最后接受向量与首次试探，
// 逐级折半复验同一个方向，避免依赖求解器重新走入同一数值分支。
TEST(ThetaModel, RejectedDirection) {
    ::apa::post_processor::OptimizeRequest request;
    ASSERT_EQ(
        DataLoader::LoadProtoFromJsonFile("data/rub_park/data1.json", request),
        LoadResult::SUCCESS);
    const auto vehicle = VehicleParams::FromProto(request.vehicle());
    const auto path = Path::FromProto(request.initial_path());
    const ESDFMap map(GridMap::FromProto(request.environment()));
    const VehicleFootprintModel footprint(vehicle, 233, 2, 2);
    MincoThetaSConfig c;
    c.wheelbase = vehicle.wheelbase;
    c.max_acceleration =
        std::min(vehicle.max_accel, std::abs(vehicle.max_decel));
    c.max_steer_angle = vehicle.max_steer_angle;
    c.max_steer_rate = vehicle.max_steer_rate;
    const auto estimates = MincoThetaSManeuverSegmenter(c).segment(path);
    const Eigen::Vector2d start(path.front().x, path.front().y);
    const auto pre = MincoThetaSPreprocessor(c).preprocess(estimates, start);
    const auto problem = SolverProbe(c).buildProblem(estimates, pre, start);
    ASSERT_EQ(problem.variableCount(), 44);
    const Eigen::VectorXd accepted =
        (Eigen::VectorXd(44) << -2.7700505091108054, 0.49997573936227296,
         -2.744594562150066, 1.0391642724019103, -2.7003676482740464,
         0.6491681771489718, -2.5512902949989686, -0.24310032618705932,
         -2.4099033391138125, -1.1016770526745698, -2.1779096234094144,
         -2.486886286397716, -2.1291422895959906, -2.886731601920216,
         -1.9705544334695542, -2.0125397628595785, -1.8647329378216404,
         -1.8643500995376723, -1.6768620775292216, -2.962233521500476,
         -1.4122706113788936, -4.523147305841229, -1.3356755148594903,
         -5.258928551783614, -1.3558881904786915, -5.9146248085516255,
         -1.3693859356624802, -6.481654952564224, 2.0733886195740396,
         1.5617130647163224, 0.9930905487231988, 0.8081402765117328,
         0.49606429415060804, 1.1987513710811621, 0.7773137195047078,
         2.297896662798278, 2.4142823198853747, 1.4475710842062681,
         1.2803864990732277, 0.4611530286020662, 0.5225445420170676,
         0.7900729468067553, 1.6291151725972282, -6.776967231033242)
            .finished();
    const Eigen::VectorXd trial =
        (Eigen::VectorXd(44) << -2.7700245271663633, 0.4998616014816412,
         -2.7445778288786586, 1.0392543841309396, -2.700386690464024,
         0.6492359753819767, -2.551289876873482, -0.24302838441831692,
         -2.409868013268136, -1.101719404528698, -2.1778729118125386,
         -2.486900519502698, -2.1291296477394, -2.886452195870216,
         -1.9706245263908873, -2.012429191391107, -1.8648363069369882,
         -1.8641391032687136, -1.6769002739509073, -2.9623452970707738,
         -1.412316213830255, -4.5232319599374335, -1.3356961064089987,
         -5.258890322892257, -1.3558279915846125, -5.914560207576277,
         -1.3693309154583893, -6.481687910278282, 2.0733920920150766,
         1.5616592313400621, 0.9930900594140938, 0.8081059121041737,
         0.495967557917047, 1.1986984009911361, 0.7773085243710286,
         2.29786539448135, 2.4143461362816208, 1.4474997510555363,
         1.2804205069185925, 0.4610306798336273, 0.5225820179797565,
         0.7900769590811725, 1.629133827186854, -6.777012338922871)
            .finished();
    const Eigen::VectorXd direction = trial - accepted;
    const Eigen::VectorXd unit = direction.normalized();
    for (const auto mode :
         {ThetaDiscretization::SHARED, ThetaDiscretization::PAIRED,
          ThetaDiscretization::EXACT}) {
        c.discretization = mode;
        for (bool obstacles : {true, false}) {
            auto config = c;
            if (!obstacles) {
                config.weight_safe = 0;
                config.weight_comf = 0;
            }
            const MincoThetaSEsdfPenalty field(map, footprint, config);
            const BicycleKinematicsExtractor model(config);
            const auto eval = [&](const Eigen::VectorXd& vars) {
                return theta_model::Evaluate(problem, model, vars, field,
                                             {0, 0, 1});
            };
            const auto current = eval(accepted);
            constexpr double H = 1e-6;
            const double slope = current.gradient.dot(unit);
            const double fd = (eval(accepted + H * unit).cost.total -
                               eval(accepted - H * unit).cost.total) /
                              (2 * H);
            int rejected = 0;
            for (int i = 0; i < config.solver_lbfgs_max_linesearch; ++i) {
                const double step = std::ldexp(1.0, -i);
                const double limit =
                    current.cost.total + config.solver_lbfgs_ftol * step *
                                             current.gradient.dot(direction);
                if (eval(accepted + step * direction).cost.total > limit) {
                    ++rejected;
                }
            }
            std::cout << "DIRECTION " << static_cast<int>(mode) << ' '
                      << obstacles << ' ' << slope << ' ' << fd << ' '
                      << rejected << '\n';
            if (!obstacles || mode == ThetaDiscretization::EXACT) {
                EXPECT_NEAR(fd, slope, 1e-6 * std::max(1.0, std::abs(fd)));
            } else if (mode == ThetaDiscretization::SHARED) {
                EXPECT_LT(slope, 0);
                EXPECT_GT(fd, 0);
                EXPECT_EQ(rejected, config.solver_lbfgs_max_linesearch);
            }
        }
    }
}

// 在相同K上独立计时块分解，排除系数装配和双右端回代。
class FactorProbe : public MincoThetaSTrajectory {
   public:
    // 暴露实际K的三个块带。
    using MincoThetaSTrajectory::AssembleK;
};

// 对同一预处理结果加密两阶段网格，不重新优化任何变量。
void CompareDensity(const std::string& file) {
    SCOPED_TRACE(file);
    ::apa::post_processor::OptimizeRequest request;
    ASSERT_EQ(DataLoader::LoadProtoFromJsonFile(file, request),
              LoadResult::SUCCESS);
    const auto vehicle = VehicleParams::FromProto(request.vehicle());
    const auto path = Path::FromProto(request.initial_path());
    const ESDFMap map(GridMap::FromProto(request.environment()));
    const VehicleFootprintModel footprint(vehicle, 233, 2, 2);
    MincoThetaSConfig config;
    config.wheelbase = vehicle.wheelbase;
    config.max_steer_angle = vehicle.max_steer_angle;
    config.max_steer_rate = vehicle.max_steer_rate;
    config.max_acceleration =
        std::min(vehicle.max_accel, std::abs(vehicle.max_decel));
    const auto estimates = MincoThetaSManeuverSegmenter(config).segment(path);
    const Eigen::Vector2d start(path.front().x, path.front().y);
    const PreProbe pre(config);
    const auto initial = pre.preprocess(estimates, start);
    ASSERT_TRUE(initial.success);
    const auto problem = pre.buildProblem(estimates, start);
    const SolverProbe solver(config);
    const auto main = solver.buildProblem(estimates, initial, start);
    const auto x = main.initialGuess();
    const MincoThetaSMultiplierState state{0.2, -0.3, 1};
    EXPECT_EQ(x.size(), 3 * main.numSegments() - 1);
    const MincoThetaSEsdfPenalty old_field(map, footprint, config);
    Eigen::VectorXd g0, g1;
    const double old_pre = pre.evaluateCostAndGradient(problem, x, &g0);
    const double old_main =
        solver.evaluateCostAndGradient(main, old_field, state, x, &g1, nullptr);
    config.discretization = ThetaDiscretization::SHARED;
    const BicycleKinematicsExtractor kinematics(config);
    const MincoThetaSEsdfPenalty shared_field(map, footprint, config);
    const auto a = theta_model::Evaluate(problem, kinematics, x);
    const auto b =
        theta_model::Evaluate(main, kinematics, x, shared_field, state);
    const auto relative = [](const Eigen::VectorXd& old,
                             const Eigen::VectorXd& shared) {
        return (old - shared).lpNorm<Eigen::Infinity>() /
               std::max(1.0, old.lpNorm<Eigen::Infinity>());
    };
    EXPECT_NEAR(old_pre, a.cost.total, 1e-9 * std::max(1.0, old_pre));
    EXPECT_NEAR(old_main, b.cost.total, 1e-9 * std::max(1.0, old_main));
    EXPECT_LT(relative(g0, a.gradient), 1e-9);
    EXPECT_LT(relative(g1, b.gradient), 1e-9);
    std::cout << "FIXED " << file << ' ' << std::abs(old_pre - a.cost.total)
              << ' ' << relative(g0, a.gradient) << ' '
              << std::abs(old_main - b.cost.total) << ' '
              << relative(g1, b.gradient) << '\n';
    std::vector<BlockTridiagonalSolver::Block> lower, diagonal, upper;
    lower.reserve(main.numSegments() - 1);
    diagonal.reserve(main.numSegments());
    upper.reserve(main.numSegments() - 1);
    FactorProbe::AssembleK(main.initial_durations, lower, diagonal, upper);
    BlockTridiagonalSolver blocks;
    blocks.factorize(lower, diagonal, upper);
    constexpr int REPEAT = 50;
    const auto micros = [](auto span) {
        return std::chrono::duration<double, std::micro>(span).count() / REPEAT;
    };
    const auto start_time = std::chrono::steady_clock::now();
    for (int k = 0; k < REPEAT; ++k) {
        blocks.factorize(lower, diagonal, upper);
    }
    const double factor_us =
        micros(std::chrono::steady_clock::now() - start_time);
    config.discretization = ThetaDiscretization::EXACT;
    for (int n : {8, 16, 32, 64}) {
        config.solver_simpson_subintervals = n;
        config.pre_simpson_subintervals = n;
        const MincoThetaSEsdfPenalty penalty(map, footprint, config);
        const BicycleKinematicsExtractor model(config);
        const auto check =
            theta_model::Evaluate(main, model, x, penalty, state);
        ASSERT_EQ(check.gradient.size(), main.variableCount());
        const theta_model::Grid grid(initial.trajectory, start, n);
        EXPECT_EQ(grid.nodes().size(), main.numSegments() * (n + 1));
        theta_trace::Capture capture;
        for (int k = 0; k < REPEAT; ++k) {
            theta_model::Evaluate(problem, model, x);
            theta_model::Evaluate(main, model, x, penalty, state);
        }
        for (int index : {0, 1}) {
            const auto& sample = capture.profiles[index];
            ASSERT_EQ(sample.calls, REPEAT);
            std::cout << "DENSITY " << file << ' ' << index << ' ' << n << ' '
                      << main.numSegments() << ' ' << x.size() << ' '
                      << grid.nodes().size() << ' ' << factor_us << ' '
                      << micros(sample.build) << ' ' << micros(sample.sample)
                      << ' ' << micros(sample.field) << ' '
                      << micros(sample.reverse) << ' ' << micros(sample.total)
                      << '\n';
        }
    }
}

TEST(ThetaModel, FixedVariablesAtIncreasingDensity) {
    for (const auto& file :
         {"data/rub_park/data1.json", "data/mid_park/data3.json",
          "data/long_park/data6.json", "data/rub_park/data7.json"}) {
        CompareDensity(file);
    }
}
}
}
