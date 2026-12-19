#include <gtest/gtest.h>

#include <Eigen/Core>
#include <cmath>
#include <functional>
#include <stdexcept>
#include <vector>

#include "core/MINCO_THETA_S/minco_theta_s_esdf_penalty.h"
#include "core/MINCO_XY/minco_xy_esdf_penalty.h"
#include "core/NMPC/vehicle_circle_geometry.h"
#include "spatial/esdf_map.h"
#include "spatial/grid_map.h"
#include "vehicle/vehicle_footprint_model.h"
#include "vehicle/vehicle_params.h"

namespace apa_post_processor {
namespace {

// 墙场地图参数：第 0 列整列占据（直墙），最外圈在 ESDF 构建时同样被标记
// 占据。占据栅格中心的符号距离场在 x>=2*resolution 且远离其余边界圈的
// 区域严格满足 D=x、∇D=(1,0)——距离变换对线性函数精确、双线性插值对线性
// 场同样精确；紧邻墙面的第一个自由列（梯度 1.5）与中轴过渡带属折点污染区，
// 本文件的解析对拍一律避开该区域，图外契约另有专门用例
constexpr double kResolution = 0.125;
constexpr int kMapCols = 64;
constexpr int kMapRows = 64;
// 车辆与外圆模型参数（与既有路径同一碰撞模型）
constexpr double kVehicleLength = 4.3;
constexpr double kVehicleWidth = 1.8;
constexpr double kVehicleWheelbase = 2.7;
constexpr double kVehicleMaxSteer = 0.6;
constexpr double kVehicleMaxSteerRate = 0.8;
constexpr int kFootprintRows = 233;
constexpr int kOuterRowNum = 1;

// 五点中心差分 [-f(x+2h)+8f(x+h)-8f(x-h)+f(x-2h)]/(12h)，入参以"相对当前
// 取值的偏移量"为自变量
double CentralDifference5(const std::function<double(double)>& func,
                          double step) {
    return (-func(2.0 * step) + 8.0 * func(step) - 8.0 * func(-step) +
            func(-2.0 * step)) /
           (12.0 * step);
}

// 相对误差（分母至少取 1，避免解析值近零时伪报微小绝对误差）
double RelativeError(double analytic, double numeric) {
    return std::abs(analytic - numeric) / std::max(1.0, std::abs(analytic));
}

// 白盒测试用派生类：暴露 protected 的 F(l) 辅助雅可比（规范鼓励以
// protected + 派生类做白盒验证）
class TestableEsdfPenalty : public MincoXyEsdfPenalty {
   public:
    using MincoXyEsdfPenalty::MincoXyEsdfPenalty;
    // 转发到 protected 静态实现
    static Eigen::Matrix2d RotationJacobian(
        const Eigen::Vector2d& heading, double speed, double direction_sign,
        const Eigen::Vector2d& local_center) {
        return MincoXyEsdfPenalty::RotationJacobian(heading, speed,
                                                    direction_sign,
                                                    local_center);
    }
};

// 公共夹具：直墙 ESDF 地图 + 真实车辆外圆模型（外圆 3 个、局部圆心
// lx∈{-0.0833,1.35,2.7833}、ly=0、r_outer≈1.1505）
class MincoXyEsdfPenaltyTest : public ::testing::Test {
   protected:
    MincoXyEsdfPenaltyTest()
        : grid_map_(kResolution, kMapCols, kMapRows, Position{0.0, 0.0},
                    BuildWallCells()),
          esdf_map_(grid_map_),
          veh_params_(kVehicleLength, kVehicleWidth, kVehicleWheelbase,
                      kVehicleMaxSteer, kVehicleMaxSteerRate),
          footprint_model_(veh_params_, kFootprintRows, 2, kOuterRowNum),
          circle_centers_(vehicle_circle_geometry::ExtractLocalCircleCenters(
              footprint_model_, CircleType::OUTER)),
          circle_radius_(footprint_model_.getOuterRadius()) {}

    // 构造第 0 列整列占据的栅格（占据单元为栅格中心坐标序列）
    static std::vector<Position> BuildWallCells() {
        std::vector<Position> cells;
        cells.reserve(kMapRows);
        for (int row = 0; row < kMapRows; ++row) {
            cells.emplace_back(Position{0.0, row * kResolution});
        }
        return cells;
    }

    MincoXyConfig MakeConfig() const {
        MincoXyConfig config;
        return config;
    }

    MincoXyEsdfPenalty MakePenalty() const {
        return MincoXyEsdfPenalty(esdf_map_, footprint_model_, MakeConfig());
    }

    // 车头朝 +y（v̂=(0,1)）：全部外圆圆心 c_x 恒等于 σ.x（ly=0），墙场
    // 解析式 D=c_x、∇D=(1,0) 精确成立，可手推全部罚值与梯度
    static Eigen::Vector2d NoseYVelocity(double speed) {
        return {0.0, speed};
    }

    // 车头朝 +x（v̂=(1,0)）：圆心 x 坐标随外圆不同（c_x=σ.x+lx），
    // 用于覆盖"多外圆贡献量级不同"的情形
    static Eigen::Vector2d NoseXVelocity(double speed) {
        return {speed, 0.0};
    }

   protected:
    GridMap grid_map_;
    ESDFMap esdf_map_;
    VehicleParams veh_params_;
    VehicleFootprintModel footprint_model_;
    std::vector<Eigen::Vector2d> circle_centers_;
    double circle_radius_{0.0};
};

// 测试外圆集合与既有路径同源（数量与半径由同一提取器给出）。
// 因为撞模型不一致会让两条路径的安全语义不可比。
TEST_F(MincoXyEsdfPenaltyTest, CircleModelMatchesExtractor) {
    const MincoXyEsdfPenalty penalty = MakePenalty();
    EXPECT_EQ(penalty.circleCount(),
              static_cast<int>(circle_centers_.size()));
    EXPECT_EQ(penalty.circleCount(), 3);
    EXPECT_DOUBLE_EQ(penalty.circleRadius(), circle_radius_);
}

// 测试构造期配置校验：负 margin_safe、margin_comf 不大于 margin_safe、
// 负/非有限权重均抛 std::invalid_argument。
// 因为非法安全边界会静默污染全部下游优化目标。
TEST_F(MincoXyEsdfPenaltyTest, ConstructorThrowsOnInvalidConfig) {
    MincoXyConfig config = MakeConfig();
    config.margin_safe = -0.01;
    EXPECT_THROW(MincoXyEsdfPenalty(esdf_map_, footprint_model_, config),
                 std::invalid_argument);
    config = MakeConfig();
    config.margin_comf = config.margin_safe;
    EXPECT_THROW(MincoXyEsdfPenalty(esdf_map_, footprint_model_, config),
                 std::invalid_argument);
    config = MakeConfig();
    config.weight_safe = -1.0;
    EXPECT_THROW(MincoXyEsdfPenalty(esdf_map_, footprint_model_, config),
                 std::invalid_argument);
    config = MakeConfig();
    config.weight_comf = std::nan("");
    EXPECT_THROW(MincoXyEsdfPenalty(esdf_map_, footprint_model_, config),
                 std::invalid_argument);
}

// 测试舒适缓冲边界之外代价与梯度严格为零。
// 因为双重惩罚是两段外点罚，圆心距离不小于 r+margin_comf 时两段都不激活。
TEST_F(MincoXyEsdfPenaltyTest, ZeroOutsideComfortMargin) {
    const MincoXyEsdfPenalty penalty = MakePenalty();
    // 车头朝 +x 时圆心 x=σ.x+lx，取 σ.x 使最近圆心也在 r+margin_comf 之外
    const double x0 = circle_radius_ + penalty.config().margin_comf + 0.1;
    const MincoXyEsdfPointCost result =
        penalty.evaluatePoint({x0, 2.5}, NoseXVelocity(0.5), 1.0);
    EXPECT_DOUBLE_EQ(result.cost, 0.0);
    EXPECT_TRUE(result.d_position.isZero());
    EXPECT_TRUE(result.d_velocity.isZero());
}

// 测试 d=r+margin_comf 边界处代价光滑归零：max(0,C)³ 在 C=0 处值与一阶导
// 均为零，边界两侧 C¹ 连续。
// 因为若边界处出现跳变，L-BFGS 的割线曲率条件会被折不连续污染。
TEST_F(MincoXyEsdfPenaltyTest, BoundaryAtComfortMarginIsContinuous) {
    const MincoXyEsdfPenalty penalty = MakePenalty();
    // 车头朝 +y：全部圆心 c_x=σ.x，令 σ.x 恰为 r+margin_comf
    const double boundary_x = circle_radius_ + penalty.config().margin_comf;
    const MincoXyEsdfPointCost on_boundary =
        penalty.evaluatePoint({boundary_x, 2.5}, NoseYVelocity(0.5), 1.0);
    EXPECT_NEAR(on_boundary.cost, 0.0, 1e-12);
    // 边界内侧 1 mm：舒适段激活、代价严格为正；外侧 1 mm：严格为零
    EXPECT_GT(
        penalty.evaluatePoint({boundary_x - 1e-3, 2.5}, NoseYVelocity(0.5),
                              1.0)
            .cost,
        0.0);
    EXPECT_DOUBLE_EQ(
        penalty.evaluatePoint({boundary_x + 1e-3, 2.5}, NoseYVelocity(0.5),
                              1.0)
            .cost,
        0.0);
}

// 测试硬安全段与舒适段的分段语义：仅舒适段激活时代价只含舒适层，进入
// r+margin_safe 后两层同时激活。因为"safe 段独立门限"是双标准机制的核心
// 语义，混层会让硬安全边界的实际位置偏离配置。
TEST_F(MincoXyEsdfPenaltyTest, SafeAndComfortLayersActivateIndependently) {
    const MincoXyConfig config = MakeConfig();
    const MincoXyEsdfPenalty penalty(esdf_map_, footprint_model_, config);
    // 圆心 x = σ.x（车头朝 +y），选 σ.x 使 C_safe<0<C_comf
    const double x0 = circle_radius_ + 0.5 * (config.margin_safe +
                                               config.margin_comf);
    const MincoXyEsdfPointCost comfort_only =
        penalty.evaluatePoint({x0, 2.5}, NoseYVelocity(0.5), 1.0);
    const double c_comf = circle_radius_ + config.margin_comf - x0;
    EXPECT_NEAR(comfort_only.cost,
                config.weight_comf * c_comf * c_comf * c_comf *
                    static_cast<double>(penalty.circleCount()),
                1e-12);
    // 进入硬安全段：两层同时激活，代价严格大于仅舒适层
    const double x_safe = circle_radius_ + config.margin_safe - 0.01;
    const MincoXyEsdfPointCost both_layers =
        penalty.evaluatePoint({x_safe, 2.5}, NoseYVelocity(0.5), 1.0);
    EXPECT_GT(both_layers.cost, comfort_only.cost);
}

// 测试墙场闭式解的罚值与梯度（车头朝 +x 档）：圆心 x 随外圆不同，
// ∂cost/∂σ=(-Σ factor_e, 0)、∂cost/∂σ̇=0。
// 因为 v̂ 垂直于墙面法向时刚体绕车头的转动位移全部落在 y 方向，
// 与只在 x 方向变化的直线墙不发生一阶耦合——这一"零敏感性"是几何链的
// 可判别特征，链式法则写错（多算或漏算 F 的行列）会立刻被该断言抓住。
TEST_F(MincoXyEsdfPenaltyTest, HandDerivedWallFieldForNoseAlongX) {
    const MincoXyConfig config = MakeConfig();
    const MincoXyEsdfPenalty penalty(esdf_map_, footprint_model_, config);
    const double speed = 0.5;
    const Eigen::Vector2d position{0.9, 2.5};
    const MincoXyEsdfPointCost result =
        penalty.evaluatePoint(position, NoseXVelocity(speed), 1.0);
    double expected_cost = 0.0;
    double expected_factor_sum = 0.0;
    int active_circles = 0;
    for (const Eigen::Vector2d& local_center : circle_centers_) {
        const double center_x = position.x() + local_center.x();
        const double c_safe = circle_radius_ + config.margin_safe - center_x;
        const double c_comf = circle_radius_ + config.margin_comf - center_x;
        // 车头朝 +x 时前圆远离墙面，未激活的外圆不贡献代价与梯度
        if (c_safe > 0.0) {
            expected_cost += config.weight_safe * c_safe * c_safe * c_safe;
            expected_factor_sum += config.weight_safe * 3.0 * c_safe * c_safe;
            ++active_circles;
        }
        if (c_comf > 0.0) {
            expected_cost += config.weight_comf * c_comf * c_comf * c_comf;
            expected_factor_sum += config.weight_comf * 3.0 * c_comf * c_comf;
        }
    }
    // 至少一个外圆激活（否则本用例失去判别力）
    ASSERT_GT(active_circles, 0);
    EXPECT_NEAR(result.cost, expected_cost, 1e-9 * std::abs(expected_cost));
    EXPECT_NEAR(result.d_position.x(), -expected_factor_sum, 1e-9);
    EXPECT_DOUBLE_EQ(result.d_position.y(), 0.0);
    EXPECT_DOUBLE_EQ(result.d_velocity.x(), 0.0);
    EXPECT_DOUBLE_EQ(result.d_velocity.y(), 0.0);
}

// 测试墙场闭式解的罚值与梯度（车头朝 +y 档）：全部圆心 c_x=σ.x，共用一个
// 距离与约束值，∂cost/∂σ̇=-Σ_e factor_e·(η·lx,e/‖σ̇‖, 0)。
// 因为该档是 F(l) 的非零行（F=(η/‖σ̇‖)[[lx,ly],[0,0]]）唯一被激活的方向，
// 倒车符号（η=-1）也在此档可直接判别。
TEST_F(MincoXyEsdfPenaltyTest, HandDerivedWallFieldForNoseAlongY) {
    const MincoXyConfig config = MakeConfig();
    const MincoXyEsdfPenalty penalty(esdf_map_, footprint_model_, config);
    for (const double direction_sign : {1.0, -1.0}) {
        const double speed = 0.5;
        // 倒车沿 -y 行驶、车头仍朝 +y：η=-1 时 σ̇=η·‖σ̇‖·v̂
        const Eigen::Vector2d velocity = direction_sign * NoseYVelocity(speed);
        const Eigen::Vector2d position{0.9, 2.5};
        const MincoXyEsdfPointCost result =
            penalty.evaluatePoint(position, velocity, direction_sign);
        double expected_cost = 0.0;
        double expected_factor_sum = 0.0;
        double expected_lx_weighted = 0.0;
        for (const Eigen::Vector2d& local_center : circle_centers_) {
            const double center_x = position.x();
            const double c_safe =
                circle_radius_ + config.margin_safe - center_x;
            const double c_comf =
                circle_radius_ + config.margin_comf - center_x;
            const double factor = config.weight_safe * 3.0 * c_safe * c_safe +
                                  config.weight_comf * 3.0 * c_comf * c_comf;
            expected_cost +=
                config.weight_safe * c_safe * c_safe * c_safe +
                config.weight_comf * c_comf * c_comf * c_comf;
            expected_factor_sum += factor;
            expected_lx_weighted += factor * local_center.x();
        }
        EXPECT_NEAR(result.cost, expected_cost, 1e-9 * std::abs(expected_cost));
        EXPECT_NEAR(result.d_position.x(), -expected_factor_sum, 1e-9);
        EXPECT_DOUBLE_EQ(result.d_position.y(), 0.0);
        // ∂cost/∂σ̇ = -Σ_e factor_e·(η·lx,e/‖σ̇‖, 0)
        EXPECT_NEAR(result.d_velocity.x(),
                    -direction_sign * expected_lx_weighted / speed, 1e-6);
        EXPECT_DOUBLE_EQ(result.d_velocity.y(), 0.0);
    }
}

// 测试 F(l) 与论文式 (31) 一致：实现的等价展开式
// F=(η/‖σ̇‖)(I-v̂v̂ᵀ)(lx I-ly B) 必须与原文形式
// F=η(l,Bl)ᵀ/‖σ̇‖-σ̇(Rl)ᵀ/‖σ̇‖² 逐分量相等（任意车头方向）。
// 因为式 (31) 是本层几何链唯一的"外部权威"，两者若不一致说明实现引入了
// 自己发明的雅可比。
TEST_F(MincoXyEsdfPenaltyTest, RotationJacobianMatchesPaperForm) {
    const Eigen::Vector2d local_center{1.35, 0.4};
    for (const double direction_sign : {1.0, -1.0}) {
        for (const double angle : {0.0, 0.7, 2.1, -1.3}) {
            const double speed = 0.35;
            const Eigen::Vector2d heading(std::cos(angle), std::sin(angle));
            const Eigen::Vector2d velocity = direction_sign * speed * heading;
            const Eigen::Matrix2d actual =
                TestableEsdfPenalty::RotationJacobian(heading, speed,
                                                      direction_sign,
                                                      local_center);
            // 原文形式：Θ=(l,Bl)ᵀ 为 2×2 矩阵（行 l 与 Bl）、Rl=η(l,Bl)σ̇/‖σ̇‖
            Eigen::Matrix2d theta;
            theta << local_center.x(), local_center.y(), -local_center.y(),
                local_center.x();
            // (l,Bl) 的列是 l 与 Bl，(l,Bl)=Θᵀ，故 Rl=ηΘᵀσ̇/‖σ̇‖
            const Eigen::Vector2d rotated =
                direction_sign * (theta.transpose() * velocity) / speed;
            const Eigen::Matrix2d expected =
                direction_sign * theta / speed -
                velocity * rotated.transpose() / (speed * speed);
            EXPECT_LT((actual - expected).cwiseAbs().maxCoeff(), 1e-12);
        }
    }
}

// 测试单约束点梯度经五点中心差分对拍（光滑单元内、远离 max(0,C)³ 折点）。
// 因为 ∂/∂σ 与 ∂/∂σ̇ 两条链是式 (10)–(14) 反传的前端，前端错一个分量都会
// 在整条链上静默放大。
TEST_F(MincoXyEsdfPenaltyTest, PointGradientsMatchCentralDifference) {
    const MincoXyEsdfPenalty penalty = MakePenalty();
    constexpr double kStep = 1e-6;
    const double speed = 0.5;
    for (const double direction_sign : {1.0, -1.0}) {
        // 车头朝 +y 且两段约束均激活：解析场 D=c_x 在全模板范围内成立
        const Eigen::Vector2d position{0.9, 3.0};
        const Eigen::Vector2d velocity = direction_sign * NoseYVelocity(speed);
        const MincoXyEsdfPointCost base =
            penalty.evaluatePoint(position, velocity, direction_sign);
        ASSERT_GT(base.cost, 0.0);
        for (int component = 0; component < 4; ++component) {
            auto cost_at = [&](double offset) {
                Eigen::Vector2d perturbed_position = position;
                Eigen::Vector2d perturbed_velocity = velocity;
                if (component < 2) {
                    perturbed_position(component) += offset;
                } else {
                    perturbed_velocity(component - 2) += offset;
                }
                return penalty
                    .evaluatePoint(perturbed_position, perturbed_velocity,
                                   direction_sign)
                    .cost;
            };
            const double numeric = CentralDifference5(cost_at, kStep);
            const double analytic = (component < 2)
                                        ? base.d_position(component)
                                        : base.d_velocity(component - 2);
            EXPECT_LT(RelativeError(analytic, numeric), 1e-6)
                << "component=" << component
                << " direction_sign=" << direction_sign;
        }
    }
}

// 测试蠕行速度（‖σ̇‖=v̄）下 R、圆心、罚值与梯度全部有限且方向正确。
// 因为换挡点与首末边界恒以蠕行速度运行，该速率是几何链上频率最高的
// 工作点，1/‖σ̇‖ 与 1/‖σ̇‖² 的放大在此必须仍然良态。
TEST_F(MincoXyEsdfPenaltyTest, CreepSpeedStaysFiniteAndDirectional) {
    const MincoXyConfig config = MakeConfig();
    const MincoXyEsdfPenalty penalty(esdf_map_, footprint_model_, config);
    const double creep_speed = config.creep_speed;
    const Eigen::Vector2d position{0.9, 2.5};
    const MincoXyEsdfPointCost result =
        penalty.evaluatePoint(position, NoseYVelocity(creep_speed), 1.0);
    EXPECT_TRUE(std::isfinite(result.cost));
    EXPECT_TRUE(result.d_position.allFinite());
    EXPECT_TRUE(result.d_velocity.allFinite());
    EXPECT_GT(result.cost, 0.0);
    // 方向正确：Σ factor_e·lx,e > 0（前圆权重更大）
    EXPECT_LT(result.d_velocity.x(), 0.0);
    EXPECT_LT(result.d_position.x(), 0.0);
    // 更小的速率（1e-6）仍有限：仅有量级放大、不出现溢出
    const MincoXyEsdfPointCost tiny =
        penalty.evaluatePoint(position, NoseYVelocity(1e-6), 1.0);
    EXPECT_TRUE(std::isfinite(tiny.cost));
    EXPECT_TRUE(tiny.d_velocity.allFinite());
}

// 测试非法输入被显式拒绝：零速度（方向未定义）、非有限位置/速度、
// 非法方向签名。因为静默接受会让 NaN/Inf 直接流进优化目标。
TEST_F(MincoXyEsdfPenaltyTest, InvalidPointInputsAreRejected) {
    const MincoXyEsdfPenalty penalty = MakePenalty();
    EXPECT_THROW(penalty.evaluatePoint({1.0, 1.0}, {0.0, 0.0}, 1.0),
                 std::invalid_argument);
    EXPECT_THROW(penalty.evaluatePoint({1.0, 1.0}, {std::nan(""), 0.1}, 1.0),
                 std::invalid_argument);
    EXPECT_THROW(penalty.evaluatePoint({1.0, std::nan("")}, {0.1, 0.0}, 1.0),
                 std::invalid_argument);
    EXPECT_THROW(penalty.evaluatePoint({1.0, 1.0}, {0.1, 0.0}, 0.0),
                 std::invalid_argument);
    // F(l) 静态入口（白盒对拍入口）同样拒绝非法输入，防御纵深
    const Eigen::Vector2d heading(0.0, 1.0);
    EXPECT_THROW(TestableEsdfPenalty::RotationJacobian(heading, 0.0, 1.0,
                                                       {1.0, 0.0}),
                 std::invalid_argument);
    EXPECT_THROW(TestableEsdfPenalty::RotationJacobian(heading, 1.0, 1.0,
                                                       {std::nan(""), 0.0}),
                 std::invalid_argument);
    EXPECT_THROW(TestableEsdfPenalty::RotationJacobian(heading, 1.0, 0.0,
                                                       {1.0, 0.0}),
                 std::invalid_argument);
    EXPECT_THROW(TestableEsdfPenalty::RotationJacobian(heading, 1.0, -2.0,
                                                       {1.0, 0.0}),
                 std::invalid_argument);
}

// 测试图外查询契约：圆心越出地图后按实心障碍处理——恢复距离随穿透深度
// 线性增长、恢复梯度恒指向图内（水平方向恒为 +x），因此
// ① 模块代价与"直接用查询结果按同一罚形态复算"一致（图外被原样消费、
// 没有额外特判）、② 位置梯度沿 +x 方向为负（把车推回图内会降代价）、
// ③ 穿透越深梯度幅值越大。
TEST_F(MincoXyEsdfPenaltyTest, OutOfMapPenetrationGrowsAndRecoversInward) {
    const MincoXyConfig config = MakeConfig();
    const MincoXyEsdfPenalty penalty(esdf_map_, footprint_model_, config);
    // 车头朝 +y：全部圆心 c_x=σ.x；σ.x<0 时整车轮子在地图左外侧
    const double shallow_x = -0.2;
    const double deep_x = -0.6;
    const double speed = 0.5;
    const MincoXyEsdfPointCost shallow =
        penalty.evaluatePoint({shallow_x, 3.0}, NoseYVelocity(speed), 1.0);
    const MincoXyEsdfPointCost deep =
        penalty.evaluatePoint({deep_x, 3.0}, NoseYVelocity(speed), 1.0);
    EXPECT_TRUE(shallow.cost > 0.0);
    EXPECT_TRUE(deep.cost > shallow.cost);
    // 恢复梯度恒指向图内（+x）：位置梯度为负表示"向图内移动降代价"
    EXPECT_LT(shallow.d_position.x(), 0.0);
    EXPECT_LT(deep.d_position.x(), 0.0);
    EXPECT_GT(std::abs(deep.d_position.x()), std::abs(shallow.d_position.x()));
    // 穿透深度线性：两侧查询点圆心相同、仅横向偏移差 0.4 m
    const auto [shallow_dist, shallow_grad] =
        esdf_map_.getDistAndGrad(shallow_x, 3.0);
    const auto [deep_dist, deep_grad] =
        esdf_map_.getDistAndGrad(deep_x, 3.0);
    EXPECT_NEAR(deep_dist - shallow_dist, deep_x - shallow_x, 1e-12);
    EXPECT_NEAR(shallow_grad.x(), 1.0, 1e-12);
    EXPECT_NEAR(deep_grad.x(), 1.0, 1e-12);
    // 与直接查询结果按同一罚形态复算一致（每个外圆一次查询）
    double expected_cost = 0.0;
    double expected_factor_sum = 0.0;
    for (const Eigen::Vector2d& local_center : circle_centers_) {
        const auto [dist, grad] = esdf_map_.getDistAndGrad(
            shallow_x - local_center.y(), 3.0 + local_center.x());
        const double c_safe = circle_radius_ + config.margin_safe - dist;
        const double c_comf = circle_radius_ + config.margin_comf - dist;
        EXPECT_GT(c_safe, 0.0);
        EXPECT_GT(c_comf, 0.0);
        expected_cost += config.weight_safe * c_safe * c_safe * c_safe +
                         config.weight_comf * c_comf * c_comf * c_comf;
        expected_factor_sum += config.weight_safe * 3.0 * c_safe * c_safe +
                               config.weight_comf * 3.0 * c_comf * c_comf;
    }
    EXPECT_NEAR(shallow.cost, expected_cost, 1e-9 * std::abs(expected_cost));
    EXPECT_NEAR(shallow.d_position.x(), -expected_factor_sum, 1e-9);
}

// 测试折点污染区的定性行为：紧邻墙面的第一个自由栅格上，"双线性插值的
// 梯度场"与"插值距离场的真实导数"不一致（直墙场景 1.5 vs 1.0，见
// known-limitations 的 ESDF 条目），因此只做定性检查——代价有限为正、
// 位置梯度方向仍指向图内、幅值在真值的一半到两倍之间。
// 因为该区的解析梯度本来就与差分不一致，强行要求 1e-6 会把已知的存储/
// 插值折点误判成实现缺陷。
TEST_F(MincoXyEsdfPenaltyTest, CornerRegionGradientStaysQualitativelyCorrect) {
    const MincoXyConfig config = MakeConfig();
    const MincoXyEsdfPenalty penalty(esdf_map_, footprint_model_, config);
    const Eigen::Vector2d position{0.15, 3.0};
    const MincoXyEsdfPointCost result =
        penalty.evaluatePoint(position, NoseYVelocity(0.5), 1.0);
    EXPECT_TRUE(std::isfinite(result.cost));
    EXPECT_GT(result.cost, 0.0);
    EXPECT_LT(result.d_position.x(), 0.0);
    // 与解析场（∇D 应为 1）量级对照：允许 [0.5, 2.0] 倍的宽区间
    double analytic_factor_sum = 0.0;
    for (const Eigen::Vector2d& local_center : circle_centers_) {
        const double center_x = position.x();
        const double c_safe = circle_radius_ + config.margin_safe - center_x;
        const double c_comf = circle_radius_ + config.margin_comf - center_x;
        analytic_factor_sum += config.weight_safe * 3.0 * c_safe * c_safe +
                               config.weight_comf * 3.0 * c_comf * c_comf;
    }
    EXPECT_GT(std::abs(result.d_position.x()), 0.5 * analytic_factor_sum);
    EXPECT_LT(std::abs(result.d_position.x()), 2.0 * analytic_factor_sum);
}

// 测试与既有路径（MINCO_THETA_S 的 ESDF 双标准罚）在同一位姿、共享圆心处
// 的罚值一致：本路径的航向由平坦输出解析导出（θ=atan2(ησ̇_y,ησ̇_x)），
// 用同一 θ 显式对齐后两者的代价与位置梯度必须逐分量一致。
// 因为两条路径共享同一碰撞质量门与安全语义，若各自演化出不同的惩罚
// 形态，同一位姿会在两条路径上得到不同的安全判定。
TEST_F(MincoXyEsdfPenaltyTest, MatchesMincoThetaSEsdfPenaltyOnSharedPose) {
    MincoXyConfig xy_config = MakeConfig();
    const MincoXyEsdfPenalty xy_penalty(esdf_map_, footprint_model_, xy_config);
    MincoThetaSConfig theta_s_config;
    theta_s_config.margin_safe = xy_config.margin_safe;
    theta_s_config.margin_comf = xy_config.margin_comf;
    theta_s_config.weight_safe = xy_config.weight_safe;
    theta_s_config.weight_comf = xy_config.weight_comf;
    const MincoThetaSEsdfPenalty theta_s_penalty(esdf_map_, footprint_model_,
                                                 theta_s_config);
    const double x = 0.9;
    const double y = 2.5;
    const double speed = 0.5;
    // 车头朝 +y（θ=π/2）：两者圆心逐位同一表达式
    const MincoXyEsdfPointCost xy_cost =
        xy_penalty.evaluatePoint({x, y}, NoseYVelocity(speed), 1.0);
    const MincoThetaSEsdfPoseCost theta_s_cost =
        theta_s_penalty.evaluate(x, y, M_PI / 2.0);
    EXPECT_NEAR(xy_cost.cost, theta_s_cost.cost,
                1e-12 * std::abs(theta_s_cost.cost));
    EXPECT_NEAR(xy_cost.d_position.x(), theta_s_cost.gradient.x(),
                1e-12 * std::abs(theta_s_cost.gradient.x()));
    EXPECT_NEAR(xy_cost.d_position.y(), theta_s_cost.gradient.y(),
                1e-12 * std::abs(theta_s_cost.gradient.y()));
}

// 墙场 2 maneuver 问题实例：沿 +y 前进至换挡点后倒车返回 −y，车头（=ησ̇
// 方向）全程恒为 +y，圆心 x 坐标恒等于 σ.x——全部采样节点都落在 D=c_x、
// ∇D=(1,0) 精确成立的区域内（远离墙面折点、边界圈、地图角点与
// max(0,C)³ 折点）
struct WallProblem {
    MincoXyBoundaryCondition start;
    MincoXyBoundaryCondition end;
    MincoXyGearPoint gear;
    MincoXyManeuverInput first;
    MincoXyManeuverInput second;
};

WallProblem MakeWallProblem() {
    WallProblem problem;
    problem.start.position = {0.9, 1.6};
    problem.start.heading = M_PI / 2.0;
    problem.start.direction_sign = 1.0;
    // 末段为倒车（η=-1）：末速度为 -v̄·u(θ)，仍朝 +y 车头、沿 -y 行驶
    problem.end.position = {0.9, 1.2};
    problem.end.heading = M_PI / 2.0;
    problem.end.direction_sign = -1.0;
    problem.gear.position = {0.9, 2.8};
    problem.gear.heading = M_PI / 2.0;
    problem.first.num_pieces = 2;
    problem.first.duration = 1.2;
    problem.first.direction_sign = 1.0;
    problem.first.waypoints = {{0.9, 2.2}};
    problem.second.num_pieces = 1;
    problem.second.duration = 0.9;
    problem.second.direction_sign = -1.0;
    return problem;
}

MincoXyTrajectory BuildWallTrajectory(const WallProblem& problem) {
    MincoXyTrajectory trajectory(0.05);
    trajectory.setTrajectory(problem.start, problem.end, {problem.gear},
                             {problem.first, problem.second});
    return trajectory;
}

// 测试聚合代价与"手工按式 (62) 在同样的节点上求和"一致：端点梯形权重
// 1/2、内点权重 1，且代价与梯度的采样点集合严格同一
// （discretize-then-differentiate 红线）。
TEST_F(MincoXyEsdfPenaltyTest, AggregateCostMatchesNodeSummation) {
    MincoXyConfig config = MakeConfig();
    const MincoXyEsdfPenalty penalty(esdf_map_, footprint_model_, config);
    const MincoXyTrajectory trajectory = BuildWallTrajectory(MakeWallProblem());
    const MincoXyEsdfResult result = penalty.accumulate(trajectory);

    const int lambda = config.feasibility_sample_intervals;
    double expected_cost = 0.0;
    for (int maneuver = 0; maneuver < trajectory.numManeuvers(); ++maneuver) {
        const double piece_duration = trajectory.pieceDuration(maneuver);
        for (int piece = 0; piece < trajectory.numPieces(maneuver); ++piece) {
            for (int k = 0; k <= lambda; ++k) {
                const double tau = static_cast<double>(k) / lambda;
                const double local_time = tau * piece_duration;
                const MincoXyEsdfPointCost point = penalty.evaluatePoint(
                    trajectory.evaluatePiece(maneuver, piece, local_time, 0),
                    trajectory.evaluatePiece(maneuver, piece, local_time, 1),
                    trajectory.directionSign(maneuver));
                const double trapezoid = (k == 0 || k == lambda) ? 0.5 : 1.0;
                expected_cost +=
                    piece_duration / lambda * trapezoid * point.cost;
            }
        }
    }
    EXPECT_LT(RelativeError(result.cost, expected_cost), 1e-12);
    EXPECT_GT(result.cost, 0.0);
}

// 测试式 (10)–(14) 链反传：聚合罚对路径点/段时长/换挡位置/换挡方向角的
// 解析梯度经五点中心差分对拍，阈值按验收口径取相对误差 ≤1e-6。
// 因为位置项参与 ESDF 罚（0 阶导数进入系数梯度），其基函数行与时长补偿
// 项是本层独有的链条，缺项或错符号不会改变代价本身，只能靠差分检出。
TEST_F(MincoXyEsdfPenaltyTest, AggregateChainMatchesCentralDifference) {
    MincoXyConfig config = MakeConfig();
    const MincoXyEsdfPenalty penalty(esdf_map_, footprint_model_, config);
    constexpr double kStep = 1e-5;
    const WallProblem base_problem = MakeWallProblem();
    const MincoXyTrajectory base = BuildWallTrajectory(base_problem);
    const MincoXyEsdfResult result = penalty.accumulate(base);
    std::vector<MincoXyCoeffMatrix> gradient_x(result.gradients.x.size());
    std::vector<MincoXyCoeffMatrix> gradient_y(result.gradients.y.size());
    for (std::size_t maneuver = 0; maneuver < gradient_x.size(); ++maneuver) {
        gradient_x[maneuver] = result.gradients.x[maneuver];
        gradient_y[maneuver] = result.gradients.y[maneuver];
    }
    const MincoXyAdjointGradients adjoint =
        base.propagateAdjoint(gradient_x, gradient_y);
    // 路径点梯度（第一个 maneuver 的 1 个内部路径点）
    for (int dim = 0; dim < 2; ++dim) {
        auto cost_at = [&](double offset) {
            WallProblem perturbed = base_problem;
            perturbed.first.waypoints[0](dim) += offset;
            return penalty.accumulate(BuildWallTrajectory(perturbed)).cost;
        };
        const double numeric = CentralDifference5(cost_at, kStep);
        const double analytic = adjoint.waypoints[0][0](dim);
        EXPECT_LT(RelativeError(analytic, numeric), 1e-6);
    }
    // 段时长梯度（显式项 + 隐式项）
    for (int maneuver = 0; maneuver < 2; ++maneuver) {
        auto cost_at = [&](double offset) {
            WallProblem perturbed = base_problem;
            if (maneuver == 0) {
                perturbed.first.duration += offset;
            } else {
                perturbed.second.duration += offset;
            }
            return penalty.accumulate(BuildWallTrajectory(perturbed)).cost;
        };
        const double numeric = CentralDifference5(cost_at, kStep);
        const double analytic =
            result.gradients.durations[maneuver] + adjoint.durations[maneuver];
        EXPECT_LT(RelativeError(analytic, numeric), 1e-6);
    }
    // 换挡位置梯度（两侧 maneuver 的边界同时移动）
    for (int dim = 0; dim < 2; ++dim) {
        auto cost_at = [&](double offset) {
            WallProblem perturbed = base_problem;
            perturbed.gear.position(dim) += offset;
            return penalty.accumulate(BuildWallTrajectory(perturbed)).cost;
        };
        const double numeric = CentralDifference5(cost_at, kStep);
        EXPECT_LT(RelativeError(adjoint.gear_positions[0](dim), numeric), 1e-6);
    }
    // 换挡方向角梯度（式 72 极坐标链）
    auto cost_at_angle = [&](double offset) {
        WallProblem perturbed = base_problem;
        perturbed.gear.heading += offset;
        return penalty.accumulate(BuildWallTrajectory(perturbed)).cost;
    };
    const double numeric_angle = CentralDifference5(cost_at_angle, kStep);
    const double analytic_angle = MincoXyTrajectory::GearAngleGradient(
        0.05, base_problem.gear.heading, adjoint.gear_velocities[0]);
    EXPECT_LT(RelativeError(analytic_angle, numeric_angle), 1e-6);
}

// 测试未构建轨迹的错误语义与其它层统一：ESDF 罚聚合抛纯 std::logic_error
// （调用方状态机错误，而非入参非法）。
TEST_F(MincoXyEsdfPenaltyTest, UnbuiltTrajectoryThrowsLogicError) {
    const MincoXyEsdfPenalty penalty = MakePenalty();
    const MincoXyTrajectory empty(0.05);
    ASSERT_EQ(empty.numManeuvers(), 0);
    EXPECT_THROW(penalty.accumulate(empty), std::logic_error);
    // std::invalid_argument 是 std::logic_error 的派生类，须单独拦截确认
    try {
        penalty.accumulate(empty);
    } catch (const std::invalid_argument&) {
        FAIL() << "不应抛 std::invalid_argument";
    } catch (const std::logic_error&) {
        SUCCEED();
    }
}
}  // namespace
}  // namespace apa_post_processor
