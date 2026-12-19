#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "core/iLQR/ilqr_reference_builder.h"
#include "util/constants.h"
#include "util/data_loader.hpp"

namespace apa_post_processor {
namespace {

// 测试用车辆参数：本组件只消费轴距（δ = atan(L·κ)
// 反解），取与真实数据一致的 3.0 m
VehicleParams MakeVehicleParams() { return VehicleParams{4.9, 1.9, 3.0, 0.48}; }

// 从当前路径末端沿 x 轴追加直线路径点（步长 0.05 m，与 A* 点距一致）
void AppendXLine(Path* path, double x_from, double x_to, double theta) {
    const int count =
        static_cast<int>(std::round(std::abs(x_to - x_from) / 0.05));
    for (int i = 1; i <= count; ++i) {
        const double x = x_from + (x_to - x_from) * i / count;
        path->addPoint({x, 0.0, theta});
    }
}

// 构造 前进 1.0 m → 后退 0.7 m → 前进 0.5 m 的两次换挡路径
// （每段长度均为 0.05 m 的整数倍，cusp 恰好落在重采样网格点上）
Path BuildTwoShiftPath() {
    Path path;
    path.addPoint({0.0, 0.0, 0.0});
    AppendXLine(&path, 0.0, 1.0, 0.0);
    AppendXLine(&path, 1.0, 0.3, 0.0);
    AppendXLine(&path, 0.3, 0.8, 0.0);
    path.finalize();
    return path;
}

// 沿半径 radius、圆心 (0, radius) 的圆弧追加密集路径点：
// 起点为原点、起始朝向 0，切向角即圆心角 phi，采样弧长步长约 0.005 m
void AppendArc(Path* path, double radius, double phi_to) {
    const int count = static_cast<int>(std::round(phi_to * radius / 0.005));
    for (int i = 1; i <= count; ++i) {
        const double phi = phi_to * i / count;
        path->addPoint(
            {radius * std::sin(phi), radius * (1.0 - std::cos(phi)), phi});
    }
}

// 同圆弧反向走时车身航向变化反号，物理前轮角不变。
TEST(iLQRReferenceBuilderTest, ForwardAndReverseSharePhysicalSteering) {
    const iLQRReferenceBuilder builder(iLQRConfig{}, MakeVehicleParams());
    for (const int sign : {-1, 1}) {
        Path path;
        for (int i = 0; i <= 200; ++i) {
            const double theta = sign * i * 0.0005;
            path.addPoint({10.0 * std::sin(theta),
                           10.0 * (1.0 - std::cos(theta)), theta});
        }
        path.finalize();
        const auto reference = builder.build(path);
        for (const auto& state : reference.initial_states) {
            EXPECT_GT(sign * state(ILQR_IDX_V), 0.0);
            EXPECT_NEAR(state(ILQR_IDX_DELTA), std::atan(0.3), 1e-7);
        }
    }
}

// 测试等弧长重采样的间距均匀性与端点保持。
// 因为原始点列严格按 0.05 m 排布且总长按 0.05 m 整除，所以重采样结果必须
// 与原点列逐点重合；总长不整除时按全长归一，间距 = L / round(L / 0.05)，
// 首末点仍必须严格保持。
TEST(iLQRReferenceBuilderTest, StraightLineResamplesToUniformSpacing) {
    const iLQRReferenceBuilder builder(iLQRConfig{},
                                      MakeVehicleParams());
    Path path;
    path.addPoint({0.0, 0.0, 0.0});
    AppendXLine(&path, 0.0, 2.0, 0.0);
    path.finalize();

    const iLQRReference reference = builder.build(path);
    // 2.0 m / 0.05 m = 40 步、41 个参考位姿
    ASSERT_EQ(reference.poses.size(), 41);
    EXPECT_NEAR(reference.ds, 0.05, 1e-12);
    EXPECT_NEAR(reference.dt, 0.1, 1e-15);
    EXPECT_NEAR(reference.poses.front().x, 0.0, 1e-12);
    EXPECT_NEAR(reference.poses.back().x, 2.0, 1e-12);
    for (std::size_t k = 1; k < reference.poses.size(); ++k) {
        const double gap =
            std::hypot(reference.poses[k].x - reference.poses[k - 1].x,
                       reference.poses[k].y - reference.poses[k - 1].y);
        EXPECT_NEAR(gap, reference.ds, 1e-9);
        EXPECT_NEAR(reference.poses[k].theta, 0.0, 1e-12);
    }

    // 总长 1.03 m 不是 0.05 m 的整数倍：全长归一到 21 段，间距 1.03/21
    Path odd_path;
    odd_path.addPoint({0.0, 0.0, 0.0});
    AppendXLine(&odd_path, 0.0, 1.03, 0.0);
    odd_path.finalize();
    const iLQRReference odd_reference = builder.build(odd_path);
    ASSERT_EQ(odd_reference.poses.size(), 22);
    EXPECT_NEAR(odd_reference.ds, 1.03 / 21.0, 1e-12);
    EXPECT_NEAR(odd_reference.poses.back().x, 1.03, 1e-9);
}

// 测试含两次换挡路径的 cusp 检测与 maneuver 元数据。
// 因为换挡点即 Path 的 Maneuver 交界，所以 cusp 索引必须落在两段交界处对应的
// 网格点上，maneuver 的 (s_m, Δs_m, Δθ_m) 与网格起止索引必须与手工对拍一致；
// 同时 cusp 不产生任何 v=0 语义，初值速度在 cusp 两侧只是变号而非清零。
TEST(iLQRReferenceBuilderTest, ShiftPathProducesCuspsAndManeuverMetadata) {
    const iLQRReference reference =
        iLQRReferenceBuilder(iLQRConfig{}, MakeVehicleParams())
            .build(BuildTwoShiftPath());
    // 总长 2.2 m → N = 44 步、45 个位姿
    ASSERT_EQ(reference.poses.size(), 45);
    ASSERT_EQ(reference.maneuvers.size(), 3);
    EXPECT_EQ(reference.maneuvers[0].sign, 1);
    EXPECT_EQ(reference.maneuvers[1].sign, -1);
    EXPECT_EQ(reference.maneuvers[2].sign, 1);
    EXPECT_NEAR(reference.maneuvers[0].delta_s, 1.0, 1e-9);
    EXPECT_NEAR(reference.maneuvers[1].delta_s, 0.7, 1e-9);
    EXPECT_NEAR(reference.maneuvers[2].delta_s, 0.5, 1e-9);
    for (const auto& maneuver : reference.maneuvers) {
        EXPECT_NEAR(maneuver.delta_theta, 0.0, 1e-12);
    }
    EXPECT_EQ(reference.maneuvers[0].begin_index, 0);
    EXPECT_EQ(reference.maneuvers[0].end_index, 20);
    EXPECT_EQ(reference.maneuvers[1].begin_index, 20);
    EXPECT_EQ(reference.maneuvers[1].end_index, 34);
    EXPECT_EQ(reference.maneuvers[2].begin_index, 34);
    EXPECT_EQ(reference.maneuvers[2].end_index, 44);
    // cusp 集 = 两个方向反号边界对应的网格索引
    const std::vector<std::size_t> expected_cusps = {20, 34};
    EXPECT_EQ(reference.cusp_indices, expected_cusps);
    // 初值速度在 cusp 处变号但不为零：cusp 索引归属后一段 maneuver
    EXPECT_NEAR(reference.initial_states[19](ILQR_IDX_V), 0.5, 1e-9);
    EXPECT_NEAR(reference.initial_states[20](ILQR_IDX_V), -0.5, 1e-9);
    EXPECT_NEAR(reference.initial_states[33](ILQR_IDX_V), -0.5, 1e-9);
    EXPECT_NEAR(reference.initial_states[34](ILQR_IDX_V), 0.5, 1e-9);
    EXPECT_NEAR(reference.initial_states[44](ILQR_IDX_V), 0.5, 1e-9);
    for (const auto index : reference.cusp_indices) {
        EXPECT_DOUBLE_EQ(reference.initial_states[index](ILQR_IDX_A), 0.0);
        EXPECT_DOUBLE_EQ(reference.initial_states[index](ILQR_IDX_OMEGA), 0.0);
    }
}

// 直线换倒挡圆弧时，换挡前后的转角差不应外推到整个倒车段。
TEST(iLQRReferenceBuilderTest, CuspDoesNotExtrapolateSteeringJump) {
    Path path;
    path.addPoint({0, 0, 0});
    AppendXLine(&path, 0, 1, 0);
    // 点距大于方向识别所需的0.01米纵向投影。
    for (int i = 1; i <= 40; ++i) {
        const double theta = -i * 0.0025;
        path.addPoint({1.0 + 10.0 * std::sin(theta),
                       10.0 * (1.0 - std::cos(theta)), theta});
    }
    path.finalize();
    const auto reference =
        iLQRReferenceBuilder(iLQRConfig{}, MakeVehicleParams()).build(path);
    ASSERT_EQ(reference.cusp_indices.size(), 1U);
    const auto& cusp = reference.initial_states[reference.cusp_indices[0]];
    EXPECT_LT(cusp(ILQR_IDX_V), 0.0);
    EXPECT_NEAR(cusp(ILQR_IDX_DELTA), std::atan(0.3), 1e-6);
    EXPECT_DOUBLE_EQ(cusp(ILQR_IDX_A), 0.0);
    EXPECT_DOUBLE_EQ(cusp(ILQR_IDX_OMEGA), 0.0);
}

// 测试匀速直线路径的差分初值与解析值一致。
// 因为等弧长 0.05 m + 固定 dt=0.1 s 意味着名义速度恒为 ±0.5 m/s，
// 直线上 κ=0，所以 v/δ/a/ω 初值必须处处为解析值，控制初值恒为零向量，
// 且状态/控制序列长度必须分别为 N+1 与 N。
TEST(iLQRReferenceBuilderTest, StraightLineInitialGuessMatchesAnalyticValues) {
    Path path;
    path.addPoint({0.0, 0.0, 0.0});
    AppendXLine(&path, 0.0, 2.0, 0.0);
    path.finalize();
    const iLQRReference reference =
        iLQRReferenceBuilder(iLQRConfig{}, MakeVehicleParams())
            .build(path);
    ASSERT_EQ(reference.initial_states.size(), 41);
    ASSERT_EQ(reference.initial_controls.size(), 40);
    for (const auto& state : reference.initial_states) {
        EXPECT_NEAR(state(ILQR_IDX_V), 0.5, 1e-12);
        EXPECT_NEAR(state(ILQR_IDX_A), 0.0, 1e-12);
        EXPECT_NEAR(state(ILQR_IDX_DELTA), 0.0, 1e-12);
        EXPECT_NEAR(state(ILQR_IDX_OMEGA), 0.0, 1e-12);
    }
    for (const auto& control : reference.initial_controls) {
        EXPECT_DOUBLE_EQ(control(0), 0.0);
        EXPECT_DOUBLE_EQ(control(1), 0.0);
    }
}

// 测试定曲率圆弧上的差分初值与解析值一致。
// 圆弧上 θ 随弧长严格线性变化（κ = 1/R = 0.15，取低于车辆物理上限
// 0.1724 /m 的安全工作点——超过上限的参考初值会被 δ_max 裁剪，不属于
// 本用例的验证范围），所以重采样后的差分曲率必须复现解析值：
// δ = atan(L_base · κ) = atan(0.45)，v 恒为名义值，
// 中心差分得到的 a/ω 在定常 v/δ 下必须为零。
TEST(iLQRReferenceBuilderTest, CircularArcInitialGuessMatchesAnalyticCurvature) {
    Path path;
    path.addPoint({0.0, 0.0, 0.0});
    AppendArc(&path, 1.0 / 0.15, 0.375);
    path.finalize();
    const iLQRReference reference =
        iLQRReferenceBuilder(iLQRConfig{}, MakeVehicleParams())
            .build(path);
    // 弧长 2.5 m → N = 50 步
    ASSERT_EQ(reference.initial_states.size(), 51);
    // κ=0.15（低于车辆物理上限 0.1724 的安全工作点），δ 反解不被裁剪
    const double expected_delta = std::atan(3.0 * 0.15);
    for (const auto& state : reference.initial_states) {
        // 密集弦采样使总长相对理想圆弧短约 4e-8（相对量），容差随之标定
        EXPECT_NEAR(state(ILQR_IDX_V), 0.5, 1e-6);
        EXPECT_NEAR(state(ILQR_IDX_A), 0.0, 1e-6);
        EXPECT_NEAR(state(ILQR_IDX_OMEGA), 0.0, 1e-6);
    }
    // 内部 knot 的 δ 与解析值一致（端点由单侧/拷贝差分得到，同样应一致）
    for (std::size_t k = 0; k < reference.initial_states.size(); ++k) {
        EXPECT_NEAR(reference.initial_states[k](ILQR_IDX_DELTA), expected_delta,
                    1e-6)
            << "k = " << k;
    }
}

// 测试越界初值被裁剪进盒约束。
// 因为 cusp 处 v 变号使中心差分产生 |a| = Δv/(2·dt) = 3.0 m/s² 的尖峰，
// 超出 a_max=1.0，所以裁剪后必须钉在边界上；v_max=0.3 小于名义速度 0.5，
// 所以速度初值必须整体压到 ±0.3；曲率 κ=1.0 的圆弧给出 δ=atan(3.0)>δ_max，
// 转角初值必须裁到 δ_max。
TEST(iLQRReferenceBuilderTest, InitialGuessIsClippedIntoBox) {
    iLQRConfig config;
    config.reference_v_max = 0.3;
    const iLQRReference reference =
        iLQRReferenceBuilder(config, MakeVehicleParams())
            .build(BuildTwoShiftPath());
    for (const auto& state : reference.initial_states) {
        EXPECT_LE(std::abs(state(ILQR_IDX_V)), config.reference_v_max + 1e-12);
        EXPECT_LE(std::abs(state(ILQR_IDX_A)), config.reference_a_max + 1e-12);
        EXPECT_LE(std::abs(state(ILQR_IDX_DELTA)), config.reference_delta_max + 1e-12);
        EXPECT_LE(std::abs(state(ILQR_IDX_OMEGA)), config.reference_omega_max + 1e-12);
    }
    EXPECT_NEAR(reference.initial_states[0](ILQR_IDX_V), 0.3, 1e-12);
    EXPECT_NEAR(reference.initial_states[20](ILQR_IDX_V), -0.3, 1e-12);
    // 第一个 cusp 附近 a 尖峰被裁到 -a_max，第二个 cusp 附近为 +a_max
    EXPECT_NEAR(reference.initial_states[19](ILQR_IDX_A), -config.reference_a_max, 1e-12);
    EXPECT_NEAR(reference.initial_states[33](ILQR_IDX_A), config.reference_a_max, 1e-12);

    Path sharp_arc;
    sharp_arc.addPoint({0.0, 0.0, 0.0});
    AppendArc(&sharp_arc, 1.0, 0.3);
    sharp_arc.finalize();
    const iLQRReference arc_reference =
        iLQRReferenceBuilder(iLQRConfig{}, MakeVehicleParams())
            .build(sharp_arc);
    for (const auto& state : arc_reference.initial_states) {
        EXPECT_LE(std::abs(state(ILQR_IDX_DELTA)),
                  iLQRConfig{}.reference_delta_max + 1e-12);
    }
    EXPECT_NEAR(arc_reference.initial_states[3](ILQR_IDX_DELTA),
                iLQRConfig{}.reference_delta_max, 1e-12);
}

// 测试打靶节点布设：{每 n_s 步} ∪ {全部 cusp} ∪ {末点 N}。
// 因为规则网格与 cusp/末点取并集，所以结果必须升序无重复、包含全部 cusp 与
// 0/N 端点、相邻间隔不超过 n_s；n_s 超过 N 时只剩 {0, cusp…, N}。
TEST(iLQRReferenceBuilderTest, ShootingNodesCoverCuspsEndAndIntervalBound) {
    const Path path = BuildTwoShiftPath();
    const iLQRReference reference =
        iLQRReferenceBuilder(iLQRConfig{}, MakeVehicleParams())
            .build(path);
    const std::vector<std::size_t> expected_nodes = {0, 20, 25, 34, 44};
    EXPECT_EQ(reference.shooting_nodes, expected_nodes);

    iLQRConfig wide_config;
    wide_config.reference_shooting_interval = 100;
    const iLQRReference wide_reference =
        iLQRReferenceBuilder(wide_config, MakeVehicleParams()).build(path);
    const std::vector<std::size_t> expected_wide = {0, 20, 34, 44};
    EXPECT_EQ(wide_reference.shooting_nodes, expected_wide);

    iLQRConfig dense_config;
    dense_config.reference_shooting_interval = 10;
    const iLQRReference dense_reference =
        iLQRReferenceBuilder(dense_config, MakeVehicleParams()).build(path);
    const std::vector<std::size_t> expected_dense = {0, 10, 20, 30, 34, 40, 44};
    EXPECT_EQ(dense_reference.shooting_nodes, expected_dense);

    // 通用不变量：升序无重复、含 0 与 N、含全部 cusp、间隔不超 n_s
    const auto& nodes = dense_reference.shooting_nodes;
    EXPECT_TRUE(std::is_sorted(nodes.begin(), nodes.end()));
    EXPECT_EQ(std::adjacent_find(nodes.begin(), nodes.end()), nodes.end());
    EXPECT_EQ(nodes.front(), 0);
    EXPECT_EQ(nodes.back(), 44);
    for (const std::size_t cusp : dense_reference.cusp_indices) {
        EXPECT_NE(std::find(nodes.begin(), nodes.end(), cusp), nodes.end());
    }
    for (std::size_t i = 1; i < nodes.size(); ++i) {
        EXPECT_LE(nodes[i] - nodes[i - 1], dense_config.reference_shooting_interval);
    }
}

// 测试退化输入的失败语义：空路径、单点路径、总长不足一个采样间距、
// 纯原地旋转（零位移）路径都必须抛出 std::invalid_argument 而非崩溃或
// 静默产出无意义结果。
TEST(iLQRReferenceBuilderTest, DegeneratePathsThrowInvalidArgument) {
    const iLQRReferenceBuilder builder(iLQRConfig{},
                                      MakeVehicleParams());
    Path empty_path;
    EXPECT_THROW(builder.build(empty_path), std::invalid_argument);

    Path single_point_path;
    single_point_path.addPoint({0.0, 0.0, 0.0});
    single_point_path.finalize();
    EXPECT_THROW(builder.build(single_point_path), std::invalid_argument);

    Path short_path;
    short_path.addPoint({0.0, 0.0, 0.0});
    short_path.addPoint({0.03, 0.0, 0.0});
    short_path.finalize();
    EXPECT_THROW(builder.build(short_path), std::invalid_argument);

    Path pivot_path;
    pivot_path.addPoint({0.0, 0.0, 0.0});
    pivot_path.addPoint({0.0, 0.0, 0.5});
    pivot_path.finalize();
    EXPECT_THROW(builder.build(pivot_path), std::invalid_argument);
}

// 测试跨 ±π 路径的角度处理：θ 差分必须经统一 wrap()，不产生 2π 跳变伪影。
// 因为朝向从 π-0.1 连续增大并跨过 ±π 分界线（每步 +0.005 rad），所以
// 重采样位姿的相邻 wrap 差分必须恒为 +0.005，差分曲率 κ=0.1、
// δ=atan(0.3) 必须处处一致，任何未 wrap 的实现都会在跨界处产生巨幅尖峰。
TEST(iLQRReferenceBuilderTest, HeadingWrapAcrossPiHasNoSpuriousArtifacts) {
    Path path;
    for (int k = 0; k <= 40; ++k) {
        const double theta = std::remainder(PI - 0.1 + k * 0.005, 2.0 * PI);
        path.addPoint({-k * 0.05, 0.0, theta});
    }
    path.finalize();
    const iLQRReference reference =
        iLQRReferenceBuilder(iLQRConfig{}, MakeVehicleParams())
            .build(path);
    ASSERT_EQ(reference.poses.size(), 41);
    for (std::size_t k = 1; k < reference.poses.size(); ++k) {
        const double dtheta = std::remainder(
            reference.poses[k].theta - reference.poses[k - 1].theta, 2.0 * PI);
        EXPECT_NEAR(dtheta, 0.005, 1e-12) << "k = " << k;
    }
    const double expected_delta = std::atan(3.0 * 0.1);
    for (const auto& state : reference.initial_states) {
        EXPECT_NEAR(state(ILQR_IDX_DELTA), expected_delta, 1e-9);
        EXPECT_NEAR(state(ILQR_IDX_V), 0.5, 1e-9);
    }
}

// 四份真实数据集的验收测试：Path 均可成功预处理，输出规模与
// iLQR.md 2.1 节量级一致（N = round(L/0.05)、打靶节点约 N/n_s+|C|+1 个），
// cusp 数量与 Path 的方向反号边界一一对应，初值全部有限且在盒内。
class iLQRReferenceDatasetTest
    : public ::testing::TestWithParam<std::pair<std::string, std::string>> {};

TEST_P(iLQRReferenceDatasetTest, RealDatasetPreprocessesToExpectedScale) {
    const auto& [name, file] = GetParam();
    ::apa::post_processor::OptimizeRequest request;
    ASSERT_EQ(DataLoader::LoadProtoFromJsonFile(file, request),
              LoadResult::SUCCESS);
    const auto vehicle_params = VehicleParams::FromProto(request.vehicle());
    const auto init_path = Path::FromProto(request.initial_path());
    ASSERT_FALSE(init_path.empty());
    const iLQRConfig config;
    const iLQRReference reference =
        iLQRReferenceBuilder(config, vehicle_params).build(init_path);

    // 规模量级：N = round(L / 0.05)，状态/控制序列长度为 N+1 与 N
    const double total_length = init_path.length();
    const std::size_t expected_n = std::max<std::size_t>(
        1, static_cast<std::size_t>(std::lround(total_length / 0.05)));
    ASSERT_EQ(reference.poses.size(), expected_n + 1);
    ASSERT_EQ(reference.initial_states.size(), expected_n + 1);
    ASSERT_EQ(reference.initial_controls.size(), expected_n);

    // cusp 数量与 Path 的方向反号边界一一对应
    const auto& maneuvers = init_path.getManeuvers();
    auto direction_sign = [](Direction direction) {
        if (direction == Direction::FORWARD) {
            return 1;
        }
        if (direction == Direction::BACKWARD) {
            return -1;
        }
        return 0;
    };
    std::size_t expected_cusps = 0;
    for (std::size_t m = 1; m < maneuvers.size(); ++m) {
        if (direction_sign(maneuvers[m - 1].direction) *
                direction_sign(maneuvers[m].direction) ==
            -1) {
            ++expected_cusps;
        }
    }
    EXPECT_EQ(reference.cusp_indices.size(), expected_cusps);
    EXPECT_GT(reference.cusp_indices.size(), 0);

    // 打靶节点：含 0 与 N、含全部 cusp、间隔不超 n_s、规模约 N/n_s+|C|+1
    const auto& nodes = reference.shooting_nodes;
    ASSERT_FALSE(nodes.empty());
    EXPECT_EQ(nodes.front(), 0);
    EXPECT_EQ(nodes.back(), expected_n);
    EXPECT_TRUE(std::is_sorted(nodes.begin(), nodes.end()));
    EXPECT_EQ(std::adjacent_find(nodes.begin(), nodes.end()), nodes.end());
    for (const std::size_t cusp : reference.cusp_indices) {
        EXPECT_NE(std::find(nodes.begin(), nodes.end(), cusp), nodes.end());
        EXPECT_LT(cusp, expected_n + 1);
    }
    for (std::size_t i = 1; i < nodes.size(); ++i) {
        EXPECT_LE(nodes[i] - nodes[i - 1], config.reference_shooting_interval);
    }
    EXPECT_LE(nodes.size(), expected_n / config.reference_shooting_interval +
                                reference.cusp_indices.size() + 2);

    // 端点保持：首末参考位姿与原始路径一致
    EXPECT_NEAR(reference.poses.front().x, init_path.front().x, 1e-9);
    EXPECT_NEAR(reference.poses.front().y, init_path.front().y, 1e-9);
    EXPECT_NEAR(reference.poses.back().x, init_path.back().x, 1e-9);
    EXPECT_NEAR(reference.poses.back().y, init_path.back().y, 1e-9);
    EXPECT_NEAR(
        std::remainder(reference.poses.back().theta - init_path.back().theta,
                       2.0 * PI),
        0.0, 1e-9);

    // 初值全部有限且裁剪在盒内，控制初值恒为零
    for (const auto& state : reference.initial_states) {
        for (int i = 0; i < ILQR_STATE_DIM; ++i) {
            EXPECT_TRUE(std::isfinite(state(i)));
        }
        EXPECT_LE(std::abs(state(ILQR_IDX_V)), config.reference_v_max + 1e-12);
        EXPECT_LE(std::abs(state(ILQR_IDX_A)), config.reference_a_max + 1e-12);
        EXPECT_LE(std::abs(state(ILQR_IDX_DELTA)), config.reference_delta_max + 1e-12);
        EXPECT_LE(std::abs(state(ILQR_IDX_OMEGA)), config.reference_omega_max + 1e-12);
    }
    for (const auto& control : reference.initial_controls) {
        EXPECT_DOUBLE_EQ(control(0), 0.0);
        EXPECT_DOUBLE_EQ(control(1), 0.0);
    }
    std::cout << "[iLQR-REF] dataset=" << name << " N=" << expected_n
              << " cusps=" << reference.cusp_indices.size()
              << " shooting_nodes=" << nodes.size()
              << " length=" << total_length << std::endl;
}

INSTANTIATE_TEST_SUITE_P(
    FourDatasets, iLQRReferenceDatasetTest,
    ::testing::Values(std::make_pair(std::string("data3_mid_park"),
                                     std::string("data/mid_park/data3.json")),
                      std::make_pair(std::string("data1_rub_park"),
                                     std::string("data/rub_park/data1.json")),
                      std::make_pair(std::string("data7_rub_park"),
                                     std::string("data/rub_park/data7.json")),
                      std::make_pair(std::string("data6_long_park"),
                                     std::string("data/long_park/data6.json"))),
    [](const ::testing::TestParamInfo<std::pair<std::string, std::string>>&
           info) { return info.param.first; });

}  // namespace
}  // namespace apa_post_processor
