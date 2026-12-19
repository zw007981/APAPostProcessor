#include <gtest/gtest.h>

#include <Eigen/Core>
#include <cmath>
#include <stdexcept>
#include <vector>

#include "core/MINCO_XY/minco_xy_maneuver_segmenter.h"

namespace apa_post_processor {
namespace {

// 测试用蠕行速度 (m/s)
constexpr double kCreepSpeed = 0.05;

// 按直线段生成等间距路径点（航向固定）；signed_length 为负时生成
// "沿航向反方向前进"的倒车段（路径推断出的方向为 BACKWARD）
std::vector<Pose> MakeStraightPoses(double start_x, double start_y,
                                    double heading, double signed_length,
                                    double step) {
    std::vector<Pose> poses;
    const double length = std::abs(signed_length);
    const double sign = (signed_length >= 0.0) ? 1.0 : -1.0;
    const int num_steps = static_cast<int>(std::ceil(length / step));
    poses.reserve(static_cast<std::size_t>(num_steps) + 1);
    for (int i = 0; i <= num_steps; ++i) {
        const double s = std::min(static_cast<double>(i) * step, length);
        poses.push_back(Pose{start_x + sign * s * std::cos(heading),
                             start_y + sign * s * std::sin(heading), heading});
    }
    return poses;
}

// 构造前进 2 m → 换挡 → 倒车 1.5 m 的两段路径：换挡点为共享点，
// 倒车段航向保持与前进段一致（车辆倒车时车头朝向不变）
Path MakeTwoManeuverPath() {
    std::vector<Pose> poses = MakeStraightPoses(0.0, 0.0, 0.2, 2.0, 0.05);
    const Pose cusp = poses.back();
    const double backward_heading = 0.2;
    poses.reserve(poses.size() + 30);
    for (int i = 1; i <= 30; ++i) {
        const double s = 0.05 * i;
        poses.push_back(Pose{cusp.x - s * std::cos(backward_heading),
                             cusp.y - s * std::sin(backward_heading),
                             backward_heading});
    }
    Path path(poses);
    path.finalize();
    return path;
}

// 构造倒车 2 m → 换挡 → 前进 1.5 m 的两段路径（换挡前侧为倒车）：
// 供 θ^g 与首末蠕行方向的反向覆盖使用
Path MakeBackwardThenForwardPath() {
    std::vector<Pose> poses = MakeStraightPoses(0.0, 0.0, -0.3, -2.0, 0.05);
    const Pose cusp = poses.back();
    poses.reserve(poses.size() + 30);
    for (int i = 1; i <= 30; ++i) {
        const double s = 0.05 * i;
        poses.push_back(Pose{cusp.x + s * std::cos(-0.3),
                             cusp.y + s * std::sin(-0.3), -0.3});
    }
    Path path(poses);
    path.finalize();
    return path;
}

// 逐点校验方向标签（Path 的方向推断在长段上稳定，这里直接断言
// 切分如预期）
void ExpectManeuverDirections(const Path& path,
                              const std::vector<Direction>& expected) {
    const auto& maneuvers = path.getManeuvers();
    ASSERT_EQ(maneuvers.size(), expected.size());
    for (std::size_t i = 0; i < expected.size(); ++i) {
        EXPECT_EQ(maneuvers[i].direction, expected[i]);
    }
}

// 测试分段器逐 maneuver 解析结果与 Path 的方向切分一致，且初值按梯形
// 速度剖面构造：两端蠕行、巡航取限速、加减速取统一幅值上限，片数按
// 时长划分（时间均匀分片 ⇒ 低速换挡邻域自动加密）。因为换挡打断必须完全
// 消费前端已有的方向切分（本路径不重新推断方向），片数与路径点位置又是
// 后续求解的全部结构初值——初值与蠕行边界自洽与否直接决定求解盆地。
TEST(MincoXyManeuverSegmenterTest, MatchesPathSplitAndSpacesWaypoints) {
    MincoXyConfig config;
    config.nominal_piece_duration = 0.2;
    config.min_piece_duration = 0.05;
    const MincoXyManeuverSegmenter segmenter(config);
    const Path path = MakeTwoManeuverPath();
    ExpectManeuverDirections(path,
                             {Direction::FORWARD, Direction::BACKWARD});
    const MincoXySegmentResult result = segmenter.segment(path);

    ASSERT_EQ(result.maneuvers.size(), path.numManeuvers());
    EXPECT_DOUBLE_EQ(result.maneuvers[0].direction_sign, 1.0);
    EXPECT_DOUBLE_EQ(result.maneuvers[1].direction_sign, -1.0);
    // 片数 M=max(1, round(T/δT_nom))、内部路径点数 M-1、路径点全部落在
    // 段折线上且沿行驶方向单调推进
    for (std::size_t i = 0; i < result.maneuvers.size(); ++i) {
        const Maneuver& maneuver = path.getManeuvers()[i];
        const auto& waypoints = result.maneuvers[i].waypoints;
        EXPECT_GT(waypoints.size(), 0u);
        // 测试路径为直线段：路径点在段起终点连线上且投影单调
        const Eigen::Vector2d segment_start(maneuver.points.front().x,
                                            maneuver.points.front().y);
        const Eigen::Vector2d segment_end(maneuver.points.back().x,
                                          maneuver.points.back().y);
        const Eigen::Vector2d axis = segment_end - segment_start;
        const double length = axis.norm();
        double prev_projection = 0.0;
        for (const Eigen::Vector2d& waypoint : waypoints) {
            const double projection =
                (waypoint - segment_start).dot(axis) / length;
            EXPECT_GT(projection, prev_projection);
            EXPECT_LT(projection, length);
            prev_projection = projection;
        }
        // 时间均匀分片 + 梯形剖面 ⇒ 换挡端（低速区）路径点比巡航段更密：
        // 首个相邻点间距小于中段间距
        if (waypoints.size() >= 3) {
            const double first_gap =
                (waypoints[1] - waypoints[0]).norm();
            const std::size_t mid = waypoints.size() / 2;
            const double mid_gap =
                (waypoints[mid] - waypoints[mid - 1]).norm();
            EXPECT_LT(first_gap, mid_gap);
        }
    }
    // 换挡点位置 = 换挡处共享点，且与两侧 maneuver 的端点一致
    ASSERT_EQ(result.gear_points.size(), 1u);
    const TrajectoryPoint& cusp = path.getManeuvers()[0].points.back();
    EXPECT_LT((result.gear_points[0].position - Eigen::Vector2d(cusp.x, cusp.y))
                  .norm(),
              1e-12);
    EXPECT_EQ(path.getManeuvers()[1].points.front().x, cusp.x);
}

// 测试换挡方向角 θ^g 按"换挡前速度方向角"约定合成：η_A=+1 时等于换挡处
// 航向，η_A=-1（倒车收尾后换前进）时等于航向加 π。
// 因为 θ^g 的极坐标参数化直接决定 v^g 的方向，符号约定错会让整条轨迹的
// 换挡速度反向。
TEST(MincoXyManeuverSegmenterTest, GearHeadingFollowsPreShiftVelocity) {
    const MincoXyConfig config;
    const MincoXyManeuverSegmenter segmenter(config);
    const Path forward_then_backward = MakeTwoManeuverPath();
    const MincoXySegmentResult first = segmenter.segment(forward_then_backward);
    const double cusp_heading = forward_then_backward.getManeuvers()[0]
                                    .points.back()
                                    .theta;
    EXPECT_NEAR(std::remainder(first.gear_points[0].heading - cusp_heading,
                               2.0 * M_PI),
                0.0, 1e-12);

    // 反向构造：倒车 2 m → 换挡 → 前进 1.5 m（换挡前侧为倒车）
    const Path backward_then_forward = MakeBackwardThenForwardPath();
    ExpectManeuverDirections(backward_then_forward,
                             {Direction::BACKWARD, Direction::FORWARD});
    const MincoXySegmentResult second =
        segmenter.segment(backward_then_forward);
    const double cusp_heading_back =
        backward_then_forward.getManeuvers()[0].points.back().theta;
    EXPECT_NEAR(std::remainder(second.gear_points[0].heading -
                                   (cusp_heading_back + M_PI),
                               2.0 * M_PI),
                0.0, 1e-12);
}

// 测试倒车首 + 前进末的首末蠕行方向合成（G3 要求前进/倒车两向各覆盖
// 一次）：边界位置/航向取 Path 首末点、方向签名取首末 maneuver，且
// 轨迹首末速度分别为 -v̄·u(θ_start) 与 +v̄·u(θ_end)。因为只覆盖
// "前进首 + 倒车末"一档时，首末两端的 η 取法错误不会被任何断言发现。
TEST(MincoXyManeuverSegmenterTest, BoundaryCreepCoversBackwardFirst) {
    MincoXyConfig config;
    config.creep_speed = kCreepSpeed;
    const MincoXyManeuverSegmenter segmenter(config);
    const Path path = MakeBackwardThenForwardPath();
    ExpectManeuverDirections(path, {Direction::BACKWARD, Direction::FORWARD});
    const MincoXySegmentResult result = segmenter.segment(path);
    const auto& maneuvers = path.getManeuvers();
    const TrajectoryPoint& first_point = maneuvers.front().points.front();
    const TrajectoryPoint& last_point = maneuvers.back().points.back();
    EXPECT_DOUBLE_EQ(result.start.direction_sign, -1.0);
    EXPECT_DOUBLE_EQ(result.end.direction_sign, 1.0);
    EXPECT_LT((result.start.position -
               Eigen::Vector2d(first_point.x, first_point.y))
                  .norm(),
              1e-12);
    EXPECT_NEAR(std::remainder(result.start.heading - first_point.theta,
                               2.0 * M_PI),
                0.0, 1e-12);
    EXPECT_NEAR(std::remainder(result.end.heading - last_point.theta,
                               2.0 * M_PI),
                0.0, 1e-12);
    // 端到端：首末速度按 η·v̄·u(θ) 合成，倒车首端速度与航向反向
    std::vector<MincoXyManeuverInput> inputs;
    inputs.reserve(result.maneuvers.size());
    for (const auto& estimate : result.maneuvers) {
        MincoXyManeuverInput input;
        input.num_pieces = static_cast<int>(estimate.waypoints.size()) + 1;
        input.duration = estimate.duration;
        input.waypoints = estimate.waypoints;
        input.direction_sign = estimate.direction_sign;
        inputs.push_back(input);
    }
    MincoXyTrajectory trajectory(kCreepSpeed);
    trajectory.setTrajectory(result.start, result.end, result.gear_points,
                             inputs);
    const Eigen::Vector2d start_velocity = trajectory.evaluate(0.0, 1);
    const Eigen::Vector2d end_velocity =
        trajectory.evaluate(trajectory.totalDuration(), 1);
    const Eigen::Vector2d start_heading_vector(
        std::cos(first_point.theta), std::sin(first_point.theta));
    const Eigen::Vector2d end_heading_vector(std::cos(last_point.theta),
                                             std::sin(last_point.theta));
    EXPECT_LT((start_velocity + kCreepSpeed * start_heading_vector).norm(),
              1e-12);
    EXPECT_LT((end_velocity - kCreepSpeed * end_heading_vector).norm(), 1e-12);
}

// 测试首末蠕行边界合成：位置/航向取 Path 首末点、方向签名取首末
// maneuver，且不读取 Path 点的速度字段。因为首末停车态一律按蠕行机制
// 表达（2.4 节），上游几何路径的时间标注不可信，读取它会引入静默的
// 方向错误。
TEST(MincoXyManeuverSegmenterTest, BoundaryCreepDirectionsIgnorePathVelocity) {
    MincoXyConfig config;
    config.creep_speed = kCreepSpeed;
    const MincoXyManeuverSegmenter segmenter(config);
    Path path = MakeTwoManeuverPath();
    // 给全部路径点写入不可信的速度/时间标注，分段结果必须不受影响
    for (auto& maneuver : path.getManeuvers()) {
        for (auto& point : maneuver.points) {
            point.setV(5.0);
            point.setA(-3.0);
        }
    }
    const MincoXySegmentResult result = segmenter.segment(path);
    const auto& maneuvers = path.getManeuvers();
    const TrajectoryPoint& first_point = maneuvers.front().points.front();
    const TrajectoryPoint& last_point = maneuvers.back().points.back();
    EXPECT_LT((result.start.position -
               Eigen::Vector2d(first_point.x, first_point.y))
                  .norm(),
              1e-12);
    EXPECT_NEAR(std::remainder(result.start.heading - first_point.theta,
                               2.0 * M_PI),
                0.0, 1e-12);
    EXPECT_DOUBLE_EQ(result.start.direction_sign, 1.0);
    EXPECT_LT((result.end.position - Eigen::Vector2d(last_point.x, last_point.y))
                  .norm(),
              1e-12);
    EXPECT_NEAR(std::remainder(result.end.heading - last_point.theta, 2.0 * M_PI),
                0.0, 1e-12);
    EXPECT_DOUBLE_EQ(result.end.direction_sign, -1.0);
    // 端到端：把分段结果直接喂给轨迹层，首末速度幅值必须恰为蠕行速度
    MincoXyTrajectory trajectory(kCreepSpeed);
    std::vector<MincoXyManeuverInput> inputs;
    inputs.reserve(result.maneuvers.size());
    for (const auto& estimate : result.maneuvers) {
        MincoXyManeuverInput input;
        input.num_pieces = static_cast<int>(estimate.waypoints.size()) + 1;
        input.duration = estimate.duration;
        input.waypoints = estimate.waypoints;
        input.direction_sign = estimate.direction_sign;
        inputs.push_back(input);
    }
    trajectory.setTrajectory(result.start, result.end, result.gear_points,
                             inputs);
    EXPECT_NEAR(trajectory.evaluate(0.0, 1).norm(), kCreepSpeed, 1e-12);
    EXPECT_NEAR(trajectory.evaluate(trajectory.totalDuration(), 1).norm(),
                kCreepSpeed, 1e-12);
    for (std::size_t gear = 0; gear + 1 < inputs.size(); ++gear) {
        const Eigen::Vector2d pre_shift = trajectory.evaluatePiece(
            static_cast<int>(gear), trajectory.numPieces(static_cast<int>(gear)) - 1,
            trajectory.pieceDuration(static_cast<int>(gear)), 1);
        EXPECT_NEAR(pre_shift.norm(), kCreepSpeed, 1e-12);
    }
}

// 测试段时长初值：按梯形速度剖面赋时（两端蠕行 v̄、巡航限速 v_m、加减速
// 统一幅值 a），片数按标称片时长划分，且恒为正、片时长不低于下限。
// 直线段的剖面时长有闭式：距离不足以达限速时退化为三角剖面。
// 因为初值过小会让 K(T) 病态、过大则拖慢收敛，与蠕行边界不自洽的初值
// 会在换挡邻域注入巨大罚梯度。
TEST(MincoXyManeuverSegmenterTest, DurationInitialGuessIsSafe) {
    const MincoXyConfig config;
    const MincoXyManeuverSegmenter segmenter(config);
    const Path path = MakeTwoManeuverPath();
    const MincoXySegmentResult result = segmenter.segment(path);
    for (std::size_t i = 0; i < result.maneuvers.size(); ++i) {
        const double length = path.getManeuvers()[i].length();
        const int pieces =
            static_cast<int>(result.maneuvers[i].waypoints.size()) + 1;
        // 三角剖面闭式（L=2.0/1.5 m 均不足以达到 v_m=2.0）：
        // v_peak=√(a·L+v̄²)，T=(v_peak−v̄)/a+(v_peak−v̄)/a
        const double v_peak = std::sqrt(config.max_acceleration * length +
                                        config.creep_speed * config.creep_speed);
        const double expected =
            2.0 * (v_peak - config.creep_speed) / config.max_acceleration;
        EXPECT_NEAR(result.maneuvers[i].duration, expected, 1e-9);
        EXPECT_GT(result.maneuvers[i].duration, 0.0);
        // 片时长不低于下限
        EXPECT_GE(result.maneuvers[i].duration / pieces,
                  config.min_piece_duration - 1e-12);
    }
}

// 测试 PIVOT/UNKNOWN 方向段被整体拒绝。因为本方法要求每段 η 预分配，
// 原地掉头/未知方向段不在建模范围内，静默接受会让蠕行边界无法定义。
TEST(MincoXyManeuverSegmenterTest, RejectsPivotAndUnknownDirections) {
    const MincoXyConfig config;
    const MincoXyManeuverSegmenter segmenter(config);
    // 单点路径的方向推断结果为 UNKNOWN
    const std::vector<Pose> single_pose{{0.0, 0.0, 0.0}};
    Path single_point(single_pose);
    single_point.finalize();
    ASSERT_EQ(single_point.getManeuvers()[0].direction, Direction::UNKNOWN);
    EXPECT_THROW(segmenter.segment(single_point), std::invalid_argument);
    // 原地转向段：位移不足但朝向变化超阈值 → PIVOT
    std::vector<Pose> pivot_poses;
    pivot_poses.reserve(41);
    for (int i = 0; i <= 40; ++i) {
        pivot_poses.push_back(Pose{0.0, 0.0, 0.05 * i});
    }
    Path pivot_path(pivot_poses);
    pivot_path.finalize();
    ASSERT_EQ(pivot_path.getManeuvers()[0].direction, Direction::PIVOT);
    EXPECT_THROW(segmenter.segment(pivot_path), std::invalid_argument);
    // 方向标签合法但航向为非有限值：入口的有限值校验必须拒绝
    Path non_finite = MakeTwoManeuverPath();
    non_finite.getManeuvers()[0].points[1].theta = std::nan("");
    EXPECT_THROW(segmenter.segment(non_finite), std::invalid_argument);
    // 空路径
    const Path empty_path;
    EXPECT_THROW(segmenter.segment(empty_path), std::invalid_argument);
}

// 测试非法配置在构造期被拒绝（标称片时长/片时长下限非正）。
// 因为静默接受会让 M 或时长初值退化为非正，错误在若干层之后才暴露。
TEST(MincoXyManeuverSegmenterTest, InvalidConfigsAreRejected) {
    const auto rejected_by_construction = [](const MincoXyConfig& config) {
        try {
            const MincoXyManeuverSegmenter segmenter(config);
            static_cast<void>(segmenter);
        } catch (const std::invalid_argument&) {
            return true;
        }
        return false;
    };
    MincoXyConfig config;
    config.nominal_piece_duration = 0.0;
    EXPECT_TRUE(rejected_by_construction(config));
    config = MincoXyConfig();
    config.min_piece_duration = 0.0;
    EXPECT_TRUE(rejected_by_construction(config));
    config = MincoXyConfig();
    config.nominal_piece_duration = std::nan("");
    EXPECT_TRUE(rejected_by_construction(config));
    EXPECT_FALSE(rejected_by_construction(MincoXyConfig()));
}

// 测试单段（无换挡）极短路径的解析结果：方向可判定的前提下（长度超过
// Path 的方向推断最小位移），时长按三角剖面取正值、片数由时长与标称
// 片时长确定，且仍可直接构建轨迹。
TEST(MincoXyManeuverSegmenterTest, SingleShortManeuverStaysWellDefined) {
    const MincoXyConfig config;
    const MincoXyManeuverSegmenter segmenter(config);
    std::vector<Pose> poses = MakeStraightPoses(0.0, 0.0, 0.0, 0.08, 0.04);
    Path path(poses);
    path.finalize();
    const MincoXySegmentResult result = segmenter.segment(path);
    ASSERT_EQ(result.maneuvers.size(), 1u);
    EXPECT_TRUE(result.gear_points.empty());
    // 0.08 m 段的三角剖面时长闭式：v_peak=√(a·L+v̄²)≈0.35，T≈0.4 s；
    // 片数取时间划分与弧长上限的较小者：⌈0.08/0.3⌉=1 → 单片、无内部路径点
    EXPECT_NEAR(result.maneuvers[0].duration, 0.4, 1e-9);
    EXPECT_TRUE(result.maneuvers[0].waypoints.empty());
    EXPECT_DOUBLE_EQ(MincoXyManeuverSegmenter::DirectionSign(Direction::FORWARD),
                     1.0);
    EXPECT_DOUBLE_EQ(
        MincoXyManeuverSegmenter::DirectionSign(Direction::BACKWARD), -1.0);
    // 单段路径同样可直接构建轨迹
    MincoXyManeuverInput input;
    input.num_pieces =
        static_cast<int>(result.maneuvers[0].waypoints.size()) + 1;
    input.duration = result.maneuvers[0].duration;
    input.waypoints = result.maneuvers[0].waypoints;
    input.direction_sign = result.maneuvers[0].direction_sign;
    MincoXyTrajectory trajectory(kCreepSpeed);
    trajectory.setTrajectory(result.start, result.end, {}, {input});
    EXPECT_EQ(trajectory.numManeuvers(), 1);
}

// 构造"圆弧进 cusp、另一圆弧倒车出"的换挡路径：两段同曲率半径的圆弧在
// cusp 相接（倒车段运动切向从 cusp 反向出发、同速率继续弯曲，车头航向
// 在 cusp 处连续），几何曲率全程恒为 1/radius——Reeds-Shepp 式 cusp 的
// 最小代表
Path MakeArcCuspPath(double radius) {
    std::vector<Pose> poses;
    constexpr double kPhiCusp = 0.6;
    // 前向圆弧（左转）：车头=运动切向
    for (double phi = 0.0; phi <= kPhiCusp + 1e-12; phi += 0.02 / radius) {
        poses.push_back(Pose{radius * std::sin(phi),
                             radius * (1.0 - std::cos(phi)), phi});
    }
    // 倒车圆弧：从 cusp 沿运动切向 φ_c+π 出发、同速率左转；车头 =
    // 运动切向 −π（在 cusp 处与前进段连续）
    double psi = kPhiCusp + M_PI;
    double x = poses.back().x;
    double y = poses.back().y;
    for (int i = 1; i <= 40; ++i) {
        constexpr double kDs = 0.05;
        x += kDs * std::cos(psi);
        y += kDs * std::sin(psi);
        psi += kDs / radius;
        poses.push_back(
            Pose{x, y, std::remainder(psi - M_PI, 2.0 * M_PI)});
    }
    Path path(poses);
    path.finalize();
    return path;
}

// 测试 cusp 目标曲率的实测与封顶：直行 cusp 实测为 0（机制自动退化为
// 钉零旧行为）；圆弧 cusp 实测 ≈1/R；超 κ_max（tan(δ_max)/L 派生口径）
// 时按上限封顶
TEST(MincoXyManeuverSegmenterTest, CuspCurvatureMeasuredAndCapped) {
    // 直行场景：κ* = 0
    {
        const MincoXyConfig config;
        const MincoXyManeuverSegmenter segmenter(config);
        const MincoXySegmentResult result =
            segmenter.segment(MakeTwoManeuverPath());
        ASSERT_EQ(result.gear_points.size(), 1u);
        EXPECT_NEAR(result.gear_points[0].cusp_curvature, 0.0, 1e-12);
    }
    // 圆弧 cusp：R=4 m（κ=0.25，默认配置 κ_max=tan(0.65)/2.8≈0.272 不封顶）
    {
        const MincoXyConfig config;
        const MincoXyManeuverSegmenter segmenter(config);
        const Path path = MakeArcCuspPath(4.0);
        ExpectManeuverDirections(path,
                                 {Direction::FORWARD, Direction::BACKWARD});
        const MincoXySegmentResult result = segmenter.segment(path);
        ASSERT_EQ(result.gear_points.size(), 1u);
        EXPECT_NEAR(result.gear_points[0].cusp_curvature, 0.25, 2e-2);
    }
    // 同一几何在更严的转角上限下封顶：δ_max=0.3、L=2.7 → κ_max≈0.1146
    {
        MincoXyConfig config;
        config.max_steer_angle = 0.3;
        config.wheelbase = 2.7;
        const MincoXyManeuverSegmenter segmenter(config);
        const MincoXySegmentResult result =
            segmenter.segment(MakeArcCuspPath(4.0));
        ASSERT_EQ(result.gear_points.size(), 1u);
        const double kappa_max =
            std::tan(config.max_steer_angle) / config.wheelbase;
        EXPECT_DOUBLE_EQ(result.gear_points[0].cusp_curvature, kappa_max);
    }
}
}  // namespace
}  // namespace apa_post_processor
