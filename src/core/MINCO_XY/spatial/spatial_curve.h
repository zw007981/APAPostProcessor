#pragma once
#include <Eigen/Geometry>
#include <limits>
#include <vector>

namespace apa_post_processor {
// 后轴几何边界，u按米计。
struct SpatialBoundary {
    // 后轴位置，m。
    Eigen::Vector2d position;
    // 车头朝向，rad。
    double heading = 0;
    // 运动学曲率，1/m。
    double curvature = 0;
    // 弧长对u的一阶导数。
    double h = 1;
    // h对u的一阶导数。
    double dh = 0;
};

struct SpatialPiece {
    // 参数跨度，m。
    double width;
    // 行对应局部z升幂，列对应x、y。
    Eigen::Matrix<double, 6, 2> coefficients;
    // 在闭区间[0,1]按u求0至4阶导，越界抛异常。
    Eigen::Vector2d derivative(double z, int order) const;
};

struct SpatialSample {
    // 后轴位置，m。
    Eigen::Vector2d position;
    // 以下三阶导均对u求取。
    Eigen::Vector2d first;
    // 二阶导，1/m。
    Eigen::Vector2d second;
    // 三阶导，1/m²。
    Eigen::Vector2d third;
    // 从段首累计的弧长，m。
    double length;
    // 参数伸缩率。
    double h;
    // atan2主值，范围[-π,π]，连续航向需按段展开。
    double heading;
    // 沿参数递增方向的曲率，1/m。
    double geometric_curvature;
    // 左打轮为正，1/m。
    double curvature;
    // 前轮角，rad。
    double steer;
    // 沿累计弧长的转角导数，rad/m。
    double steer_gradient;
};

// 闭区间几何判定，只有明确通过才允许使用。
enum class SpatialStatus {
    // 全段正则且满足转角限制。
    FEASIBLE,
    // 伸缩率触及或低于正则阈值。
    SINGULAR,
    // 存在超过物理转角限值的见证。
    EXCESS,
    // 预算内未能证明满足或违反限制。
    UNRESOLVED
};

struct SpatialCheck {
    // 仅整个闭区间通过才返回可行。
    SpatialStatus status = SpatialStatus::UNRESOLVED;
    // 最小伸缩率的见证值。
    double min_h = std::numeric_limits<double>::infinity();
    // 最小伸缩率所在片。
    size_t min_piece = 0;
    // 最小伸缩率局部参数。
    double min_z = 0;
    // 绝对曲率峰值见证，正则性未通过时无效。
    double peak_curvature = std::numeric_limits<double>::quiet_NaN();
    // 峰值所在片。
    size_t peak_piece = 0;
    // 峰值局部参数。
    double peak_z = 0;
    // 绝对转角峰值，rad。
    double peak_steer = std::numeric_limits<double>::quiet_NaN();
    // 超限量，rad。
    double excess = std::numeric_limits<double>::quiet_NaN();
    // 已判定时取见证片，未判定时取最坏上界片，可能跨片。
    // 未判定区间为该片待决子区间的包络。
    size_t piece = 0;
    // 诊断区间左端，见证点允许退化为单点。
    double begin = 0;
    // 诊断区间右端。
    double end = 1;
};

class SpatialCurve {
   public:
    // 数值正则性下限，和真实车速无关。
    static constexpr double MIN_H = 1e-6;
    // 单挡位±1、轴距m、转角上限rad、片宽、内点和两端边界。
    // 自持系数。非法输入抛invalid_argument，溢出抛overflow_error。
    // 奇异分解或非有限解抛runtime_error。
    SpatialCurve(int gear, double wheelbase, double limit,
                 const std::vector<double>& widths,
                 const std::vector<Eigen::Vector2d>& points,
                 const SpatialBoundary& start, const SpatialBoundary& finish);
    // 引用随曲线存活，供独立复验和接缝求值。
    const std::vector<SpatialPiece>& pieces() const { return pieces_; }
    // 全段闭区间，接缝归右片。越界抛out_of_range。
    // 局部退化抛domain_error，数值溢出抛overflow_error。
    SpatialSample evaluate(double u) const;
    // 最大二分深度超出[0,52]抛invalid_argument。
    // 预算耗尽且无法证明时返回未判定。
    SpatialCheck check(int max_depth = 40) const;

   protected:
    // 车身相对运动方向。
    int gear_;
    // 前后轴距离，m。
    double wheelbase_;
    // 转角硬限，rad。
    double limit_;
    // 按运动顺序存放的曲线片。
    std::vector<SpatialPiece> pieces_;
    // 含段首的累计参数。
    std::vector<double> knots_;
    // 含段首的累计弧长。
    std::vector<double> lengths_;
};
}
