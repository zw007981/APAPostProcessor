#pragma once
#include "spatial_optimizer.h"

namespace apa_post_processor {
// SI单位。加减速相对行驶方向，换挡和打轮能力由调用方声明。
struct TimingLimits {
    // 前进速率上限。
    double forward_speed = 2;
    // 倒车速率上限。
    double reverse_speed = 2;
    // 加速上限。
    double accel = 1.5;
    // 制动下限，须为负。
    double decel = -3;
    // 横向加速度绝对上限。
    double lateral = 1.086;
    // 前轮角速度绝对上限。
    double rate = 0.4;
    // 前轮角绝对上限。
    double steer = 0.47728;
    // 换挡所需停驻秒数。
    double shift = 0.5;
    // 交付采样时间间隔上限。
    double max_dt = 0.025;
    // 交付弧长间隔上限。
    double max_ds = 0.025;
    // 默认不允许停车打轮。
    bool allow_resteer = false;
    // 默认先换挡再打轮。
    bool parallel = false;
};

// 单段弧长坐标，时间为全局秒。相邻节点之间速度平方对弧长线性。
struct SpeedKnot {
    // 段内弧长。
    double distance;
    // 非负行驶速率。
    double speed;
    // 全局时间。
    double time;
    // 右区间的绝对曲率上界。
    double curvature;
    // 右区间的转角空间导数绝对上界。
    double gradient;
};

struct TimedMotion {
    // 运动开始时刻。
    double begin;
    // 运动结束时刻。
    double end;
    // 保留选中几何，支持连续反演。
    SpatialSegment geometry;
    // 速度切换、分片和限速边界。
    std::vector<SpeedKnot> knots;
};

struct TimedStop {
    // 入侧停车时刻。
    double begin;
    // 出侧起步时刻。
    double end;
    // 打轮开始时刻。
    double steer_begin;
    // 打轮持续时间。
    double steer_duration;
    // 入侧前轮角。
    double incoming;
    // 出侧前轮角。
    double outgoing;
};

// 时间、后轴x和y、车头航向、车身速度和加速度、转角和角速率。
using TimedSample = std::array<double, 8>;

class SpatialTimeline {
   public:
    // 只接受可行选中解。输入冲突抛invalid_argument。
    // 区间验证失败抛runtime_error。
    SpatialTimeline(const SpatialResult& result, const TimingLimits& limits);
    // 最终时间轴总秒数。
    double duration() const { return motions_.back().end; }
    // 运动区间，引用与时间轴同寿命。
    const std::vector<TimedMotion>& motions() const { return motions_; }
    // 第i个窗口连接运动段i和i+1。
    const std::vector<TimedStop>& stops() const { return stops_; }
    // 闭区间连续查询，控制跳变取右极限，末点取左极限。
    TimedSample evaluate(double time) const;
    // 保留所有切换和停驻边界的严格递增样本。
    std::vector<TimedSample> samples() const;

   protected:
    // 不可变的速度和执行器限制。
    TimingLimits limits_;
    // 有序固定拓扑。
    std::vector<TimedMotion> motions_;
    // 运动区间之间的静止过程。
    std::vector<TimedStop> stops_;
};
}
