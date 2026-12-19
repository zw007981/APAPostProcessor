#pragma once
#include <optional>

#include "spatial_obstacles.h"
#include "spatial_timing.h"

namespace apa_post_processor {
struct TopologyOptions {
    // 执行器能力，默认保持。
    TimingLimits timing;
    // 是否允许重接。
    bool prune = true;
    // 总拓扑数上限，包括原始序列。
    size_t budget = 12;
    // 保护原始段i和i+1之间的换挡。
    std::vector<size_t> protected_shifts;
    // 按原段号列出，正值禁止删除或合并该段。
    std::vector<double> minimum_lengths;
};

struct TopologyReport {
    // 现有每段对应的原始段号。
    std::vector<std::vector<size_t>> sources;
    // 按动作顺序删除的原始段号。
    std::vector<size_t> removed;
    // 重接后的挡位。
    std::string gears;
    // 未选中原因，选中时为空。
    std::string rejection;
    // 触发同拓扑原解复验的原因，未触发时为空。
    std::string fallback;
    // 几何代价。
    double cost = 0;
    // 实际总长度。
    double length = 0;
    // 实际运动时间。
    double motion = 0;
    // 实际停驻时间。
    double dwell = 0;
    // 评估耗时，毫秒。
    double milliseconds = 0;
    // 车身闭区间检查。
    SweepReport sweep;
    // 仅排序落选时记录直接击败本项的候选号。
    std::optional<size_t> loses_to;
    // 几何求解停止原因，空表示未进入求解。
    std::optional<SpatialStop> stop;
    // 几何候选来源，与是否改变拓扑独立。
    SpatialChoice choice = SpatialChoice::FAILED;
    // 联合优化和修复累计接受步数。
    int accepted = 0;
    // 失败阶段或通过。
    std::string stage;
};

// 仅统计输入行程和重接筛选，不包括优化与赋时中的弧长求值。
struct InputLengthStats {
    // 按原始观测估计的次数。
    size_t observations = 0;
    // 由多项式构造并积分的次数。
    size_t polynomials = 0;
    // 两类调用累计耗时，毫秒。
    double milliseconds = 0;
};

struct TopologyResult {
    // 输入实测或初始曲线的弧长，用于退化比较。
    double initial_length = 0;
    // 逐拓扑记录，原拓扑永远排第一。
    std::vector<TopologyReport> candidates;
    // 选中下标，失败时为候选数。
    size_t selected = 0;
    // 仅有可行解时提供连续几何和时间律。
    std::optional<SpatialTimeline> timeline;
    // 最终独立复核过的交付样本。
    std::vector<TimedSample> samples;
    // 整次规划的输入弧长开销。
    InputLengthStats input_lengths;
};

class SpatialPlanner {
   public:
    // 持有静态地图和车辆几何的副本。
    SpatialPlanner(const GridMap& grid, const VehicleParams& car);
    // 工厂入口显式提供外圆行数和模型。
    SpatialPlanner(const GridMap& grid, const VehicleParams& car,
                   const VehicleFootprintModel& model);
    // 逐候选联合求解、扫掠、赋时和独立样本复验。
    TopologyResult plan(const SpatialProblem& input,
                        const TopologyOptions& options) const;

   protected:
    // 跨候选共享静态场。
    std::shared_ptr<const SpatialObstacles> obstacles_;
};
}
