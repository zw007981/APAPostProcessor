#pragma once

#include <array>
#include <optional>
#include <vector>

#include "minco_theta_s_config.h"
#include "minco_theta_s_trajectory.h"

namespace apa_post_processor::theta_motion {
// 系数按片内归一化时间升幂排列，物理量已换算为每秒。
using Series = std::array<long double, 5>;
struct Rates {
    // 带行驶符号的纵向速度。
    Series v{};
    // 车身偏航角速度。
    Series yaw{};
    // 片时长，单位秒。
    double duration = 0;
    // 起点已知公共零因子的阶数，由固定PVA明确给定。
    int start_order = 0;
    // 末端同理。零表示未声明，禁止推断低速点为停车。
    int end_order = 0;
};

enum class Status {
    PASS,
    EXCESS,
    DIRECTION,
    REVERSAL,
    STATIONARY,
    SINGULAR,
    UNRESOLVED
};
enum class EventKind { ENDPOINT, TOUCH, REVERSAL };
struct Steering {
    // 单侧前轮转角，单位弧度。
    double delta = 0;
    // 单侧前轮转角速度，单位弧度每秒。
    double omega = 0;
};
struct Zero {
    // 零点的片内归一化时刻。
    double u = 0;
    // 速度多项式的零点重数。
    int order = 0;
    // 端点、相切或过零换向。
    EventKind kind = EventKind::ENDPOINT;
    // 左侧速度符号，超出本片记为零。
    int before = 0;
    // 右侧速度符号。
    int after = 0;
    // 偏航角速度是否含足阶公共因子。
    bool removable = false;
    // 只在可消时有效。
    Steering limit;
};
struct Peak {
    // 最大绝对值的数值见证。
    double value = 0;
    // 见证时刻，范围为零到一。
    double u = 0;
    // 全片绝对值上界。
    double upper = 0;
    // 上界最大的子区间。
    std::array<double, 2> interval{0, 1};
};
struct Evidence {
    // 只有PASS可交给后续连接器。
    Status status = Status::UNRESOLVED;
    // 原始速度根，包括两端。
    std::vector<Zero> zeros;
    // 顺序为速度、加速度、前轮转角、前轮角速率。
    std::array<Peak, 4> peaks{};
    // 片首单侧状态，非消奇异时无效。
    Steering start;
    // 片末单侧状态。
    Steering end;
    // 首个失败见证的片内时刻。无失败时为空。
    std::optional<double> first;
    // 每项首次超限的定位区间。
    std::array<std::optional<std::array<double, 2>>, 4> crossings{};
    // 是否耗尽区间检查预算。
    bool exhausted = false;
    // 实际检查的区间数。
    int visits = 0;
};
// 仅对明确指定的双零边界复原插值约束，并检查舍入误差。
Rates PieceRates(const MincoThetaSTrajectory& curve, int piece,
                 int start_order = 0, int end_order = 0);
// 在固定方向上核验完整分片，预算用尽或无法辨识时禁止放行。
Evidence Inspect(Rates rates, int direction, const MincoThetaSConfig& limits,
                 int budget = 8192);
// 只需证明可行时不细化已通过的峰值，upper仍覆盖整个区间。
Evidence Certify(Rates rates, int direction, const MincoThetaSConfig& limits);
}
