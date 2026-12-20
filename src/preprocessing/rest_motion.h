#pragma once

#include <algorithm>
#include <cmath>

#include "../vehicle/vehicle_params.h"

namespace apa_post_processor {
// 短段缺少速度自由度时，以三段常跃度(+J,-J,+J)完成起停。
// 时长比1:2:1，位移比1:10:1，峰值速度为J h²。
struct RestMotion {
    // 总弧长(m)
    double length;
    // 首末相位各自的时长(s)
    double h;
    // 按距离、速度、加速度和跃度共同决定最短相位时间
    static RestMotion Build(double distance, double speed_limit,
                            const VehicleParams& car, double jerk_limit) {
        const double half = distance / 2.0;
        const double acceleration = std::min(car.max_accel, -car.max_decel);
        return {distance,
                std::max({half / speed_limit, std::sqrt(half / acceleration),
                          std::cbrt(half / jerk_limit)})};
    }
    // 由段内弧长反查时刻、速率和行驶方向加速度
    void evaluate(double distance, double& time, double& speed,
                  double& acceleration) const {
        // 端点附近的弧长舍入误差经立方根会被放大，先限制反查范围。
        distance = std::clamp(distance, 0.0, length);
        const bool braking = distance > length / 2.0;
        const double fraction = std::min(distance, length - distance) / length;
        // 前半程以h为单位，首相位后对单调三次式二分。
        double t = std::cbrt(12.0 * fraction);
        if (fraction > 1.0 / 12.0) {
            double left = 1.0;
            double right = 2.0;
            for (int i = 0; i < 52; ++i) {
                t = (left + right) / 2.0;
                const double u = 2.0 - t;
                if (0.5 - u / 2.0 + u * u * u / 12.0 < fraction) {
                    left = t;
                } else {
                    right = t;
                }
            }
        }
        const double peak = length / (2.0 * h);
        const double ramp = std::min(t, 2.0 - t);
        time = (braking ? 4.0 - t : t) * h;
        speed = peak * (t <= 1.0 ? 0.5 * t * t : 1.0 - 0.5 * ramp * ramp);
        acceleration = (braking ? -1.0 : 1.0) * peak * ramp / h;
    }
};
}  // namespace apa_post_processor
