#include "minco_theta_s_trace.h"

namespace apa_post_processor::theta_trace {
namespace {
// 非拥有引用只在同步调用栈内有效，析构时清除。
thread_local std::optional<std::reference_wrapper<Capture>> observer;
}

std::optional<std::reference_wrapper<Capture>> Active() { return observer; }

Capture::Capture() {
    if (observer) {
        throw std::logic_error("重复开启轨迹记录");
    }
    rounds.reserve(config.max_outer_iterations + 1);
    observer = std::ref(*this);
}

Capture::~Capture() { observer.reset(); }

void Round::finish(const Eigen::Vector2d& violation, double heading_deg) {
    residual = {violation.x(), violation.y(), heading_deg};
    elapsed_ms = std::chrono::duration<double, std::milli>(
                     std::chrono::steady_clock::now() - start)
                     .count();
}
}
