#include "../../../util/path.h"
#include "spatial_optimizer.h"

namespace apa_post_processor {
SpatialProblem RecoverSpatial(const Path& path, double base, double limit) {
    std::vector<SpatialTrace> traces;
    traces.reserve(path.getManeuvers().size());
    for (const auto& maneuver : path.getManeuvers()) {
        const int gear = maneuver.direction == Direction::FORWARD    ? 1
                         : maneuver.direction == Direction::BACKWARD ? -1
                                                                     : 0;
        SpatialTrace trace{gear, {}};
        trace.samples.reserve(maneuver.points.size());
        for (const auto& point : maneuver.points) {
            trace.samples.emplace_back(point.x, point.y, point.theta);
        }
        traces.push_back(std::move(trace));
    }
    return RecoverSpatial(traces, base, limit);
}
}
