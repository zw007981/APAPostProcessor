#include "apa_esdf_map_adapter.h"

namespace apa_post_processor {
ApaEsdfMapAdapter::ApaEsdfMapAdapter(const ESDFMap& esdf_map)
    : esdf_map_(esdf_map) {}

stc_SQP::EsdfSample ApaEsdfMapAdapter::queryDistance(
    const Eigen::Vector2d& point) const {
    const auto [distance, gradient] =
        esdf_map_.getDistAndDerivative(point.x(), point.y());
    return {distance, gradient};
}
}
