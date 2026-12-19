#include "spatial_planning_scene.h"

#include "../util/data_loader.hpp"

namespace apa_post_processor {
namespace {
// 在protobuf补零前检查必填字段，执行器可选项沿用项目默认。
bool ValidRequest(const nlohmann::json& root) {
    using Json = nlohmann::json;
    Json request;
    if (!root.contains("data_file_path") ||
        !root.at("data_file_path").is_string() ||
        DataLoader::LoadJsonFile(root.at("data_file_path").get<std::string>(),
                                 request) != LoadResult::SUCCESS) {
        return false;
    }
    const auto number = [](const Json& object, const std::string& key) {
        return object.contains(key) && object.at(key).is_number() &&
               std::isfinite(object.at(key).get<double>());
    };
    const auto xy = [&](const Json& point) {
        return number(point, "x") && number(point, "y");
    };
    if (!request.contains("initial_path") || !request.contains("environment") ||
        !request.contains("vehicle")) {
        return false;
    }
    const auto& path = request.at("initial_path");
    const auto& grid = request.at("environment");
    const auto& vehicle = request.at("vehicle");
    if (!path.contains("points") || !path.at("points").is_array() ||
        path.at("points").size() < 2 || !grid.contains("origin") ||
        !xy(grid.at("origin")) || !grid.contains("cells") ||
        !grid.at("cells").is_array() || !number(grid, "width") ||
        !number(grid, "height") || !number(grid, "resolution")) {
        return false;
    }
    for (const auto& point : path.at("points")) {
        if (!xy(point) || !number(point, "theta")) {
            return false;
        }
    }
    for (const auto& cell : grid.at("cells")) {
        if (!xy(cell)) {
            return false;
        }
    }
    for (const auto& key :
         {"length", "width", "wheelbase", "rear_overhang", "max_steer_angle"}) {
        if (!number(vehicle, key)) {
            return false;
        }
    }
    for (const auto& key : {"max_accel", "max_decel", "max_steer_rate"}) {
        if (vehicle.contains(key) && !number(vehicle, key)) {
            return false;
        }
    }
    return true;
}
}

SpatialPlanningScene::SpatialPlanningScene()
    : PlanningScene(std::make_unique<SpatialRouteConfig>()) {}

std::unique_ptr<SpatialPlanningScene> SpatialPlanningScene::LoadFromFile(
    const std::string& path) {
    auto scene = std::make_unique<SpatialPlanningScene>();
    nlohmann::json root;
    if (DataLoader::LoadJsonFile(path, root) != LoadResult::SUCCESS ||
        !ValidRequest(root) || !scene->init(path)) {
        LOG_FMT_ERROR("空间场景请求或配置非法 {}", path);
        return nullptr;
    }
    for (const auto& [key, value] : root.items()) {
        if (key != "data_file_path" && key != "config_details_path" &&
            key != "spatial_constraints") {
            LOG_FMT_ERROR("未知空间场景字段 {}", key);
            return nullptr;
        }
    }
    auto& settings = dynamic_cast<SpatialRouteConfig&>(scene->config());
    if (root.contains("spatial_constraints")) {
        settings.constraints = root.at("spatial_constraints");
    }
    return scene;
}

void SpatialPlanningScene::loadConfigDetails(const std::string& path) {
    nlohmann::json details;
    if (DataLoader::LoadJsonFile(path, details) != LoadResult::SUCCESS) {
        throw std::invalid_argument("缺少空间配置 " + path);
    }
    auto& settings = dynamic_cast<SpatialRouteConfig&>(this->config());
    const auto constraints = settings.constraints;
    settings = SpatialRouteConfig::Parse(details);
    settings.constraints = constraints;
}

PostProcessorResult SpatialPlanningScene::optimize() {
    last_result_ = {};
    optimized_traj_.clear();
    if (this->initPath().empty()) {
        last_result_.algorithm = "minco_xy_spatial";
        last_result_.message = "input 空间场景尚未加载";
        return last_result_;
    }
    const auto& settings =
        dynamic_cast<const SpatialRouteConfig&>(this->config());
    const PostProcessor processor(this->vehicleParams(), this->footprintModel(),
                                  this->esdfMap());
    last_result_ =
        processor.optimizeSpatial(this->initPath(), this->gridMap(), settings);
    optimized_traj_ = last_result_.optimized_trajectory;
    return last_result_;
}
}
