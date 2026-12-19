#include <array>
#include <cmath>
#include <iostream>
#include <nlohmann/json.hpp>

#include "../src/core/MINCO_XY/spatial/spatial_curve.h"

namespace {
using namespace apa_post_processor;
using Json = nlohmann::json;

// 从单腿场景和曲率倍率构建插值问题，导出真实曲线及诊断。
Json Export(const Json& scenario, const Json& vehicle, int count,
            double ratio) {
    const double limit = vehicle.at("max_steer_angle");
    const double wheelbase = vehicle.at("wheelbase");
    const auto& leg = scenario.at("legs").at(0);
    const double distance = leg.at(0);
    const int gear = distance < 0 ? -1 : 1;
    const double width = std::abs(distance) / count;
    const double curvature =
        ratio * leg.at(1).get<double>() * std::tan(limit) / wheelbase;
    const auto boundary = [&](double u) {
        const double heading = gear * curvature * u;
        if (curvature == 0) {
            return SpatialBoundary{
                {gear * u, u == 0 ? 0 : scenario.value("offset", 0.)}};
        }
        return SpatialBoundary{{std::sin(heading) / curvature,
                                (1 - std::cos(heading)) / curvature},
                               heading,
                               curvature};
    };
    std::vector<Eigen::Vector2d> points;
    points.reserve(count - 1);
    for (int i = 1; i < count; ++i) {
        points.emplace_back(boundary(i * width).position);
    }
    const auto start = boundary(0);
    const auto finish = boundary(std::abs(distance));
    SpatialCurve curve(gear, wheelbase, limit,
                       std::vector<double>(count, width), points, start,
                       finish);
    const auto report = curve.check();
    const auto encode = [](const SpatialBoundary& value) {
        return Json::array({value.position.x(), value.position.y(),
                            value.heading, value.curvature, value.h, value.dh});
    };
    constexpr std::array names = {"feasible", "singular", "excess",
                                  "unresolved"};
    Json output = {{"gear", gear},
                   {"width", width},
                   {"start", encode(start)},
                   {"finish", encode(finish)},
                   {"status", names.at(static_cast<size_t>(report.status))},
                   {"min_h", report.min_h},
                   {"min_at", {report.min_piece, report.min_z}},
                   {"peak", report.peak_curvature},
                   {"peak_at", {report.peak_piece, report.peak_z}},
                   {"peak_steer", report.peak_steer},
                   {"excess", report.excess},
                   {"interval", {report.piece, report.begin, report.end}}};
    // 每片保留两端。接缝左右导数可由系数独立还原。
    std::vector<Json> coefficients;
    std::vector<Json> samples;
    coefficients.reserve(count);
    samples.reserve(count * 101);
    for (int i = 0; i < count; ++i) {
        const auto& matrix = curve.pieces()[i].coefficients;
        std::array<std::array<double, 2>, 6> rows{};
        for (int j = 0; j < 6; ++j) {
            rows[j] = {matrix(j, 0), matrix(j, 1)};
        }
        coefficients.emplace_back(rows);
        for (int j = 0; j <= 100; ++j) {
            const double u = (i + j / 100.) * width;
            const auto sample = curve.evaluate(u);
            samples.emplace_back(Json::array(
                {u, sample.position.x(), sample.position.y(), sample.heading,
                 sample.steer, sample.length, sample.h, sample.curvature,
                 sample.steer_gradient}));
        }
    }
    output["coefficients"] = std::move(coefficients);
    output["samples"] = std::move(samples);
    return output;
}
}

// 标准输入读取场景清单，标准输出仅写机器可读结果。
int main() {
    try {
        const auto input = Json::parse(std::cin);
        const auto& cases = input.at("cases");
        const auto& vehicle = input.at("vehicle");
        Json output;
        for (const std::string name : {"straight", "reverse", "parallel"}) {
            output[name] = Export(cases.at(name), vehicle, 1, 1);
        }
        for (const std::string name : {"max_left", "max_right_rev"}) {
            for (int count : {1, 4, 8, 16}) {
                for (double ratio : {1., 0.7}) {
                    const auto key = name + (ratio == 1 ? "_full_" : "_70_") +
                                     std::to_string(count);
                    output[key] = Export(cases.at(name), vehicle, count, ratio);
                }
            }
        }
        std::cout << output.dump() << '\n';
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
