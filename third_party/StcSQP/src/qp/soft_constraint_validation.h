#pragma once

#include <string>
#include <vector>

#include "qp_data.h"

namespace stc_SQP {
namespace soft_constraint_validation {
    // 返回首个配置错误，空字符串表示在给定一般行数内合法。
    inline std::string validationError(const SoftConstraintConfig& cfg, int ng_max)
    {
        if (ng_max < 0) {
            return "negative general row count";
        }
        const int ns = cfg.ns;
        // 空配置也须检查长度，避免悄悄忽略残留权重。
        const bool sizes_match =
            static_cast<int>(cfg.idxs.size()) == ns &&
            cfg.Zl.size() == ns &&
            cfg.Zu.size() == ns &&
            cfg.zl.size() == ns &&
            cfg.zu.size() == ns;
        if (!sizes_match) {
            return "dimension mismatch (idxs=" + std::to_string(cfg.idxs.size()) +
                ", Zl=" + std::to_string(cfg.Zl.size()) + ", Zu=" + std::to_string(cfg.Zu.size()) +
                ", zl=" + std::to_string(cfg.zl.size()) + ", zu=" + std::to_string(cfg.zu.size()) + ")";
        }
        if (ns == 0) {
            return {};
        }
        if (!cfg.Zu.allFinite() || !cfg.zu.allFinite() || !cfg.Zl.allFinite() ||
            !cfg.zl.allFinite() || cfg.Zu.minCoeff() < 0 || cfg.zu.minCoeff() < 0 ||
            cfg.Zl.minCoeff() < 0 || cfg.zl.minCoeff() < 0) {
            return "non-finite or negative penalty weight";
        }
        // 检查索引越界与重复
        std::vector<char> seen(ng_max, 0);
        for (int idx : cfg.idxs) {
            if (idx < 0 || idx >= ng_max) {
                return "out-of-range row=" + std::to_string(idx);
            }
            if (seen[idx]) {
                // 重复索引会导致 slack 映射被静默覆盖
                return "duplicate row=" + std::to_string(idx);
            }
            seen[idx] = 1;
        }
        return {};
    }

    // 保留后端和既有调用方的布尔校验入口。
    inline bool validate(const SoftConstraintConfig& cfg, int ng_max)
    {
        return validationError(cfg, ng_max).empty();
    }

    // 额外校验 cfg.ns 与期望的 expected_ns 一致
    inline bool validate(const SoftConstraintConfig& cfg, int ng_max, int expected_ns)
    {
        if (cfg.ns != expected_ns) {
            return false;
        }
        return validate(cfg, ng_max);
    }

    // 直接从 QPData 读取配置与 ng_max 进行校验
    inline bool validate(const QPData& qp_data)
    {
        if (!qp_data.hasValidContainerSizes() ||
            (qp_data.soft_config && !qp_data.node_soft.empty())) {
            return false;
        }
        for (int k = 0; k <= qp_data.N; ++k) {
            const int count = qp_data.active_rows[k];
            if (count < 0 || count > qp_data.ng_max || !validate(qp_data.softAt(k), count)) {
                return false;
            }
        }
        return true;
    }
} // namespace soft_constraint_validation
} // namespace stc_SQP
