#include "outpost2d_seed.hpp"

#include "utility/math/angle.hpp"
#include "utility/math/armor_visibility.hpp"
#include "utility/math/outpost_layout.hpp"
#include "utility/math/solve_pnp/pnp_solution.hpp"
#include "utility/robot/constant.hpp"

namespace rmcs::outpost2d {

namespace {

    using CornerVector  = Eigen::Matrix<double, 8, 1>;
    using SeedParamVec  = Eigen::Vector4d;
    using SeedJacobian  = Eigen::Matrix<double, 8, 4>;
    using SeedNormalMat = Eigen::Matrix4d;

    auto armor_corners(const Armor2d& armor) noexcept -> CornerVector {
        auto corners = CornerVector { };
        corners << armor.tl.x, armor.tl.y, armor.tr.x, armor.tr.y, armor.br.x, armor.br.y,
            armor.bl.x, armor.bl.y;
        return corners;
    }

    auto armor_area(const Armor2d& armor) noexcept -> double {
        const auto diag1 = cv::Point2f { armor.br - armor.tl };
        const auto diag2 = cv::Point2f { armor.tr - armor.bl };
        return 0.5
            * std::abs(
                static_cast<double>(diag1.x) * diag2.y - static_cast<double>(diag1.y) * diag2.x);
    }

    struct SeedProjection {
        CornerVector predicted;
        SeedJacobian jacobian;
    };

    auto project_seed(const util::PinholeCamera& pinhole, const Eigen::Vector3d& center, double yaw,
        const Armor2d& armor, const Outpost2dModel::Config& config)
        -> std::optional<SeedProjection> {
        auto layout  = OutpostLayout { };
        layout.input = {
            .center          = Translation { center },
            .yaw             = yaw,
            .reference_index = 0,
            .genre           = armor.genre,
            .color           = armor.color,
        };

        const auto armors3d = layout.solve_armors();
        const auto vis      = util::armor_visibility(armors3d[0], pinhole.position,
            util::deg2rad(config.view_full_max), util::deg2rad(config.view_part_max));
        if (!vis.any()) return std::nullopt;

        const auto bars    = layout.solve_lightbars();
        const auto corners = std::array<Eigen::Vector3d, 4> {
            bars[0].upper.make<Eigen::Vector3d>(),
            bars[1].upper.make<Eigen::Vector3d>(),
            bars[1].lower.make<Eigen::Vector3d>(),
            bars[0].lower.make<Eigen::Vector3d>(),
        };

        auto out = SeedProjection { };
        for (int i = 0; i < 4; ++i) {
            const auto& pt  = corners[static_cast<std::size_t>(i)];
            const auto proj = pinhole.project(pt);
            if (!proj) return std::nullopt;

            const auto row                   = i * 2;
            out.predicted.segment<2>(row)    = proj->uv;
            out.jacobian.block<2, 3>(row, 0) = proj->jacobian;
            const auto dp_dyaw =
                Eigen::Vector3d { -(pt.y() - center.y()), pt.x() - center.x(), 0.0 };
            out.jacobian.block<2, 1>(row, 3) = proj->jacobian * dp_dyaw;
        }
        return out;
    }

    auto refine_candidate(const util::PinholeCamera& pinhole, const Eigen::Vector3d& init_center,
        double init_yaw, const Armor2d& armor, const CornerVector& observed,
        const Outpost2dModel::Config& config) -> std::optional<Seed> {
        auto center    = init_center;
        auto yaw       = init_yaw;
        auto projected = project_seed(pinhole, center, yaw, armor, config);
        if (!projected) return std::nullopt;

        auto sq_error      = (observed - projected->predicted).squaredNorm();
        const auto damping = std::max(1.0e-6, config.init_gn_damping);
        const auto iters   = std::max<std::int64_t>(0, config.init_gn_iters);

        for (std::int64_t iter = 0; iter < iters; ++iter) {
            auto normal = SeedNormalMat { projected->jacobian.transpose() * projected->jacobian };
            normal.diagonal().array() += damping;

            const auto residual  = CornerVector { observed - projected->predicted };
            const auto increment = SeedParamVec {
                normal.ldlt().solve(projected->jacobian.transpose() * residual),
            };
            if (!increment.allFinite()) break;

            auto improved = false;
            for (const auto scale : { 1.0, 0.5, 0.25, 0.125 }) {
                const auto trial_center = Eigen::Vector3d { center + scale * increment.head<3>() };
                const auto trial_yaw    = util::normalize_angle(yaw + scale * increment[3]);
                auto trial_proj = project_seed(pinhole, trial_center, trial_yaw, armor, config);
                if (!trial_proj) continue;

                const auto trial_error = (observed - trial_proj->predicted).squaredNorm();
                if (!std::isfinite(trial_error) || trial_error >= sq_error) continue;

                center    = trial_center;
                yaw       = trial_yaw;
                projected = std::move(trial_proj);
                sq_error  = trial_error;
                improved  = true;
                break;
            }
            if (!improved) break;
        }

        const auto rmse = std::sqrt(sq_error / 4.0);
        if (!std::isfinite(rmse) || rmse > config.init_max_error_px) return std::nullopt;

        return Seed {
            .center = center,
            .yaw    = util::normalize_angle(yaw),
            .rmse   = rmse,
            .armor  = armor,
        };
    }

    auto seed_from_single_armor(const CameraFeature& camera_feature,
        const util::PinholeCamera& pinhole, const Armor2d& armor,
        const Outpost2dModel::Config& config) -> std::optional<Seed> {
        const auto observed = armor_corners(armor);
        if (!observed.allFinite()) return std::nullopt;

        auto pnp                      = util::RobustPnpSolution { };
        pnp.input.feature             = camera_feature;
        pnp.input.armor2d             = armor;
        pnp.input.fixed_outpost_pitch = true;
        if (!pnp.solve()) return std::nullopt;

        const auto& armor3d    = pnp.result.armor3d;
        const auto translation = armor3d.translation.make<Eigen::Vector3d>();
        const auto layout_in   = OutpostLayout::from_armor(armor3d, 0);
        const auto pnp_yaw     = layout_in.yaw;

        // 单板 PnP 存在关于视线方向的镜像相位歧义，分别以针孔重投影精化后择优
        const auto facing = std::atan2(
            pinhole.position.y() - translation.y(), pinhole.position.x() - translation.x());
        const auto mirror_yaw = util::normalize_angle(2.0 * facing - pnp_yaw);

        auto best = std::optional<Seed> { };
        for (const auto yaw : { pnp_yaw, mirror_yaw }) {
            const auto center = Eigen::Vector3d {
                translation.x() - kOutpostRadius * std::cos(yaw),
                translation.y() - kOutpostRadius * std::sin(yaw),
                translation.z(),
            };
            auto candidate = refine_candidate(pinhole, center, yaw, armor, observed, config);
            if (!candidate) continue;
            if (!best || candidate->rmse < best->rmse) best = std::move(candidate);
        }
        return best;
    }

} // namespace

auto make_seed(const CameraFeature& camera_feature, const util::PinholeCamera& pinhole,
    std::span<const Armor2d> armors, const Outpost2dModel::Config& config) -> std::optional<Seed> {
    if (armors.empty()) return std::nullopt;

    auto indices = std::vector<std::size_t>(armors.size());
    for (std::size_t i = 0; i < armors.size(); ++i)
        indices[i] = i;
    std::ranges::sort(indices, [&](std::size_t lhs, std::size_t rhs) {
        return armor_area(armors[lhs]) > armor_area(armors[rhs]);
    });

    for (const auto idx : indices) {
        if (auto seed = seed_from_single_armor(camera_feature, pinhole, armors[idx], config)) {
            return seed;
        }
    }
    return std::nullopt;
}

}
